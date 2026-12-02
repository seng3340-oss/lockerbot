"""고정 순서 제거·보관 물품 임시 밀기·5 mm 위치 원복을 실제 점유 지도와 모의 동작으로 확인한다."""

from contextlib import redirect_stdout
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from io import StringIO
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "return_selection_dev/tests"),
                str(ROOT / "return_selection_dev"), str(ROOT / "ws_cobot2/src/lockerbot_storage")]
from lab_departure import ItemMotionError, run_departure
import lab_drawer_space as space
from lab_entry_vision import ItemDetection
from lab_push_monitor import PushStopFailed, PushUnavailable
from lab_return_sequence import DrawerReturnSequence
from lab_return_press import plan_press_to
from test_lab_drawer_space import box, floor_points, record
from lockerbot_storage import Storage, StorageError
from lockerbot_return_selection.selection import AuthenticatedSession


def item(label):
    return SimpleNamespace(item_id=label, name=label)


def detection(label, xy, *, width=14., angle=0.):
    return ItemDetection(label, (*xy, 40.), width, angle, tuple(map(tuple, box(14., 20.))))


class SceneHardware:
    """실물 없이 관측 장면만 갱신하는 모의 장비."""
    def __init__(self, detections):
        self.scene = list(detections)
        self.calls, self.observed = [], []
        self.tray_scans = 0
        self.motion = SimpleNamespace(teaching={"tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}},
                                      pose_reachable=lambda pose: True)
        self.pusher = SimpleNamespace(push=self.push, contact_started=False)

    def observe_return_drawer(self, floor):
        self.observed.append([(d.label, d.xyz) for d in self.scene])
        polygons = [np.asarray(d.footprint) + d.xyz[:2] for d in self.scene]
        observation = space.DrawerObservation(floor_points(), polygons, item_labels=[d.label for d in self.scene])
        self.last_scene = space.build_occupancy(floor, observation), list(self.scene)
        return self.last_scene

    def prepare_return_tray(self):
        self.tray_scans += 1
        return object(), 0.

    def return_item(self, target, floor, *, allow_push, scene=None, tray=None):
        if allow_push:
            raise AssertionError("순서 실행부에서 물품별 독립 밀기를 중복 호출하면 안 됩니다.")
        if scene is not self.last_scene or tray is None:
            raise AssertionError("선정과 집기는 같은 최신 서랍 관측을 사용해야 합니다.")
        self.calls.append(("return", target.item_id))
        self.scene = [d for d in self.scene if d.label != target.name]

    def push(self, floor, detected, occupancy, angles, *, target_xy, wall_reference=None):
        self.calls.append(("push", detected.label, tuple(target_xy), wall_reference is not None))
        self.pusher.contact_started = True
        self.scene = [replace(d, xyz=(*target_xy, d.xyz[2])) if d.label == detected.label else d for d in self.scene]
        return True


class SequenceTests(unittest.TestCase):
    def make(self, detections, selected, kept=()):
        hardware = SceneHardware(detections)
        results, journal = [], []
        sequence = DrawerReturnSequence(hardware, [item(i) for i in selected], [item(i) for i in kept], record(),
            lambda target, error: results.append((target.item_id, None if error is None else error.outcome)),
            lambda detail: journal.append(json.loads(json.dumps(detail))))
        return sequence, hardware, results, journal

    def run_with_storage(self, *, restore_fails=False):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        storage = Storage(Path(tmp.name) / "test.sqlite3")
        storage.initialize()
        storage.register_user("jihwan", "유지환")
        stamp = datetime.now(timezone.utc) - timedelta(minutes=1)
        for label in ("car_key", "lip_balm"):
            storage.register_item(label, "jihwan", label, status="STORED", location="drawer:1", observed_at=stamp)
        storage.register_item("jihwan_card", "jihwan", "출입증", "ACCESS_CARD", status="STORED",
                              location="badge-slot:jihwan", observed_at=stamp)
        hardware = SceneHardware([detection("car_key", (16., 75.)), detection("lip_balm", (60., 75.))])
        hardware.motion.drawer = Mock()
        hardware.motion.robot = Mock()
        hardware.require_confirmation, hardware.operator = Mock(), Mock()
        hardware.return_items = lambda items, kept, floor, on_result, checkpoint: DrawerReturnSequence(
            hardware, items, kept, floor, on_result, checkpoint).run()
        if restore_fails:
            actual_push = hardware.pusher.push
            def push(*args, **kwargs):
                if kwargs.get("wall_reference") is not None:
                    hardware.pusher.contact_started = False
                    raise PushUnavailable("원복 경로 실행 불가")
                return actual_push(*args, **kwargs)
            hardware.pusher.push = push
        dialog, card = Mock(), Mock()
        dialog.ask_return_items.return_value = ["car_key"]
        session = AuthenticatedSession("session", "jihwan", datetime.now(timezone.utc) + timedelta(minutes=10), True)
        if restore_fails:
            with self.assertRaisesRegex(RuntimeError, "원복 오차"):
                run_departure(storage, session, "CHECK_OUT", dialog, hardware, floors={1: record()}, card_handler=card)
        else:
            run_departure(storage, session, "CHECK_OUT", dialog, hardware, floors={1: record()}, card_handler=card)
        return storage, hardware, card

    def test_real_sequence_and_storage_close_then_deliver_only_after_keep_item_is_restored(self):
        storage, hardware, card = self.run_with_storage()
        card.deliver.assert_called_once()
        self.assertEqual([True, False], [c.args[1] for c in hardware.motion.drawer.call_args_list])
        rows = {r["item_id"]: r for r in storage.list_items("jihwan")}
        self.assertEqual("ON_TRAY", rows["car_key"]["status"])
        self.assertEqual("STORED", rows["lip_balm"]["status"])
        storage.require_no_pending_departure()

    def test_real_sequence_restore_failure_keeps_successes_and_blocks_close_and_card(self):
        storage, hardware, card = self.run_with_storage(restore_fails=True)
        card.deliver.assert_not_called()
        hardware.motion.drawer.assert_called_once_with(1, True)
        rows = {r["item_id"]: r for r in storage.list_items("jihwan")}
        self.assertEqual("ON_TRAY", rows["car_key"]["status"])
        self.assertEqual("STORED", rows["jihwan_card"]["status"])
        with self.assertRaises(StorageError):
            storage.require_no_pending_departure()

    def test_graspable_target_precedes_first_blocked_target_and_rescans_after_each_move(self):
        sequence, hardware, results, _ = self.make(
            [detection("candy_can", (180., 75.)), detection("car_key", (100., 75.))], ["candy_can", "car_key"])
        sequence.run()
        self.assertEqual(("return", "car_key"), hardware.calls[0])
        self.assertEqual([("car_key", None), ("candy_can", None)], results)
        self.assertGreater(len(hardware.observed), 2)
        self.assertEqual([("return", "car_key"), ("push", "candy_can"), ("return", "candy_can")],
                         [c[:2] for c in hardware.calls])

    def test_two_clear_items_need_one_drawer_scene_per_pick(self):
        sequence, hardware, results, _ = self.make(
            [detection("lip_balm", (70., 75.)), detection("candy_can", (140., 75.))], ["lip_balm", "candy_can"])
        hardware.pusher = None
        sequence.press_disabled = True
        sequence.run()
        self.assertEqual([("lip_balm", None), ("candy_can", None)], results)
        self.assertEqual(2, len(hardware.observed))
        self.assertEqual(1, hardware.tray_scans)

    def test_unchanged_failure_retries_only_after_another_item_is_returned(self):
        sequence, hardware, results, _ = self.make(
            [detection("lip_balm", (70., 75.)), detection("candy_can", (140., 75.))], ["lip_balm", "candy_can"])
        actual_return = hardware.return_item
        attempts = []
        def return_item(target, *args, **kwargs):
            attempts.append(target.item_id)
            if len(attempts) == 1:
                raise ItemMotionError("트레이 배치 계획 없음", "FAILED_UNCHANGED")
            return actual_return(target, *args, **kwargs)
        hardware.return_item = return_item
        sequence.run()
        self.assertEqual(["lip_balm", "candy_can", "lip_balm"], attempts)
        self.assertEqual([("lip_balm", "FAILED_UNCHANGED"), ("candy_can", None), ("lip_balm", None)], results)

    def test_no_motion_failure_has_reason_and_zero_successes_without_retry_loop(self):
        sequence, hardware, results, _ = self.make([detection("lip_balm", (100., 75.))], ["lip_balm"])
        sequence.press_disabled = True
        hardware.return_item = Mock(side_effect=ItemMotionError("트레이 배치 계획 없음", "FAILED_UNCHANGED"))
        with self.assertRaisesRegex(RuntimeError, "0/1개 반환.*트레이 배치 계획 없음"):
            sequence.run()
        hardware.return_item.assert_called_once()
        self.assertEqual([("lip_balm", "FAILED_UNCHANGED")], results)

    def test_keep_item_is_pressed_aside_then_restored_before_sequence_finishes(self):
        sequence, hardware, results, journal = self.make(
            [detection("car_key", (16., 75.)), detection("lip_balm", (60., 75.))], ["car_key"], ["lip_balm"])
        sequence.run()
        pushes = [c for c in hardware.calls if c[0] == "push"]
        self.assertEqual("lip_balm", pushes[0][1])
        self.assertEqual(("lip_balm", True), (pushes[-1][1], pushes[-1][3]))
        self.assertEqual([("car_key", None)], results)
        restored = next(d for d in hardware.scene if d.label == "lip_balm")
        self.assertLessEqual(np.linalg.norm(np.subtract(restored.xyz[:2], [60., 75.])), 5.)
        self.assertEqual("restored", journal[-1]["temporary_moves"][0]["status"])
        first = next(d for d in journal if d["temporary_moves"])
        self.assertEqual([60., 75.], first["temporary_moves"][0]["original_xy"])

    def test_within_5mm_is_restored_even_with_changed_orientation(self):
        sequence, hardware, _, journal = self.make([detection("lip_balm", (103., 79.), angle=90.)], [], ["lip_balm"])
        sequence.journal = [dict(item_id="lip_balm", original_xy=[100., 75.], original_polygon=box(14., 20.).tolist(),
                                 current_xy=[103., 79.], status="displaced")]
        sequence.restore()
        self.assertEqual([], hardware.calls)
        self.assertEqual("restored", journal[-1]["temporary_moves"][0]["status"])

    def test_restore_failure_is_incomplete_and_retains_original_position(self):
        sequence, hardware, _, journal = self.make([detection("lip_balm", (100., 75.))], [], ["lip_balm"])
        sequence.journal = [dict(item_id="lip_balm", original_xy=[56., 75.],
                                 original_polygon=(box(14., 20.) + [56., 75.]).tolist(), status="displaced")]
        sequence.press_disabled = True
        with self.assertRaisesRegex(RuntimeError, "원복 오차"):
            sequence.restore()
        self.assertEqual([], hardware.calls)
        self.assertEqual([56., 75.], journal[-1]["temporary_moves"][0]["original_xy"])

    def test_plan_rejection_does_not_claim_a_push_or_post_push_observation(self):
        sequence, hardware, _, _ = self.make([detection("car_key", (100., 75.))], ["car_key"])
        occupancy, detections = hardware.observe_return_drawer(record())
        plan = plan_press_to(occupancy, detections[0], (120., 75.))
        def unavailable(*args, **kwargs):
            raise PushUnavailable("실행할 경로 없음")
        hardware.pusher.push = unavailable
        output = StringIO()
        with redirect_stdout(output):
            self.assertFalse(sequence.press(item("car_key"), detections[0], occupancy, plan))
        self.assertNotIn("[밀기 후 재인식]", output.getvalue())
        self.assertEqual(1, len(hardware.observed))

    def test_stop_failure_never_attempts_restoration_or_another_motion(self):
        sequence, hardware, results, _ = self.make([detection("car_key", (100., 75.))], ["car_key"])
        occupancy, detections = hardware.observe_return_drawer(record())
        plan = plan_press_to(occupancy, detections[0], (120., 75.))
        def stopped(*args, **kwargs):
            hardware.pusher.contact_started = True
            raise PushStopFailed("정지 확인 실패")
        hardware.pusher.push = stopped
        with self.assertRaises(ItemMotionError):
            sequence.press(item("car_key"), detections[0], occupancy, plan)
        self.assertEqual([("car_key", "UNKNOWN")], results)
        self.assertEqual([], hardware.calls)
        self.assertEqual(1, len(hardware.observed))


if __name__ == "__main__":
    unittest.main()
