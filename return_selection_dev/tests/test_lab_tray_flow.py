"""모듈 통합 순서/부분 보류. 장비 명령은 모두 모의 객체."""
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np
from scipy.spatial.transform import Rotation

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "scripts"), str(Path(__file__).resolve().parent)]
from test_lab_tray_overlap import scene, surface
from lab_tray_flow import store_tray
from lab_tray_motion import TrayMotion, Reservation
from lab_tray_grasp import make_grasp_plan
from lab_tray_overlap import estimate_item_pose
from lab_tray_types import TrayUncertain, TrayPlanExpired
from lab_entry import item_grasp_depth

TEACHING = {"tray_corner_a": {"tcp": [0., 0., 0.]}, "tray_corner_b": {"tcp": [300., 300., 0.]},
            "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}


class FakeExecutor:
    def __init__(self):
        self.motion = Mock()
        self.record = Mock()
        self.pending, self.events = [], []
        self.reason, self.in_hand = "no_space", False

    def close(self):
        self.events.append("close")
        for label in self.pending:
            self.record(label, "BELONGING", "drawer:main:level:2")
        self.pending.clear()

    def park(self):
        self.close()
        self.events.append("park")

    def find_slot(self, plan):
        self.events.append(("slot", plan.label))
        return object()

    def find_slots(self, plans):
        for plan in plans:
            reservation = self.find_slot(plan)
            if reservation is not None:
                return plan, reservation
        return None

    def refresh_slot(self, plan, reservation):
        self.events.append(("refresh", plan.label))
        return reservation

    def execute(self, plan, *args):
        self.events.append(("execute", plan.label, plan.observation_time))
        self.pending.append(plan.label)

    def store_overlap(self, plans, observation, correction):
        # 원본 본체의 한 물품 처리 완료를 모의한다. 실제 본체 검사는 별도 통합 회귀에서 수행한다.
        choice = self.find_slots(plans)
        if choice is None:
            return None
        selected, reservation = choice
        reservation = self.refresh_slot(selected, reservation)
        self.execute(selected, reservation)
        self.close()  # 원본 본체처럼 닫기/기록이 끝나야 외부 재스캔으로 반환한다.
        return selected.label

    def store_items_original(self, observation, correction, record):
        self.events.append(("original_store", tuple(sample.label for sample in observation.items)))
        for sample in observation.items:
            record(sample.label, "BELONGING", "drawer:main:level:2")


class FlowTests(unittest.TestCase):
    def test_clear_after_rearrangement_returns_to_original_before_any_grasp(self):
        executor = FakeExecutor()
        executor.find_slots = Mock(side_effect=TrayUncertain("rearrange"))
        stack = scene(surface("candy_can", (150., 150., 38.)))
        clear = scene(surface("candy_can", (100., 100., 20.)), surface("lip_balm", (250., 200., 18.)))
        def original(observation, record):
            for sample in observation.items:
                record(sample.label, "BELONGING", "drawer:main:level:2")
        normal = Mock(side_effect=original)
        result, _, vision, _, _ = self.run_flow([stack, clear], executor=executor, normal=normal)
        self.assertTrue(result.complete)
        normal.assert_called_once()
        executor.find_slots.assert_called_once()
        self.assertEqual(2, vision.observe_tray.call_count)
        self.assertFalse(any(isinstance(e, tuple) and e[0] == "execute" for e in executor.events))

    # 이전 별도 트레이 재스캔 단계 검사 보관: 원본 수납 본체 재사용 구조에서는 실행하지 않는다.
    # def test_clear_after_drawer_observation_returns_to_original_without_new_grasp(self):
    #     stack = scene(surface(), surface("lip_balm", (150., 150., 35.)))
    #     clear = scene(surface(), surface("lip_balm", (250., 200., 18.)))
    #     def original(observation, record):
    #         for sample in observation.items:
    #             record(sample.label, "BELONGING", "drawer:main:level:2")
    #     normal = Mock(side_effect=original)
    #     result, executor, _, _, _ = self.run_flow([stack, clear], normal=normal)
    #     self.assertTrue(result.complete)
    #     normal.assert_called_once()
    #     self.assertFalse(any(isinstance(e, tuple) and e[0] == "execute" for e in executor.events))

    def test_normal_depth_matches_original_when_common_coordinates_have_offset(self):
        from lab_entry import LabMotion
        from lab_entry_vision import ItemDetection
        item = surface("candy_can", (150., 150., 35.))
        observation = scene(item)
        points = observation.points.copy()
        points[observation.point_labels == "", 2] += 15.  # 트레이 면을 포함한 같은 관측 좌표의 편차
        detection = ItemDetection("candy_can", (150., 150., 35.), 40., 0.,
                                  ((-20., -38.), (20., -38.), (20., 38.), (-20., 38.)))
        observation = replace(observation, points=points, scan_detections=[detection])
        baseline = object.__new__(LabMotion)
        baseline.teaching = TEACHING
        expected, _ = baseline.prepare_picks([detection], -10.)
        actual = []
        def original(current, record):
            picks, _ = baseline.prepare_picks(current.scan_detections, -10.)
            actual.extend(picks)
            record("candy_can", "BELONGING", "drawer:main:level:2")
        with patch("lab_tray_flow.make_grasp_plan", side_effect=AssertionError("normal used new grasp")):
            result, _, _, _, _ = self.run_flow([observation], normal=original)
        self.assertTrue(result.complete)
        self.assertEqual(expected[0]["pick"], actual[0]["pick"])
        self.assertAlmostEqual(6., actual[0]["pick"][2])

    def test_normal_pick_targets_and_openings_match_original_for_one_some_and_all_classes(self):
        from lab_entry import LabMotion, ITEMS
        from lab_entry_vision import ItemDetection
        from lab_tray_types import DIMENSIONS_MM
        positions = ((70., 70.), (230., 70.), (70., 230.), (230., 230.))
        for labels in (("candy_can",), ("candy_can", "ear_phone_case"), ITEMS):
            for offset in (0., 15.):
                with self.subTest(labels=labels, offset=offset):
                    samples, detections = [], []
                    for label, xy in zip(labels, positions):
                        thickness, width, length = sorted(DIMENSIONS_MM[label])
                        xyz = (*xy, thickness + offset)
                        samples.append(surface(label, xyz))
                        footprint = ((-width / 2, -length / 2), (width / 2, -length / 2),
                                     (width / 2, length / 2), (-width / 2, length / 2))
                        detections.append(ItemDetection(label, xyz, width, 0., footprint))
                    observation = scene(*samples)
                    points = observation.points.copy()
                    points[observation.point_labels == "", 2] += offset
                    observation = replace(observation, points=points, scan_detections=detections)
                    original = object.__new__(LabMotion)
                    original.teaching = TEACHING
                    expected, _ = original.prepare_picks(detections, -10.)
                    actual = []
                    def normal(current, record):
                        self.assertIs(detections, current.scan_detections)
                        prepared, _ = original.prepare_picks(current.scan_detections, -10.)
                        actual.extend(prepared)
                        for label in labels:
                            record(label, "BELONGING", "drawer:main:level:2")
                    with patch("lab_tray_flow.make_grasp_plan", side_effect=AssertionError("clear used new grasp")):
                        result, _, _, _, _ = self.run_flow([observation], normal=normal)
                    self.assertTrue(result.complete)
                    self.assertEqual(expected, actual)

    def test_original_scan_error_cannot_enter_clear_storage(self):
        observation = replace(scene(surface()), scan_error="original planar scan rejected")
        result, _, vision, dialog, normal = self.run_flow([observation] * 4, responses=("timeout",))
        self.assertFalse(result.complete)
        self.assertEqual(4, vision.observe_tray.call_count)
        normal.assert_not_called()
        dialog.wait_for_rearrangement.assert_called_once()

    def test_expired_plan_reobserves_without_requesting_user_rearrangement(self):
        executor = FakeExecutor()
        original = executor.execute
        attempts = []
        def execute(plan, *args):
            attempts.append(plan.observation_time)
            if len(attempts) == 1:
                raise TrayPlanExpired("CPU time")
            return original(plan, *args)
        executor.execute = execute
        stack = scene(surface("lip_balm", (150., 150., 35.)))
        fresh = replace(stack, observed_at=99.)
        result, executor, vision, dialog, _ = self.run_flow([stack, fresh, scene()], executor=executor)
        self.assertTrue(result.complete)
        self.assertEqual([42., 99.], attempts)
        self.assertEqual(3, vision.observe_tray.call_count)
        dialog.wait_for_rearrangement.assert_not_called()
        self.assertEqual(15., executor.max_plan_age_seconds)

    def test_repeated_expiry_stops_after_four_attempts_without_prompt(self):
        executor = FakeExecutor()
        executor.execute = Mock(side_effect=TrayPlanExpired("CPU time"))
        stack = scene(surface("lip_balm", (150., 150., 35.)))
        result, _, _, dialog, _ = self.run_flow([stack] * 8, executor=executor)
        self.assertFalse(result.complete)
        self.assertEqual(("lip_balm",), result.deferred)
        self.assertEqual(4, executor.execute.call_count)
        dialog.wait_for_rearrangement.assert_not_called()

    def test_transient_last_frame_loss_reobserves_without_prompt(self):
        bad = replace(scene(surface()), retry_reason="last frame depth missing")
        def normal(observation, record):
            record("car_key", "BELONGING", "drawer:main:level:2")
        result, _, vision, dialog, _ = self.run_flow([bad, scene(surface())], normal=normal)
        self.assertTrue(result.complete)
        self.assertEqual(2, vision.observe_tray.call_count)
        dialog.wait_for_rearrangement.assert_not_called()

    def test_persistent_depth_loss_prompts_only_after_four_observations(self):
        bad = replace(scene(surface()), retry_reason="last frame depth missing")
        result, _, vision, dialog, _ = self.run_flow([bad] * 4, responses=("timeout",))
        self.assertFalse(result.complete)
        self.assertEqual(4, vision.observe_tray.call_count)
        dialog.wait_for_rearrangement.assert_called_once()

    def test_automatic_retries_do_not_consume_rearrangement_requests(self):
        bad = replace(scene(surface()), retry_reason="last frame depth missing")
        result, _, vision, dialog, _ = self.run_flow([bad] * 16, responses=("confirmed",) * 3)
        self.assertFalse(result.complete)
        self.assertEqual(16, vision.observe_tray.call_count)
        self.assertEqual(3, dialog.wait_for_rearrangement.call_count)

    def test_retry_exception_cannot_move_a_held_item(self):
        executor = FakeExecutor()
        executor.in_hand = True
        bad = replace(scene(surface()), retry_reason="last frame depth missing")
        with self.assertRaisesRegex(RuntimeError, "파지 상태"):
            self.run_flow([bad], executor=executor)
        self.assertNotIn("close", executor.events)

    def run_flow(self, observations, *, executor=None, normal=None, responses=("confirmed",)):
        vision, dialog = Mock(), Mock()
        vision.observe_tray.side_effect = observations
        dialog.wait_for_rearrangement.side_effect = responses
        executor = executor or FakeExecutor()
        normal = normal or Mock()
        with patch("lab_tray_flow.time.sleep"), patch("lab_tray_flow.check_grasp_clearance") as extra_guard:
            result = store_tray(vision, Mock(), object(), TEACHING, dialog, executor,
                                normal, item_grasp_depth, -10., geometry=Mock())
        extra_guard.assert_not_called()  # 기존 출근에 없는 점군 차단이 다시 연결되지 않아야 한다.
        return result, executor, vision, dialog, normal

    def test_clear_scene_calls_original_function(self):
        def original(observation, record):
            record("car_key", "BELONGING", "drawer:main:level:2")
        normal = Mock(side_effect=original)
        result, executor, _, _, _ = self.run_flow([scene(surface())], normal=normal)
        normal.assert_called_once()
        self.assertTrue(result.complete)
        self.assertEqual(("car_key",), result.stored)
        self.assertFalse(any(isinstance(e, tuple) and e[0] == "execute" for e in executor.events))

    def test_stored_upper_returns_after_original_close_and_record(self):
        stacked = scene(surface(), surface("lip_balm", (150., 150., 35.)))
        fresh = replace(stacked, observed_at=99.)
        lower = replace(scene(surface()), observed_at=100.)
        result, executor, _, _, normal = self.run_flow([stacked, lower])
        self.assertTrue(result.complete)
        self.assertEqual(("car_key", "lip_balm"), result.stored)
        self.assertLess(executor.events.index(("slot", "lip_balm")), executor.events.index(("execute", "lip_balm", 42.)))
        self.assertEqual(2, executor.events.count("close"))  # 원본 한 물품 닫기/기록 후 일반 분기로 인계한다.
        normal.assert_not_called()  # 고정 슬롯의 같은 위치에 중복 배치하지 않는다.
        self.assertIn(("original_store", ("car_key",)), executor.events)
        self.assertFalse(any(e[:2] == ("execute", "car_key") for e in executor.events if isinstance(e, tuple)))

    def test_confirmation_reobserves_instead_of_reusing_old_plan(self):
        uncertain = replace(scene(surface()), issues=("depth uncertain",))
        def original(observation, record):
            record("car_key", "BELONGING", "drawer:main:level:2")
        result, executor, vision, dialog, _ = self.run_flow([uncertain, scene(surface())], normal=original)
        self.assertTrue(result.complete)
        self.assertEqual(2, vision.observe_tray.call_count)
        dialog.wait_for_rearrangement.assert_called_once()
        self.assertIn("park", executor.events)

    def test_timeout_preserves_stored_items_and_reports_remaining(self):
        stack = scene(surface(), surface("lip_balm", (150., 150., 35.)))
        uncertain = replace(scene(surface()), issues=("depth uncertain",))
        result, _, _, _, _ = self.run_flow([stack, uncertain], responses=("timeout",))
        self.assertFalse(result.complete)
        self.assertEqual(("lip_balm",), result.stored)
        self.assertEqual(("car_key",), result.deferred)

    def test_initial_plus_two_rearrangements(self):
        uncertain = replace(scene(surface()), issues=("uncertain",))
        result, _, vision, dialog, _ = self.run_flow([uncertain] * 4, responses=("confirmed",) * 3)
        self.assertFalse(result.complete)
        self.assertEqual(3, dialog.wait_for_rearrangement.call_count)
        self.assertEqual(4, vision.observe_tray.call_count)

    def test_no_space_never_picks_or_requests_tray_rearrangement(self):
        executor = FakeExecutor()
        executor.find_slot = Mock(return_value=None)
        stack = scene(surface("lip_balm", (150., 150., 35.)))
        result, executor, _, dialog, _ = self.run_flow([stack], executor=executor)
        self.assertFalse(result.complete)
        self.assertEqual(("lip_balm",), result.deferred)
        dialog.wait_for_rearrangement.assert_not_called()
        self.assertFalse(any(isinstance(e, tuple) and e[0] == "execute" for e in executor.events))

    def test_motion_error_is_not_converted_to_rearrangement_or_auto_close(self):
        executor = FakeExecutor()
        executor.execute = Mock(side_effect=RuntimeError("robot error"))
        stack = scene(surface("lip_balm", (150., 150., 35.)))
        with self.assertRaisesRegex(RuntimeError, "robot error"):
            self.run_flow([stack, stack], executor=executor)
        self.assertNotIn("close", executor.events)

    def test_disappeared_unstored_item_does_not_mean_complete(self):
        uncertain = replace(scene(surface()), issues=("uncertain",))
        result, _, _, _, _ = self.run_flow([uncertain] + [scene()] * 4, responses=("confirmed", "timeout"))
        self.assertFalse(result.complete)
        self.assertEqual(("car_key",), result.deferred)

    def test_other_upper_candidate_is_stored_when_first_has_no_space(self):
        executor = FakeExecutor()
        attempts = []
        def find(plan):
            attempts.append(plan.label)
            return None if plan.label == "ear_phone_case" else object()
        executor.find_slot = find
        ear = surface("ear_phone_case", (80., 150., 50.))
        lip = surface("lip_balm", (230., 150., 40.))
        both = scene(ear, lip)
        result, executor, _, dialog, _ = self.run_flow([both, scene(ear)], executor=executor)
        self.assertEqual(("lip_balm",), result.stored)
        self.assertEqual(("ear_phone_case",), result.deferred)
        self.assertEqual(["ear_phone_case", "lip_balm", "ear_phone_case"], attempts)
        dialog.wait_for_rearrangement.assert_not_called()

    def test_unstorable_upper_does_not_allow_picking_blocked_lower(self):
        executor = FakeExecutor()
        executor.find_slot = Mock(return_value=None)
        stacked = scene(surface(), surface("lip_balm", (150., 150., 35.)))
        result, _, _, _, _ = self.run_flow([stacked], executor=executor)
        self.assertFalse(result.complete)
        self.assertEqual(["lip_balm"], [c.args[0].label for c in executor.find_slot.call_args_list])

    def test_depthless_detection_is_remembered_across_dropout(self):
        from test_lab_tray_observation import CALIBRATION, virtual_camera, TEACHING as CAMERA_TEACHING
        vision, robot, found, _ = virtual_camera(depthless=True)
        with patch("lab_entry_vision._predict", return_value=found):
            bad = vision.observe_tray(robot, CALIBRATION, CAMERA_TEACHING)
        self.assertEqual((), bad.items)
        self.assertEqual(("lip_balm",), bad.detected_labels)
        result, _, _, dialog, _ = self.run_flow([bad] + [scene()] * 3, responses=("timeout",))
        self.assertFalse(result.complete)
        self.assertEqual((), result.stored)
        self.assertEqual(("lip_balm",), result.deferred)
        dialog.wait_for_rearrangement.assert_called_once()

    def test_depthless_detection_can_finish_when_valid_observation_returns(self):
        bad = replace(scene(), detected_labels=("lip_balm",), retry_reason="no depth")
        valid = scene(surface("lip_balm", (150., 150., 18.)))
        def normal(observation, record):
            record("lip_balm", "BELONGING", "drawer:main:level:2")
        result, _, _, dialog, _ = self.run_flow([bad, valid], normal=normal)
        self.assertTrue(result.complete)
        self.assertEqual(("lip_balm",), result.stored)
        dialog.wait_for_rearrangement.assert_not_called()


class MotionAdapterTests(unittest.TestCase):
    def test_clear_handover_reuses_original_planned_storage_with_unchanged_detections(self):
        motion, vision, record = Mock(), Mock(), Mock()
        floors = {2: {}}
        adapter = TrayMotion(motion, vision, "calibration", floors, (2, 1), record)
        detections = [object()]
        observation = SimpleNamespace(scan_detections=detections, scan_error="")
        adapter.store_items_original(observation, -10., record)
        motion.store_items_planned.assert_called_once_with(
            detections, (2, 1), floors, vision, "calibration", -10., record)
        self.assertIs(detections, motion.store_items_planned.call_args.args[0])

    def execute_fixture(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts/card_tracker"))
        activity, motion, robot = Mock(), Mock(place_gap_mm=-3.), Mock()
        motion.robot = robot
        motion.teaching = TEACHING
        robot.request.side_effect = lambda key, **kwargs: SimpleNamespace(pos=[0.] * 6) if key == "joints" else SimpleNamespace(conv_posx=[150., 150., 300., 0., 180., 0.])
        robot.tcp.return_value = ([150., 150., 300., 0., 180., 0.], 0)
        robot.camera_target_joints.return_value = np.zeros(6)
        robot.check_segments.return_value = True
        robot.view_joints = {}
        for name, call in (("line", motion.line), ("grip", motion.grip_item), ("joint", motion.joint),
                           ("release", robot.gripper), ("lower", motion.lower_to_place)):
            activity.attach_mock(call, name)
        plan = make_grasp_plan(estimate_item_pose(surface("lip_balm", (150., 150., 40.), tilt=20.)), [0., 180., 0.], 42., -10., item_grasp_depth)
        adapter = TrayMotion(motion, Mock(), None, {}, (2,), Mock())
        adapter.level = 2
        reservation = Reservation(2, {}, None, SimpleNamespace(xy=(0., 0.), rotation_deg=0.))
        return adapter, plan, reservation, activity

    def execute(self, adapter, plan, reservation, *, now=42.):
        with patch("lab_tray_motion.time.sleep"), patch("lab_tray_motion.time.monotonic", return_value=now), patch("lab_arm_clearance.path_problem", return_value=None), patch("lab_tray_motion.check_grasp_clearance"), patch("lab_tray_motion.space.floor_plane", return_value=(0., 0., 0.)):
            adapter.execute(plan, reservation, None, None, 0., Mock())

    def test_actual_adapter_orders_pick_lift_align_then_place(self):
        adapter, plan, reservation, activity = self.execute_fixture()
        self.execute(adapter, plan, reservation)
        lines = [c.args[0] for c in activity.line.call_args_list]
        self.assertEqual(list(plan.pick), lines[0])
        self.assertEqual(list(plan.lift), lines[1])
        self.assertEqual(list(plan.aligned), lines[2])
        names = [c[0] for c in activity.mock_calls]
        self.assertLess(names.index("grip"), names.index("joint"))
        self.assertLess(names.index("lower"), names.index("release"))
        self.assertEqual(["lip_balm"], adapter.pending)
        self.assertFalse(adapter.in_hand)

    def test_error_after_grasp_leaves_grip_and_drawer_unchanged(self):
        adapter, plan, reservation, activity = self.execute_fixture()
        def line(target, **kwargs):
            if target == list(plan.lift):
                raise RuntimeError("lift failure")
        adapter.motion.line.side_effect = line
        with self.assertRaisesRegex(RuntimeError, "lift failure"):
            self.execute(adapter, plan, reservation)
        self.assertTrue(adapter.in_hand)
        activity.release.assert_not_called()
        adapter.motion.drawer.assert_not_called()

    def test_no_additional_fifteen_second_limit_overrides_original_motion(self):
        adapter, plan, reservation, _ = self.execute_fixture()
        # 이전 15초 차단 기대는 요구사항 변경으로 폐기. 재관측은 flow에서 유지한다.
        self.execute(adapter, plan, reservation, now=100.)
        adapter.motion.open_for_item.assert_called_once()
        adapter.motion.robot.move_camera_view.assert_called()

    def test_read_only_wrist_rejection_holds_before_picking(self):
        adapter, plan, reservation, _ = self.execute_fixture()
        from track_card_v2 import PathRejected
        from lab_entry import LabMotion
        adapter.motion.robot.check_segments.side_effect = PathRejected("wrist singularity")
        # 기존 실제 line()을 호출해 그 안의 IK 거부가 파지 전에 전파되는지 검증한다.
        adapter.motion.line = lambda target, **kwargs: LabMotion.line(adapter.motion, target, **kwargs)
        with self.assertRaisesRegex(PathRejected, "wrist singularity"):
            self.execute(adapter, plan, reservation)
        adapter.motion.grip_item.assert_not_called()
        self.assertFalse(adapter.in_hand)

    def test_same_level_stays_open_and_records_after_close(self):
        activity = Mock()
        motion = Mock(place_gap_mm=-3., wall_push=False)
        activity.attach_mock(motion.drawer, "drawer")
        activity.attach_mock(activity.record, "record_store")
        floor = {"observe_joints": [0.] * 6}
        vision = Mock()
        adapter = TrayMotion(motion, vision, None, {2: floor}, (2,), activity.record)
        plan = make_grasp_plan(estimate_item_pose(surface("lip_balm", (150., 150., 35.))), [0., 180., 0.], 42., -10., item_grasp_depth)
        placement = SimpleNamespace(xy=(0., 0.), rotation_deg=0.)
        with patch("lab_tray_motion.time.sleep"), patch("lab_tray_motion.space.build_occupancy", return_value=SimpleNamespace(trusted=True)) as build, patch("lab_tray_motion.space.plan_items", return_value=({0: placement}, {})):
            adapter.find_slot(plan)
            adapter.pending.append("lip_balm")
            adapter.find_slot(plan)
        self.assertTrue(all(call.kwargs["unknown_blocks"] is False for call in build.call_args_list))
        motion.drawer.assert_called_once_with(2, True)
        activity.record.assert_not_called()
        adapter.close()
        self.assertEqual((2, False), motion.drawer.call_args.args)
        activity.record.assert_called_once_with("lip_balm", "BELONGING", "drawer:main:level:2")

    def test_held_object_prevents_auto_close(self):
        adapter = TrayMotion(Mock(), Mock(), None, {}, (2,), Mock())
        adapter.in_hand = True
        with self.assertRaises(RuntimeError):
            adapter.close()
        adapter.motion.drawer.assert_not_called()

    def test_release_height_uses_rotated_object_and_sloped_floor(self):
        motion = Mock(place_gap_mm=-3.)
        adapter = TrayMotion(motion, Mock(), None, {}, (2,), Mock())
        plan = make_grasp_plan(estimate_item_pose(surface("lip_balm", (150., 150., 40.), tilt=20.)), [0., 180., 0.], 42., -10., item_grasp_depth)
        placement = SimpleNamespace(xy=(30., 40.), rotation_deg=30.)
        with patch("lab_tray_motion.space.floor_plane", return_value=(.02, -.01, 10.)):
            above, release = adapter.place_poses(plan, {}, placement)
        vertices = Rotation.from_euler("z", 30., degrees=True).apply(plan.stored_vertices) + release[:3]
        gaps = vertices[:, 2] - (.02 * vertices[:, 0] - .01 * vertices[:, 1] + 10.)
        self.assertAlmostEqual(-3., min(gaps))
        self.assertAlmostEqual(70., above[2] - release[2])


if __name__ == "__main__":
    unittest.main()
