"""원본 수납 본체와 실행 어댑터의 실패 계약. 모든 장비·기록·시간 대기는 Mock이다.

같은 시험을 현재 로컬과 최신 main 사본에 실행한다. 최신 본체의 except/finally 복구가
추가 그리퍼 명령을 만들지 않는지 오류 발생 시점 이후의 명령으로 판단한다.
"""
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, call, patch
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "scripts"),
                str(Path(__file__).resolve().parent)]
import lab_entry as lab
import lab_drawer_space as space
from lab_tray_grasp import make_grasp_plan
from lab_tray_overlap import estimate_item_pose
from lab_tray_original import SessionStoreAdapter, OverlapStoreAdapter, overlap_execution_poses
from test_lab_tray_integration import session_fixture


class ExecutionContractTests(unittest.TestCase):
    def fixture(self):
        owner, events, stacked, clear, _ = session_fixture()
        owner.begin_session()
        sample = next(s for s in stacked.items if s.label == "candy_can")
        plan = make_grasp_plan(estimate_item_pose(sample), [0., 180., 0.], stacked.observed_at,
                               -10., lab.item_grasp_depth, source_xyz=sample.center)
        adapter = OverlapStoreAdapter(owner, plan, sample.center, observation=stacked)
        return owner, events, stacked, clear, plan, adapter

    def run_adapter(self, adapter, owner):
        with patch("lab_entry.time.sleep"), redirect_stdout(io.StringIO()):
            return adapter.run(-10., owner.queue_record)

    def test_grip_lift_interrupt_and_release_faults_preserve_original_error_without_cleanup(self):
        for stage in ("grip", "lift", "interrupt", "release"):
            with self.subTest(stage=stage):
                owner, events, _, _, plan, adapter = self.fixture()
                error = KeyboardInterrupt() if stage == "interrupt" else RuntimeError("synthetic " + stage)
                failed = [False]
                commands = []
                def grip(label):
                    if stage in ("grip", "interrupt"):
                        failed[0] = True
                        raise error
                owner.motion.grip_item.side_effect = grip
                def line(*args, **kwargs):
                    if owner.in_hand and stage == "lift":
                        failed[0] = True
                        raise error
                    events.append(("line", args, kwargs))
                owner.motion.line.side_effect = line
                def gripper(command):
                    if stage == "release":
                        failed[0] = True
                        raise error
                    commands.append((command, failed[0]))
                owner.motion.robot.gripper.side_effect = gripper
                with self.assertRaises(type(error)) as caught:
                    self.run_adapter(adapter, owner)
                self.assertIs(caught.exception, error)
                self.assertIs(owner.execution_error, error)
                self.assertIs(owner.motion.tray_execution_error, error)
                self.assertTrue(owner.in_hand)
                self.assertTrue(owner.motion.tray_in_hand)
                self.assertEqual(owner.level, 2)
                self.assertEqual(owner.motion.open_drawer_level, 2)
                self.assertFalse(any(after for _, after in commands))
                self.assertEqual([(2, True)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
                owner.record.assert_not_called()
                self.assertFalse(owner._pending_records)

    def test_guard_runs_immediately_before_descent_and_close_and_keeps_execution_poses(self):
        owner, _, observation, _, plan, adapter = self.fixture()
        owner.before_pick = Mock()
        self.run_adapter(adapter, owner)
        self.assertEqual(owner.before_pick.call_args_list, [call(observation, "candy_can"), call(observation, "candy_can")])
        expected = overlap_execution_poses(plan)
        for invocation, pose in zip(owner.motion.line.call_args_list[:3], expected):
            np.testing.assert_allclose(invocation.args[0], pose)
        self.assertFalse(owner.in_hand)
        self.assertFalse(owner.motion.tray_in_hand)
        self.assertIsNone(owner.motion.tray_execution_error)
        self.assertEqual(owner.motion.robot.gripper.call_args_list[0], call(str(adapter.opening)))
        self.assertEqual([p[0] for p in owner._pending_records], ["candy_can"])

    def test_guard_expiry_never_descends_or_closes_and_is_not_replaced_by_drawer_error(self):
        for when in ("descent", "close"):
            with self.subTest(when=when):
                owner, _, observation, _, _, adapter = self.fixture()
                from lab_tray_types import TrayPlanExpired
                error = TrayPlanExpired("synthetic original frames expired")
                owner.before_pick = Mock(side_effect=[error] if when == "descent" else [None, error])
                with self.assertRaises(TrayPlanExpired) as caught:
                    self.run_adapter(adapter, owner)
                self.assertIs(caught.exception, error)
                self.assertFalse(owner.in_hand)
                self.assertEqual(owner.motion.line.call_count, 0 if when == "descent" else 1)
                owner.motion.grip_item.assert_not_called()
                owner.motion.robot.gripper.assert_not_called()
                self.assertEqual([(2, True)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
                self.assertFalse(owner._pending_records)

    def test_original_normal_store_receives_observation_guard(self):
        owner, _, _, observation, _, _ = self.fixture()
        owner.before_pick = Mock()
        with patch("lab_entry.time.sleep"), redirect_stdout(io.StringIO()):
            placed = owner.store_items_original(observation, -10., owner.record)
        self.assertEqual(placed, ("ear_phone_case",))
        self.assertEqual(owner.before_pick.call_args_list,
                         [call(observation, "ear_phone_case"), call(observation, "ear_phone_case")])

    def test_callback_cannot_swallow_a_guarded_hardware_failure(self):
        owner, _, observation, _, _, _ = self.fixture()
        adapter = SessionStoreAdapter(owner, observation=observation)
        error = RuntimeError("synthetic callback grip failure")
        owner.motion.grip_item.side_effect = error
        def callback():
            try:
                adapter.grip_item("candy_can")
            except RuntimeError:
                pass
            return []
        with self.assertRaises(RuntimeError) as caught:
            adapter.run_callback(callback)
        self.assertIs(caught.exception, error)
        self.assertTrue(owner.in_hand)
        owner.motion.robot.gripper.assert_not_called()

    def test_original_sleep_interrupt_after_release_never_starts_cleanup(self):
        owner, _, _, _, _, adapter = self.fixture()
        error = KeyboardInterrupt()
        released = [False]
        raised = [False]
        commands = []
        def gripper(command):
            commands.append((command, raised[0]))
            if command == str(adapter.opening):
                released[0] = True
        owner.motion.robot.gripper.side_effect = gripper
        def sleep(_seconds):
            if released[0]:
                raised[0] = True
                raise error
        with patch("lab_entry.time.sleep", side_effect=sleep), redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt) as caught:
                adapter.run(-10., owner.queue_record)
        self.assertIs(caught.exception, error)
        self.assertIs(owner.execution_error, error)
        self.assertTrue(released[0])
        self.assertFalse(owner.in_hand)
        self.assertFalse(any(after for _, after in commands))
        self.assertEqual(commands, [(str(adapter.opening), False)])
        self.assertEqual([(2, True)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
        owner.record.assert_not_called()

    def test_normal_run_inside_callers_except_does_not_adopt_ambient_exception(self):
        owner, _, _, _, _, adapter = self.fixture()
        ambient = ValueError("already handled by caller")
        try:
            raise ambient
        except ValueError:
            self.run_adapter(adapter, owner)
        self.assertIsNone(owner.execution_error)
        self.assertIsNone(owner.motion.tray_execution_error)
        self.assertFalse(owner.in_hand)
        self.assertEqual([p[0] for p in owner._pending_records], ["candy_can"])

    def test_latest_original_confirmation_interrupt_after_release_never_starts_cleanup(self):
        if "drawer_closed" not in lab.LabMotion.store_items.__code__.co_varnames:
            self.skipTest("최신 고정 슬롯 본체의 finally는 원격 사본에서 확인합니다.")
        owner, _, _, observation, _, _ = self.fixture()
        owner.motion.teaching = {**owner.motion.teaching,
            "drawer_center_above": {"tcp": [150., 150., 220., 0., 180., 0.], "level": 2},
            "drawer_center_place": {"tcp": [150., 150., 150., 0., 180., 0.], "level": 2}}
        adapter = SessionStoreAdapter(owner, observation=observation)
        error = KeyboardInterrupt()
        raised = [False]
        commands = []
        owner.motion.robot.gripper.side_effect = lambda command: commands.append((command, raised[0]))
        def confirm(message):
            if "물품이 서랍 안" in message:
                raised[0] = True
                raise error
        with patch("lab_entry.operator", side_effect=confirm), patch("lab_entry.time.sleep"), redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt) as caught:
                adapter.run_callback(lambda: lab.LabMotion.store_items(
                    adapter, observation.scan_detections, 2, -10., owner.queue_record))
        self.assertIs(caught.exception, error)
        self.assertIs(owner.execution_error, error)
        self.assertFalse(owner.in_hand)
        self.assertTrue(raised[0])
        self.assertFalse(any(after for _, after in commands))
        self.assertEqual([(2, True)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
        owner.record.assert_not_called()

    def test_failed_adapter_never_invokes_another_callback_on_reuse(self):
        owner, _, observation, _, _, _ = self.fixture()
        adapter = SessionStoreAdapter(owner, observation=observation)
        error = RuntimeError("first callback failed")
        first = Mock(side_effect=error)
        with self.assertRaises(RuntimeError):
            adapter.run_callback(first)
        second = Mock()
        with self.assertRaises(RuntimeError) as caught:
            adapter.run_callback(second)
        self.assertIs(caught.exception, error)
        second.assert_not_called()

    def test_latest_returned_failure_list_is_preserved_without_recording(self):
        if "failed_moves" not in lab.LabMotion.store_items_planned.__code__.co_varnames:
            self.skipTest("최신 main의 실패 목록 반환은 원격 사본 시험에서 확인합니다.")
        owner, _, observation, _, plan, _ = self.fixture()
        with patch("lab_entry.time.sleep"), patch.object(space, "plan_items", return_value=({}, {0: "synthetic no room"})), redirect_stdout(io.StringIO()):
            result = owner.store_overlap([plan], observation, -10.)
        self.assertIsNone(result)
        self.assertEqual(owner.last_failures, ("candy_can",))
        self.assertEqual(owner.motion.last_failures, ("candy_can",))
        self.assertIn("candy_can", owner.reason)
        owner.motion.grip_item.assert_not_called()
        owner.record.assert_not_called()


if __name__ == "__main__":
    unittest.main()
