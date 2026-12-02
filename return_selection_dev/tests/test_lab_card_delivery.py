"""카드 회수 순서·당김 조건·오류 시 개방 차단. ROS와 실물 장비를 사용하지 않는다."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_departure as dep


class CardDeliveryTests(unittest.TestCase):
    def fixture(self, forces=None):
        hardware, storage = Mock(), Mock()
        hardware.motion.soft_grip = False
        hardware.motion.pose_reachable.return_value = True
        hardware.motion.teaching = {
            "tray_pick_axis": {"tcp": [325., 0., 10., 0., 180., 0.]},
            "tray_corner_a": {"tcp": [195., -125., 10., 0., 180., 0.]},
            "tray_corner_b": {"tcp": [535., 125., 10., 0., 180., 0.]}}
        item = SimpleNamespace(item_id="jihwan_card", owner_id="jihwan", kind="ACCESS_CARD", status="STORED", updated_at="stamp")
        storage.list_items.return_value = [dict(item_id=item.item_id, updated_at="stamp", status="STORED")]
        handler = dep.CardDelivery(storage, "jihwan", hardware, None)
        handler.poses = {"person": "유지환", "front_location": "오른쪽 아래", "holders": {},
                         "view": {"posj": [10.] * 6, "posx": [0.] * 6},
                         "pre_pick": {"posj": [20.] * 6, "posx": [1.] * 6},
                         "pick": {"posj": [30.] * 6, "posx": [2.] * 6}}
        handler.receipt = dict(actual_joints=[40.] * 6, actual_tcp=[0., 0., 100., 0., 180., 0.])
        handler.preflight, handler.require_settings_match = Mock(), Mock()
        handler.choose_entry_mode = Mock(return_value="movel")
        hardware.vision.observe_holder_card.return_value = dict(user_id="jihwan")
        robot = hardware.motion.robot
        robot.tcp.return_value = (handler.receipt["actual_tcp"], 0)
        samples = iter([[0., 0., 0.]] * 10 + (forces if forces is not None else [[4., 0., -4.]] * 2))
        def request(key, **kwargs):
            if key != "departure_force":
                raise AssertionError(key)
            try:
                sample = next(samples)
            except StopIteration:
                sample = [0., 0., 0.]
            if isinstance(sample, Exception):
                raise sample
            return SimpleNamespace(tool_force=[*sample, 0., 0., 0.])
        robot.request.side_effect = request
        return handler, item, hardware

    def deliver(self, handler, item):
        tick = [0.]
        original = dep.wait_for_card_pull
        def wait(robot, **kwargs):
            return original(robot, **kwargs, clock=lambda: tick[0], sleep=lambda seconds: tick.__setitem__(0, tick[0] + seconds))
        with patch.object(dep, "wait_for_card_pull", side_effect=wait), patch.object(dep.time, "sleep"):
            handler.deliver(item)

    def test_card_goes_to_receipt_pose_without_a_second_holder_view(self):
        handler, item, hardware = self.fixture()
        self.deliver(handler, item)
        joints = [c.args[1] for c in hardware.motion.joint.call_args_list]
        self.assertEqual([[10.] * 6, [20.] * 6, [40.] * 6], joints)
        self.assertEqual([[2.] * 6, [1.] * 6], [c.args[0] for c in hardware.motion.line.call_args_list])
        self.assertEqual(["o", "c", "o"], [c.args[0] for c in hardware.motion.robot.gripper.call_args_list])
        self.assertEqual(12, hardware.motion.robot.request.call_count)
        hardware.dialog.say.assert_called_once_with("출입증을 받아주세요.")

    def test_missing_pull_or_force_failure_never_opens_after_grasp(self):
        for forces in ([[0., 0., -4.]] * 300, [RuntimeError("외력 조회 실패")]):
            handler, item, hardware = self.fixture(forces)
            with self.assertRaises(dep.ItemMotionError):
                self.deliver(handler, item)
            self.assertEqual(["o", "c"], [c.args[0] for c in hardware.motion.robot.gripper.call_args_list])

    def test_missing_card_never_moves_to_pick(self):
        handler, item, hardware = self.fixture()
        hardware.vision.observe_holder_card.side_effect = RuntimeError("본인 카드 없음")
        with self.assertRaises(dep.ItemMotionError) as caught:
            self.deliver(handler, item)
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)
        hardware.motion.line.assert_not_called()
        self.assertEqual(["o"], [c.args[0] for c in hardware.motion.robot.gripper.call_args_list])

    def test_runtime_move_error_never_falls_back_or_opens(self):
        handler, item, hardware = self.fixture()
        hardware.motion.line.side_effect = RuntimeError("이동 실패")
        with self.assertRaises(dep.ItemMotionError):
            self.deliver(handler, item)
        self.assertEqual(1, hardware.motion.line.call_count)
        self.assertEqual(2, hardware.motion.joint.call_count)
        self.assertEqual(["o"], [c.args[0] for c in hardware.motion.robot.gripper.call_args_list])

    def test_entry_selection_uses_only_preflight_rejection_for_fallback(self):
        handler, _, hardware = self.fixture()
        class PathRejected(RuntimeError):
            pass
        with patch.dict(sys.modules, {"track_card_v2": SimpleNamespace(PathRejected=PathRejected)}):
            hardware.motion.robot.check_segments.return_value = True
            self.assertEqual("movel", dep.CardDelivery.choose_entry_mode(handler))
            hardware.motion.robot.check_segments.side_effect = PathRejected("손목 경로 부적합")
            self.assertEqual("movej", dep.CardDelivery.choose_entry_mode(handler))
            hardware.motion.robot.check_segments.side_effect = RuntimeError("조회 서비스 실패")
            with self.assertRaises(RuntimeError):
                dep.CardDelivery.choose_entry_mode(handler)

if __name__ == "__main__":
    unittest.main()
