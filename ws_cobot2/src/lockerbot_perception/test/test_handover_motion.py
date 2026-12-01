"""기존 v5 이동·경로 검사 회귀 테스트. 실제 로봇 호출은 Mock으로 대체."""
import unittest
from unittest.mock import Mock, call, patch

import numpy as np

from lockerbot_perception.vendor.card_motion.track_card import upper_grasp_point
from lockerbot_perception.vendor.card_motion.track_card_v2 import PathRejected, UnexpectedStartPose
from lockerbot_perception.vendor.card_motion.track_card_v3 import CardPose
from lockerbot_perception.track_card_v5 import (
    HandoverRobot, execute_card_grasp, handover, make_approach_plan, nearest_grasp_point,
    prepare_handover, restore_waiting_view,
)


class HandoverTests(unittest.TestCase):
    def setUp(self):
        self.red = CardPose(
            np.array([120., 0., 0.]), np.array([1., 0., 0.]), np.array([0., 1., 0.]), label="red",
        )
        self.green = CardPose(self.red.edge, self.red.inward, self.red.normal, label="green")

    def test_selects_robot_near_end_even_if_the_other_end_projects_higher(self):
        geometry = {"corners_mm": [
            [-25., -42., 420.], [25., -42., 420.],
            [25., 42., 420.], [-25., 42., 420.],
        ]}
        projected_top = upper_grasp_point(geometry, lambda point: point[:2])
        np.testing.assert_allclose(projected_top, [0., -42., 420.])
        # 설치된 카메라의 오프셋만큼 기준 좌표를 옮긴 뒤 실제 손끝에서 비교한다.
        calibration = np.eye(4)
        calibration[:3, 3] = [0., -40., -200.]
        tcp = [0., 50., 0., 0., 0., 0.]
        near = nearest_grasp_point(geometry, [0.] * 6, calibration, tcp_reference=tcp)
        np.testing.assert_allclose(near, [0., 42., 420.])

    def test_camera_preview_selects_end_closest_to_lens(self):
        geometry = {"corners_mm": [
            [-25., -35., 450.], [25., -35., 450.],
            [25., 35., 400.], [-25., 35., 400.],
        ]}
        near = nearest_grasp_point(geometry, None, None)
        np.testing.assert_allclose(near, [0., 35., 400.])

    def test_legacy_cartesian_view_uses_validated_joint_target_beyond_twelve_degrees(self):
        robot = HandoverRobot.__new__(HandoverRobot)
        start, destination = [0.] * 6, [100., 0., 0., 0., 0., 0.]
        target = [0., 0., 0., 0., 1., 50.]
        robot.view_joints = {}
        robot.require_path_start = Mock(return_value=(start, 1))
        robot.check_segments = Mock()
        robot.request = Mock(side_effect=[
            Mock(pos=[0.] * 6), Mock(conv_posx=start),
            Mock(conv_posj=target), Mock(conv_posx=destination), None, Mock(),
        ])
        with patch("lockerbot_perception.track_card_v5.verify_move_arrival") as verify:
            robot.move_camera_view(start, destination)
        command = robot.request.call_args
        self.assertEqual(command.args, ("view_movej",))
        self.assertEqual(command.kwargs["pos"], target)
        self.assertEqual(command.kwargs["sync_type"], 0)
        self.assertEqual(command.kwargs["vel"], 27.0)
        self.assertEqual(robot.view_joints[tuple(destination)], target)
        robot.check_segments.assert_not_called()
        verify.assert_called_once_with(robot, destination)

    def test_legacy_recovery_picks_less_rotation_from_two_wrist_configurations(self):
        robot = HandoverRobot.__new__(HandoverRobot)
        current = np.array([0.74, 10.92, 86.67, -0.38, 81.85, 93.22])
        opposite = [-0.4, -14.18, 115.7, -1.41, -16.5, 90.79]
        destination = [100., 0., 0., 0., 0., 0.]
        robot.view_joints = {}
        robot.request = Mock(side_effect=[
            Mock(conv_posj=[-0.4, -14.18, 115.7, 178.59, 16.5, -89.21]),
            Mock(conv_posx=destination),
            Mock(conv_posj=opposite),
            Mock(conv_posx=destination),
        ])
        selected = robot.camera_target_joints(destination, current, 2)
        np.testing.assert_allclose(selected, opposite)
        ik_calls = [entry for entry in robot.request.call_args_list if entry.args == ("ik",)]
        self.assertEqual([entry.kwargs["sol_space"] for entry in ik_calls], [2, 3])

    def test_legacy_view_with_wrong_forward_pose_never_sends_motion(self):
        robot = HandoverRobot.__new__(HandoverRobot)
        start, destination = [0.] * 6, [100., 0., 0., 0., 0., 0.]
        robot.view_joints = {}
        robot.require_path_start = Mock(return_value=(start, 1))
        robot.request = Mock(side_effect=[
            Mock(pos=[0.] * 6), Mock(conv_posx=start),
            Mock(conv_posj=[0.] * 6), Mock(conv_posx=start), None,
        ])
        with self.assertRaisesRegex(PathRejected, "저장한 손끝 자세와 맞는 관절 목표"):
            robot.move_camera_view(start, destination)
        self.assertNotIn("view_movej", [item.args[0] for item in robot.request.call_args_list])

    def test_opens_gripper_before_start_position_move(self):
        timeline = Mock()
        poses = {"waiting": [0.] * 6}
        with patch("lockerbot_perception.track_card_v5.restore_waiting_view", timeline.restore):
            prepare_handover(timeline.robot, poses)
        self.assertEqual([item[0] for item in timeline.mock_calls], [
            "robot.require_standby", "robot.gripper", "restore",
        ])
        timeline.robot.gripper.assert_called_once_with("o")

    def test_ready_pose_starts_without_a_move_or_keypress(self):
        robot = Mock()
        poses = {key: [float(index)] * 6 for index, key in
                 enumerate(("waiting", "greeting", "card_view"))}
        with (
            patch("lockerbot_perception.track_card_v5.move_view") as move,
            patch("builtins.input") as input_prompt,
        ):
            restore_waiting_view(robot, poses)
        robot.require_path_start.assert_called_once_with(poses["waiting"])
        move.assert_not_called()
        input_prompt.assert_not_called()

    def test_returns_from_card_view_through_the_saved_greeting_pose(self):
        robot = Mock()
        poses = {key: [float(index)] * 6 for index, key in
                 enumerate(("waiting", "greeting", "card_view"))}
        robot.require_path_start.side_effect = [
            UnexpectedStartPose("waiting"), UnexpectedStartPose("greeting"), None,
        ]
        with patch("lockerbot_perception.track_card_v5.move_view") as move:
            restore_waiting_view(robot, poses)
        self.assertEqual(move.call_args_list, [
            call(robot, poses["card_view"], poses["greeting"]),
            call(robot, poses["greeting"], poses["waiting"]),
        ])

    def test_unsaved_start_goes_directly_to_waiting_without_reteaching(self):
        robot = Mock()
        robot.require_path_start.side_effect = UnexpectedStartPose("unknown")
        actual = [40., 0., 35., 3., 0., 10.]
        robot.tcp.return_value = (actual, 2)
        poses = {key: [float(index)] * 6 for index, key in
                 enumerate(("waiting", "greeting", "card_view"))}
        with (
            patch("lockerbot_perception.track_card_v5.move_view") as move,
            patch("builtins.input") as input_prompt,
        ):
            restore_waiting_view(robot, poses)
        move.assert_called_once_with(robot, actual, poses["waiting"])
        input_prompt.assert_not_called()

    def test_unsaved_start_does_not_continue_after_goal_check_fails(self):
        robot = Mock()
        robot.require_path_start.side_effect = UnexpectedStartPose("unknown")
        robot.tcp.return_value = ([40., 0., 35., 3., 0., 10.], 2)
        poses = {key: [float(index)] * 6 for index, key in
                 enumerate(("waiting", "greeting", "card_view"))}
        with patch("lockerbot_perception.track_card_v5.move_view", side_effect=PathRejected("목표 확인 실패")) as move:
            with self.assertRaisesRegex(PathRejected, "목표 확인 실패"):
                restore_waiting_view(robot, poses)
        move.assert_called_once()



    def test_approach_already_at_pre_grasp_moves_back_before_changing_angle(self):
        current = [60., 0., 0., 0., 0., 0.]
        plan = make_approach_plan(current, self.red)
        np.testing.assert_allclose(plan.pre_grasp[:3], [50., 0., 0.])
        np.testing.assert_allclose(plan.grasp[:3], [128., 0., 0.])

    def test_grasp_allows_joint_steps_over_twelve_within_joint_range(self):
        robot = HandoverRobot.__new__(HandoverRobot)
        start = [0.] * 6
        end = [15., 0., 0., 0., 0., 0.]
        robot.require_path_start = Mock(return_value=(start, 2))
        robot.request = Mock(side_effect=[
            Mock(pos=[0., 0., 0., 0., 30., 0.]),
            Mock(conv_posj=[0., 0., 0., 15.655, 30., 0.]),
        ])
        self.assertTrue(robot.check_segments(start, (end,), float("inf")))

        robot.request.side_effect = [Mock(pos=start), Mock(conv_posj=[0., 0., 151., 0., 0., 0.])]
        with self.assertRaisesRegex(PathRejected, "모델 범위 밖"):
            robot.check_segments(start, (end,), float("inf"))


    def test_grasp_uses_joint_approach_and_only_linear_insertion_and_retraction(self):
        robot = Mock()
        robot.check_segments.return_value = True
        current = [0.] * 6
        plan = make_approach_plan(current, self.red)
        with (
            patch("lockerbot_perception.track_card_v5.move_with_recovery") as line_move,
            patch("lockerbot_perception.track_card_v5.time.sleep"),
        ):
            execute_card_grasp(robot, current, plan)
        self.assertEqual(robot.move_camera_view.call_args_list, [
            call(current, plan.pre_grasp), call(plan.pre_grasp, current),
        ])
        self.assertEqual([entry.args[1] for entry in line_move.call_args_list],
                         [plan.grasp, plan.lift, plan.pre_grasp])
        self.assertTrue(all(entry.args[2] == 48. for entry in line_move.call_args_list))
        self.assertEqual(robot.mock_calls[-3:], [
            call.move_camera_view(plan.pre_grasp, current),
            call.require_path_start(current),
            call.gripper("o"),
        ])
        self.assertEqual(robot.gripper.call_args_list, [call("c"), call("o")])

    def test_gripper_remains_closed_if_return_does_not_complete(self):
        robot = Mock()
        robot.check_segments.return_value = True
        robot.move_camera_view.side_effect = [None, RuntimeError("복귀 실패")]
        current = [0.] * 6
        plan = make_approach_plan(current, self.red)
        with (
            patch("lockerbot_perception.track_card_v5.move_with_recovery"),
            patch("lockerbot_perception.track_card_v5.time.sleep"),
        ):
            with self.assertRaisesRegex(RuntimeError, "복귀 실패"):
                execute_card_grasp(robot, current, plan)
        robot.gripper.assert_called_once_with("c")

    def test_grasp_holds_open_when_final_line_is_near_wrist_singularity(self):
        robot = Mock()
        robot.check_segments.side_effect = PathRejected("손목 특이점")
        current = [0.] * 6
        plan = make_approach_plan(current, self.red)
        with patch("lockerbot_perception.track_card_v5.move_with_recovery") as line_move:
            with self.assertRaisesRegex(PathRejected, "손목 특이점"):
                execute_card_grasp(robot, current, plan)
        line_move.assert_not_called()
        robot.gripper.assert_not_called()
        robot.move_camera_view.assert_called_with(plan.pre_grasp, current)

    def test_wrist_guard_rejects_a_crossing_between_samples(self):
        robot = HandoverRobot.__new__(HandoverRobot)
        start = [0.] * 6
        robot.require_path_start = Mock(return_value=(start, 2))
        robot.request = Mock(side_effect=[
            Mock(pos=[0., 0., 0., 0., 10., 0.]),
            Mock(conv_posj=[0., 0., 0., 0., -10., 0.]),
        ])
        with self.assertRaisesRegex(PathRejected, "손목 특이점"):
            robot.check_segments(start, ([15., 0., 0., 0., 0., 0.],), float("inf"))


if __name__ == "__main__":
    unittest.main()
