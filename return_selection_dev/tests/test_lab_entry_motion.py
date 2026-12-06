"""Exercise lab motion decisions with no live ROS client."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry as lab


class LabEntryMotionTests(unittest.TestCase):
    def setUp(self):
        self.motion = object.__new__(lab.LabMotion)
        self.motion.teaching = {
            "tray_corner_a": {"tcp": [0., 0., 0.]},
            "tray_corner_b": {"tcp": [200., 300., 0.]},
            "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]},
        }
        self.motion.drawer = Mock()

    def test_empty_tray_still_skips_drawer_without_center_teaching(self):
        with patch.object(lab, "announce"):
            self.motion.store_items([], 2, -10., Mock())
        self.motion.drawer.assert_not_called()

    def test_more_items_than_drawer_slots_stop_before_drawer_opens(self):
        from lab_entry_vision import ItemDetection

        detected = [ItemDetection("car_key", (20. + 10 * index, 30., 10.), 20., 30.) for index in range(5)]
        with self.assertRaisesRegex(RuntimeError, "최대 4개"):
            self.motion.store_items(detected, 2, -10., Mock())
        self.motion.drawer.assert_not_called()

    def test_grasp_goes_deeper_than_the_seen_top_but_not_into_the_table(self):
        from lab_entry_vision import ItemDetection

        center_above = [10., 20., 150., 0., 180., 0.]
        self.motion.teaching.update({
            "drawer_center_above": {"tcp": center_above, "level": 2},
            "drawer_center_place": {"tcp": [10., 20., 90., 0., 180., 0.], "level": 2},
        })
        activity = Mock()
        self.motion.drawer, self.motion.taught = activity.drawer, activity.taught
        self.motion.joint, self.motion.line, self.motion.robot = activity.joint, activity.line, activity.robot
        self.motion.robot.tcp.return_value = (center_above, 0)

        def pick_z(top):
            activity.line.reset_mock()
            with patch.object(lab, "operator"), patch.object(lab.time, "sleep"):
                self.motion.store_items([ItemDetection("car_key", (20., 30., top), 23., 30.)], 2, -10., Mock())
            return activity.line.call_args_list[0].args[0][2]
        self.assertAlmostEqual(54. - 27. - 15., pick_z(54.))
        self.assertAlmostEqual(6., pick_z(30.))  # clearance limits the extra depth to 9 mm
        self.assertAlmostEqual(6., pick_z(24.))
        self.assertAlmostEqual(6., pick_z(10.))  # thin item: never below 6 mm above the table
        self.assertAlmostEqual(120. - 30. - 15., pick_z(120.))

    def test_several_items_go_to_separate_drawer_slots_before_it_closes(self):
        from lab_entry_vision import ItemDetection

        center_above = [10., 20., 150., 0., 180., 0.]
        center_place = [10., 20., 90., 0., 180., 0.]
        self.motion.teaching.update({
            "drawer_center_above": {"tcp": center_above, "level": 2},
            "drawer_center_place": {"tcp": center_place, "level": 2},
        })
        activity = Mock()
        self.motion.drawer, self.motion.taught = activity.drawer, activity.taught
        self.motion.joint, self.motion.line, self.motion.robot = activity.joint, activity.line, activity.robot
        self.motion.robot.tcp.return_value = (center_above, 0)
        detected = [ItemDetection("car_key", (20., 30., 10.), 20., 30.),
                    ItemDetection("lip_balm", (120., 130., 10.), 20., 30.)]
        with patch.object(lab, "operator"), patch.object(lab.time, "sleep"):
            self.motion.store_items(detected, 2, -10., activity.record)
        places = [c.args[0] for c in activity.line.mock_calls if c.kwargs.get("speed") == 25. and c.args[0][2] == 90.]
        self.assertEqual([[10., -15., 90., 0., 180., 0.], [10., 55., 90., 0., 180., 0.]], places)
        self.assertEqual([call.drawer(2, False), call.record("car_key", "BELONGING", "drawer:main:level:2"),
                          call.record("lip_balm", "BELONGING", "drawer:main:level:2")], activity.mock_calls[-3:])

    def test_upper_drawer_center_requires_a_vertical_path(self):
        from lab_entry_vision import ItemDetection

        self.motion.teaching.update({
            "drawer_center_above": {"tcp": [10., 20., 150., 0., 180., 0.], "level": 2},
            "drawer_center_place": {"tcp": [35., 20., 90., 0., 180., 0.], "level": 2},
        })
        with self.assertRaisesRegex(RuntimeError, "수직"):
            self.motion.store_items([ItemDetection("car_key", (20., 30., 10.), 20., 30.)], 2, -10., Mock())
        self.motion.drawer.assert_not_called()

    def test_nearly_maximum_width_stops_before_opening_drawer(self):
        from lab_entry_vision import ItemDetection

        with self.assertRaisesRegex(RuntimeError, "110 mm"):
            self.motion.store_items([ItemDetection("car_key", (20., 30., 10.), 100., 30.)],
                                    2, -10., Mock())
        self.motion.drawer.assert_not_called()

    def test_rotated_mask_projects_to_the_short_width_in_base(self):
        import math
        import cv2
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_entry_vision import LabVision

        camera = Rotation.from_euler("x", 155., degrees=True)
        origin = np.array([0., 0., 500.])
        center = np.array([30., -210., 20.])
        item = Rotation.from_euler("z", 30., degrees=True)
        dimensions = np.array([[-45., -11., 0.], [45., -11., 0.],
                               [45., 11., 0.], [-45., 11., 0.]])
        camera_points = camera.inv().apply(center + item.apply(dimensions) - origin)
        intr = SimpleNamespace(fx=650., fy=650., cx=424., cy=240.)
        pixels = camera_points[:, :2] / camera_points[:, 2, None] * 650 + [424., 240.]
        mask = np.zeros((480, 848), dtype=np.uint8)
        cv2.fillPoly(mask, [np.round(pixels).astype(np.int32)], 255)
        vision = object.__new__(LabVision)
        vision._tracker = SimpleNamespace(transform_points=lambda points, *_: camera.apply(points) + origin)
        width, axis, period = vision._mask_grasp(mask, intr, center, None, None)
        self.assertEqual(180., period)
        self.assertAlmostEqual(width, 22., delta=1.5)
        self.assertAlmostEqual(math.remainder(axis - 120., 180.), 0., delta=2.)

    def test_a_camera_view_of_a_rotated_earphone_case_gives_its_side_width_and_axis(self):
        import cv2
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_entry_vision import LabVision

        camera = Rotation.from_euler("x", 155., degrees=True)
        origin = np.array([0., 0., 500.])
        center = np.array([30., -210., 20.])
        outline = self.rounded_square(46., 35., center=(0., 0.))
        camera_points = camera.inv().apply(center + np.column_stack((outline, np.zeros(len(outline)))) - origin)
        intr = SimpleNamespace(fx=650., fy=650., cx=424., cy=240.)
        pixels = camera_points[:, :2] / camera_points[:, 2, None] * 650 + [424., 240.]
        mask = np.zeros((480, 848), dtype=np.uint8)
        cv2.fillPoly(mask, [np.round(pixels).astype(np.int32)], 255)
        vision = object.__new__(LabVision)
        vision._tracker = SimpleNamespace(transform_points=lambda points, *_: camera.apply(points) + origin)
        width, axis, period = vision._mask_grasp(mask, intr, center, None, None, "ear_phone_case")
        self.assertEqual(90., period)
        self.assertAlmostEqual(46., width, delta=3.)  # the side, not the ~65 mm diagonal
        self.assertAlmostEqual(0., math.remainder(axis - 35., 90.), delta=4.)

    def test_stable_grasp_accepts_opposite_axis_signs_and_rejects_quarter_turn(self):
        import math
        from lab_entry_vision import LabVision, LabVisionError

        width, axis, period = LabVision._stable_grasp([(22., 179.), (23., 1.), (22., 0.)])
        self.assertEqual(width, 23.)
        self.assertEqual(180., period)
        self.assertAlmostEqual(math.remainder(axis, 180.), 0.)
        with self.assertRaisesRegex(LabVisionError, "방향이 안정되지"):
            LabVision._stable_grasp([(22., 0.), (22., 90.)])

    # ---------------------------------------------------------------- rounded square (QCY earphone case)
    @staticmethod
    def rounded_square(side, degrees, radius=6., center=(0., 0.)):
        """Outline of a rounded square rotated by `degrees` (BASE mm), as float32 points like a footprint."""
        import cv2
        import numpy as np
        from scipy.spatial.transform import Rotation
        half = side / 2. - radius
        points = []
        for cx, cy, start in ((half, half, 0), (-half, half, 90), (-half, -half, 180), (half, -half, 270)):
            for angle in range(start, start + 91, 10):
                points.append((cx + radius * math.cos(math.radians(angle)), cy + radius * math.sin(math.radians(angle))))
        rotation = Rotation.from_euler("z", degrees, degrees=True).as_matrix()[:2, :2]
        return (np.array(points) @ rotation.T + center).astype(np.float32)

    def test_a_rounded_square_is_gripped_across_its_sides_not_its_diagonal(self):
        from lab_entry_vision import LabVision
        for degrees in (0., 20., 45., 70.):
            outline = self.rounded_square(46., degrees)
            width, axis, period = LabVision._grasp_from_footprint(outline, "ear_phone_case")
            self.assertEqual(90., period)
            self.assertAlmostEqual(46., width, delta=2.5, msg=f"{degrees} deg")  # the side, not the 65 mm diagonal
            self.assertAlmostEqual(0., math.remainder(axis - degrees, 90.), delta=3., msg=f"{degrees} deg")

    def test_the_old_behaviour_returned_the_diagonal_and_no_axis_for_a_square_item(self):
        import numpy as np
        import cv2
        outline = self.rounded_square(46., 45.)
        _, radius = cv2.minEnclosingCircle(outline)
        self.assertGreater(2. * radius, 60.)  # what was used as the grip width before: about the diagonal

    def test_a_square_like_outline_is_recognised_without_its_label_but_a_circle_is_not(self):
        import numpy as np
        from lab_entry_vision import LabVision
        self.assertEqual(90., LabVision._grasp_from_footprint(self.rounded_square(40., 10., radius=5.))[2])
        circle = np.array([(20. * math.cos(a / 18. * math.pi), 20. * math.sin(a / 18. * math.pi)) for a in range(36)], dtype=np.float32)
        width, axis, period = LabVision._grasp_from_footprint(circle, "candy_can")
        self.assertIsNone(axis)
        self.assertAlmostEqual(40., width, delta=1.5)

    def test_an_elongated_item_still_closes_across_its_short_side(self):
        import numpy as np
        from lab_entry_vision import LabVision
        box = np.array([[-45., -11.], [45., -11.], [45., 11.], [-45., 11.]], dtype=np.float32)
        width, axis, period = LabVision._grasp_from_footprint(box, "car_key")
        self.assertEqual(180., period)
        self.assertAlmostEqual(22., width, delta=1.)
        self.assertAlmostEqual(90., axis, delta=1.)

    def test_a_square_whose_fitted_rectangle_flips_by_a_quarter_turn_is_still_stable(self):
        from lab_entry_vision import LabVision
        width, axis, period = LabVision._stable_grasp([(46., 10., 90.), (46., 100., 90.), (47., 5., 90.), (46., 98., 90.)])
        self.assertEqual(90., period)
        self.assertAlmostEqual(0., math.remainder(axis - 10., 90.), delta=7.)
        import lab_entry_vision
        with self.assertRaisesRegex(lab_entry_vision.LabVisionError, "방향이 안정되지"):
            LabVision._stable_grasp([(46., 0., 90.), (46., 45., 90.)])  # a half-way spread is not stable

    def test_the_wrist_turns_to_the_nearest_pair_of_sides_for_a_square(self):
        taught = [0., 180., 0.]  # closing direction at BASE angle (0 - 180 turned): reference is the taught closing axis
        import lab_entry as lab_module
        reference = lab_module.item_grasp_angles(0., taught)
        for axis in (50., 100., 140.):
            square = lab_module.item_grasp_angles(axis, taught, 90.)
            long_item = lab_module.item_grasp_angles(axis, taught, 180.)
            turn_square = abs(math.remainder(square[0] - reference[0], 360.))
            self.assertLessEqual(turn_square, 45. + 1e-6, axis)  # never more than a diagonal's worth
            self.assertLessEqual(turn_square, abs(math.remainder(long_item[0] - reference[0], 360.)) + 1e-6)

    def test_one_item_uses_the_taught_center_and_closes_before_success(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_entry_vision import ItemDetection

        center_above = [10., 20., 150., 0., 180., 0.]
        center_place = [10., 20., 90., 0., 180., 0.]
        self.motion.teaching.update({
            "drawer_center_above": {"tcp": center_above, "level": 2},
            "drawer_center_place": {"tcp": center_place, "level": 2},
        })
        activity = Mock()
        self.motion.drawer = activity.drawer
        self.motion.taught = activity.taught
        self.motion.joint = activity.joint
        self.motion.line = activity.line
        self.motion.robot = activity.robot
        self.motion.robot.tcp.return_value = (center_above, 0)
        with patch.object(lab, "operator"), patch.object(lab.time, "sleep"):
            self.motion.store_items([ItemDetection("car_key", (20., 30., 10.), 23., 30.)], 2, -10., activity.record)
        self.assertIn(call.robot.gripper("450"), activity.mock_calls)  # 23 mm + 22 mm total margin
        pick = activity.line.call_args_list[0].args[0]
        orientation = Rotation.from_euler("ZYZ", pick[3:], degrees=True)
        np.testing.assert_allclose(orientation.apply([0., 0., 1.]), [0., 0., -1.], atol=1e-6)
        axis = orientation.apply([1., 0., 0.])
        self.assertAlmostEqual(abs(np.dot(axis, [np.sqrt(3.)/2., .5, 0.])), 1.)
        self.assertIn(call.taught("drawer_center_above"), activity.mock_calls)
        self.assertIn(call.line(center_place, speed=25.), activity.mock_calls)
        self.assertLess(activity.mock_calls.index(call.drawer(2, True)),
                        activity.mock_calls.index(call.line(center_place, speed=25.)))
        self.assertEqual([call.drawer(2, False), call.record("car_key", "BELONGING", "drawer:main:level:2")],
                         activity.mock_calls[-2:])

    def test_badge_is_released_over_fixed_top_and_retreats_vertically(self):
        overhead = [100., 200., 380., 0., 90., 0.]
        release = [100., 200., 330., 0., 90., 0.]
        self.motion.teaching.update({
            "card_drop_above": {"tcp": overhead},
            "card_drop_release": {"tcp": release},
        })
        lab.require_vertical_teaching(self.motion.teaching, lab.CARD_POINTS)
        activity = Mock()
        self.motion.taught = activity.taught
        self.motion.line = activity.line
        self.motion.robot = activity.robot
        self.motion.choose_card_route = Mock(return_value=(overhead, release, overhead))
        self.motion.joint_pose = activity.joint_pose
        activity.robot.check_segments.return_value = True
        plan = SimpleNamespace(pre_grasp=overhead, grasp=release, lift=overhead)
        tracker_module = SimpleNamespace(
            make_approach_plan=Mock(return_value=plan), GRIPPER_SETTLE_SECONDS=2., STRAIGHT_GRASP_SPEED_MM_S=48.,
            move_with_recovery=Mock())
        with (patch.dict(sys.modules, {"track_card_v5": tracker_module}),
              patch.object(lab, "operator"), patch.object(lab.time, "sleep")):
            self.motion.store_badge(activity.robot, overhead, object(), -10.)
        self.assertEqual([call.taught("card_drop_above"), call.line(release, speed=25.),
                          call.robot.gripper(str(lab.RG2_IDLE_OPENING)), call.line(overhead, speed=25.)],
                         activity.mock_calls[-4:])

    def _card_robot(self, targets, start=(-50.75, 5.41, 75.59, -2.23, 97.93, -48.84)):
        robot = Mock()
        robot.view_joints = {}
        robot.request.return_value = SimpleNamespace(pos=list(start))
        robot.tcp.return_value = ([0., 0., 0., 0., 0., 0.], 0)

        def target(pose, joints, solution):
            return list(targets["flipped" if abs(abs(pose[5]) - 180.) < 1. else "base"])
        robot.camera_target_joints.side_effect = target
        return robot

    def _plan(self):
        pose = [500., 0., 300., 0., 90., 0.]
        return SimpleNamespace(pre_grasp=pose, grasp=[*pose[:2], 280., *pose[3:]], lift=pose)

    def test_card_route_flips_fingers_when_the_default_wrist_turn_is_excessive(self):
        start = [-50.75, 5.41, 75.59, -2.23, 97.93, -48.84]
        robot = self._card_robot({"base": [*start[:5], start[5] + 168.], "flipped": [*start[:5], start[5] + 12.]})
        approach, _, _ = self.motion.choose_card_route(robot, None, self._plan(), -10.)
        self.assertAlmostEqual(abs(approach[5]), 180., delta=1.)

    def test_card_route_still_grasps_when_every_candidate_is_over_the_conservative_limits(self):
        start = [-50.75, 5.41, 75.59, -2.23, 97.93, -48.84]
        robot = self._card_robot({"base": [*start[:5], start[5] + 168.], "flipped": [*start[:5], start[5] - 150.]})
        approach, _, _ = self.motion.choose_card_route(robot, None, self._plan(), -10.)
        self.assertAlmostEqual(abs(approach[5]), 180., delta=1.)  # the smaller (150 deg) turn
        robot.view_movej.assert_not_called()

    def test_card_route_prefers_a_clear_path_over_a_smaller_turn_into_the_table(self):
        start = [-50.75, 5.41, 75.59, -2.23, 97.93, -48.84]
        low = [-50.75, 70., 120., -2.23, 20., -48.84]  # forearm and gripper fold down
        robot = self._card_robot({"base": low, "flipped": [*start[:5], start[5] + 100.]})
        approach, _, _ = self.motion.choose_card_route(robot, None, self._plan(), -10.)
        self.assertAlmostEqual(abs(approach[5]), 180., delta=1.)

    def test_card_route_proceeds_even_when_the_only_sweep_reaches_the_table(self):
        low = [-50.75, 70., 120., -2.23, 20., -48.84]
        robot = self._card_robot({"base": low, "flipped": low})
        self.motion.choose_card_route(robot, None, self._plan(), -10.)

    def test_card_route_can_use_a_lower_turn_ik_configuration_from_the_controller(self):
        import numpy as np
        start = [-50.75, 5.41, 75.59, -2.23, 97.93, -48.84]
        robot = self._card_robot({"base": [*start[:5], start[5] + 168.], "flipped": [*start[:5], start[5] + 168.]})
        better = [*start[:3], start[3] + 20., start[4], start[5] + 25.]
        robot.request.side_effect = lambda key, **kw: (
            SimpleNamespace(pos=start) if key == "joints"
            else SimpleNamespace(conv_posj=better) if key == "ik" and kw["sol_space"] == 2 else None)
        approach, _, _ = self.motion.choose_card_route(robot, None, self._plan(), -10.)
        np.testing.assert_allclose(next(iter(robot.view_joints.values())), better)

    def test_shifted_card_view_moves_camera_in_x_and_tilts_toward_vertical(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_model_layout import shifted_card_view

        calibration = np.array([[-1., 0, 0, 24.9], [0, -1., 0, 75.2], [0, 0, 1., 22.6], [0, 0, 0, 1.]])
        view = [583.66, -5.27, 364.74, 179.71, -148.62, -89.46]
        grip = [0., 0., 249.3, 0., 0., 0.]
        flange = [0.] * 6

        def camera(pose):
            rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True)
            return (np.asarray(pose[:3]) + rotation.apply(calibration[:3, 3] - [0., 0., 249.3]),
                    rotation.apply(calibration[:3, 2]))
        before, axis_before = camera(view)
        pose = shifted_card_view(view, grip, flange, calibration, dx_mm=60., tilt_deg=15.)
        after, axis_after = camera(pose)
        np.testing.assert_allclose(after - before, [60., 0., 0.], atol=1e-6)
        tilt = lambda axis: np.degrees(np.arccos(-axis[2]))
        self.assertAlmostEqual(tilt(axis_before) - tilt(axis_after), 15., delta=0.5)
        self.assertAlmostEqual(axis_before[1], axis_after[1], delta=0.05)

    def test_card_final_approach_uses_a_slow_joint_move_not_movel(self):
        import numpy as np
        start = [2.3, -5.7, 112.1, -72., 7.5, 70.9]
        goal = [2.0, -3.0, 108.0, -70., 5.0, 68.0]
        robot = Mock()
        robot.request.return_value = SimpleNamespace(pos=start)
        robot.tcp.return_value = ([0.] * 6, 0)
        robot.camera_target_joints.return_value = np.asarray(goal)
        arrival = Mock()
        with patch.dict(sys.modules, {"track_card_v4": SimpleNamespace(verify_move_arrival=arrival)}):
            self.motion.joint_pose(robot, [660., -10., 309., 174., -108., 176.], "test")
        move = [c for c in robot.request.mock_calls if c.args and c.args[0] == "view_movej"][0]
        self.assertEqual(goal, move.kwargs["pos"])
        self.assertLessEqual(move.kwargs["vel"], lab.CARD_FINAL_JOINT_SPEED_DEG_S)
        robot.move.assert_not_called()
        arrival.assert_called_once()

    def test_card_reach_moves_only_the_grasp_and_lift_deeper_along_the_tool_axis(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        overhead = [100., 200., 380., 0., 90., 0.]
        release = [100., 200., 330., 0., 90., 0.]
        self.motion.teaching.update({"card_drop_above": {"tcp": overhead}, "card_drop_release": {"tcp": release}})
        approach = [500., 0., 300., 0., 90., 0.]
        grasp = [560., 0., 300., 0., 90., 0.]
        retreat = [520., 0., 300., 0., 90., 0.]
        activity = Mock()
        self.motion.taught, self.motion.line, self.motion.robot = activity.taught, activity.line, activity.robot
        self.motion.choose_card_route = Mock(return_value=(approach, grasp, retreat))
        self.motion.enter_card = activity.enter_card
        activity.robot.check_segments.return_value = True
        self.motion.card_reach_mm = 25.
        tracker_module = SimpleNamespace(make_approach_plan=Mock(return_value=object()), GRIPPER_SETTLE_SECONDS=2.)
        with (patch.dict(sys.modules, {"track_card_v5": tracker_module}), patch.object(lab.time, "sleep")):
            self.motion.store_badge(activity.robot, approach, object(), -10.)
        _, (_, got_approach, got_grasp, got_retreat, _), _ = next(
            c for c in activity.mock_calls if c[0] == "enter_card")
        axis = Rotation.from_euler("ZYZ", [0., 90., 0.], degrees=True).apply([0., 0., 1.])
        self.assertEqual(approach, got_approach)
        np.testing.assert_allclose(got_grasp[:3], np.add(grasp[:3], 25. * axis))
        np.testing.assert_allclose(got_retreat[:3], np.add(retreat[:3], 25. * axis))

    def test_card_pull_lifts_both_retreat_and_approach_higher_for_checkout(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        approach = [500., 0., 240., 0., 180., 0.]
        grasp = [500., 0., 172., 0., 180., 0.]
        retreat = [500., 0., 212., 0., 180., 0.]
        activity = Mock()
        self.motion.robot = activity.robot
        self.motion.choose_card_route = Mock(return_value=(approach, grasp, retreat))
        self.motion.enter_card = activity.enter_card
        activity.robot.check_segments.return_value = True
        self.motion.card_reach_mm = 25.
        tracker_module = SimpleNamespace(make_approach_plan=Mock(return_value=object()), GRIPPER_SETTLE_SECONDS=2.)
        with patch.dict(sys.modules, {"track_card_v5": tracker_module}):
            self.motion.grab_card(activity.robot, approach, object(), lift_mm=lab.CARD_PULL_MM)
        _, (_, got_approach, got_grasp, got_retreat, _), _ = next(
            c for c in activity.mock_calls if c[0] == "enter_card")
        axis = Rotation.from_euler("ZYZ", grasp[3:], degrees=True).apply([0., 0., 1.])  # [0, 0, -1]
        np.testing.assert_allclose(got_approach[:3], np.subtract(approach[:3], lab.CARD_PULL_CLEAR_EXTRA_MM * axis))
        np.testing.assert_allclose(got_grasp[:3], np.add(grasp[:3], 25. * axis))
        np.testing.assert_allclose(got_retreat[:3], np.subtract(got_grasp[:3], lab.CARD_PULL_MM * axis))

    def test_movel_entry_uses_variable_velocity_singularity_mode_and_restores_avoidance(self):
        modes = []
        self.motion.card_entry = "movel"
        self.motion.set_singularity_mode = modes.append
        self.motion.robot = Mock()
        tracker_module = SimpleNamespace(STRAIGHT_GRASP_SPEED_MM_S=48., move_with_recovery=Mock())
        with patch.dict(sys.modules, {"track_card_v5": tracker_module}), patch.object(lab.time, "sleep"):
            self.motion.enter_card(Mock(), [0.] * 6, [1.] * 6, [2.] * 6, 2.)
        self.assertEqual([2, 0], modes)
        self.assertEqual(3, tracker_module.move_with_recovery.call_count)

    def test_arm_clearance_model_matches_the_taught_drawer_grip(self):
        import numpy as np
        from lab_arm_clearance import arm_points

        np.testing.assert_allclose(arm_points([-66.93, 21.68, 86.09, -23.93, 83.45, 26.2])["tcp"],
                                   [43.0, -461.7, 69.9], atol=1.0)
        np.testing.assert_allclose(arm_points([-50.75, 5.41, 75.59, -2.23, 97.93, -48.84])["flange"],
                                   [257.1, -312.2, 480.3], atol=1.0)

    def test_model_scan_preserves_entire_card_orientation_and_centers_camera(self):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from lab_model_layout import TABLE_CENTER, camera_centered_pose

        calibration = np.eye(4)
        calibration[:3, 3] = [24., 75., 22.]
        card_view = [580., 0., 360., 179., -148., -89.]
        tcp = camera_centered_pose(TABLE_CENTER, card_view, [0., 0., 249., 0., 0., 0.],
                                   [0.] * 6, calibration, 420.)
        self.assertEqual(card_view[3:], tcp[3:])
        orientation = Rotation.from_euler("ZYZ", tcp[3:], degrees=True)
        image_center = tcp[:3] + orientation.apply([24., 75., 22. - 249. + 420.])
        np.testing.assert_allclose(image_center, TABLE_CENTER, atol=1e-9)

    def test_cabinet_targets_follow_the_taught_handle_displacement(self):
        from lab_model_layout import REFERENCE_UPPER_GRIP, cabinet_positions

        reference = cabinet_positions(REFERENCE_UPPER_GRIP)
        displaced = cabinet_positions([x + delta for x, delta in zip(REFERENCE_UPPER_GRIP, (5., -10., 20.))])
        for name in (*lab.CARD_POINTS, *lab.DRAWER_POINTS):
            for original, shifted, delta in zip(reference[name]["tcp"], displaced[name]["tcp"], (5., -10., 20.)):
                self.assertAlmostEqual(shifted - original, delta)
        self.assertEqual(reference["tray_corner_a"], displaced["tray_corner_a"])
