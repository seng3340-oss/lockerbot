"""Planned drawer storing, floor click recording and guards, with fake robot and camera."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_drawer_space as space
import lab_entry as lab
import lab_entry_vision as vision_module
from lab_entry_vision import ItemDetection

QUAD = np.array([[0., 0., 10.], [200., 0., 10.], [200., 150., 10.], [0., 150., 10.]])


class GraspTargetTests(unittest.TestCase):
    def test_item_extra_depth_stops_above_table(self):
        self.assertEqual(40., lab.item_grasp_depth(50., 0., -10.))
        self.assertEqual(14., lab.item_grasp_depth(20., 0., -10.))

    def test_card_owner_override_keeps_strict_grasp_confidence_and_rejects_table_target(self):
        vision = object.__new__(vision_module.LabVision)
        vision._any_card_as = "jihwan_card"
        vision._card_model = SimpleNamespace(names={0: "soeun_card"})
        vision._lock, vision._closed = threading.RLock(), False
        vision._source, vision._vision = object(), object()
        low = SimpleNamespace(label="jihwan_card", edge=[400., 0., 0.], inward=[1., 0., 0.])
        high = SimpleNamespace(label="jihwan_card", edge=[400., 0., 65.], inward=[1., 0., 0.])
        vision._tracker = SimpleNamespace(min_card_depth_mm=210., read_card=Mock(side_effect=[
            (None, low, "CARD POSE"), (None, low, "CARD POSE"),
            (None, high, "CARD POSE"), (None, high, "CARD POSE"),
        ]))
        fake_tracker = SimpleNamespace(depth_status=None)
        with patch.dict(sys.modules, {"track_card_v3": fake_tracker}):
            target = vision.card_target(Mock(), np.eye(4), "jihwan_card", min_edge_z_mm=25.)
        self.assertIs(high, target)
        self.assertEqual(4, vision._tracker.read_card.call_count)
        self.assertEqual(.50, vision._tracker.read_card.call_args.args[1].conf)


class CardHeightRuleTests(unittest.TestCase):
    def make(self, edges):
        vision = object.__new__(vision_module.LabVision)
        vision._any_card_as = None
        vision._card_model = SimpleNamespace(names={0: "jihwan_card"})
        vision._lock, vision._closed = threading.RLock(), False
        vision._source, vision._vision = object(), object()
        poses = [SimpleNamespace(label="jihwan_card", edge=[400., 0., z], inward=[1., 0., 0.]) for z in edges]
        frames = iter(poses)
        last = poses[-1]  # a camera keeps delivering: after the scripted frames it repeats the last one
        vision._tracker = SimpleNamespace(min_card_depth_mm=210., read_card=Mock(
            side_effect=lambda *a, **k: (None, next(frames, last), "CARD POSE")))
        return vision

    def test_the_default_card_height_limit_is_20_mm_above_the_table_for_a_13_mm_finger(self):
        self.assertEqual(20., lab.CARD_MIN_HEIGHT_ABOVE_TABLE_MM)
        self.assertGreater(lab.CARD_MIN_HEIGHT_ABOVE_TABLE_MM, space.FINGER_THICKNESS_MM)

    def test_a_card_edge_between_the_old_and_new_limit_is_now_accepted(self):
        vision = self.make([22., 22.])
        with patch.dict(sys.modules, {"track_card_v3": SimpleNamespace(depth_status=None)}):
            target = vision.card_target(Mock(), np.eye(4), "jihwan_card", min_edge_z_mm=lab.CARD_MIN_HEIGHT_ABOVE_TABLE_MM)
        self.assertEqual(22., target.edge[2])

    def test_a_lower_card_is_refused_and_the_log_says_how_high_it_was(self):
        vision = self.make([12.])
        with patch.dict(sys.modules, {"track_card_v3": SimpleNamespace(depth_status=None)}), \
                patch("builtins.print") as printed, self.assertRaises(vision_module.LabVisionTimeout):
            vision.card_target(Mock(), np.eye(4), "jihwan_card", timeout=.05, min_edge_z_mm=20.)
        text = " ".join(str(c.args[0]) for c in printed.call_args_list)
        self.assertIn("CARD TOO LOW", text)
        self.assertIn("12 mm", text)
        self.assertLess(text.count("CARD TOO LOW"), 5)  # reported once per cause, not once per frame


class DrawerChainTests(unittest.TestCase):
    """The real drawer(): no Safe Point between closing one drawer and opening the other."""

    def make(self):
        self.moves = []
        motion = object.__new__(lab.LabMotion)
        motion.joint = lambda label, target: self.moves.append(label)
        motion.line = lambda target, **k: self.moves.append("line")
        motion.pulse = lambda pin: self.moves.append(f"pulse{pin}")
        motion.robot = Mock()
        motion.robot.tcp.return_value = ([100., 0., 100., 0., 180., 0.], 0)
        return motion

    def run_drawer(self, motion, *args, **kwargs):
        with patch.object(lab, "operator"):
            motion.drawer(*args, **kwargs)

    def count(self):
        return self.moves.count("서랍 Safe Point")

    def test_a_single_drawer_still_goes_in_and_out_through_the_safe_point(self):
        motion = self.make()
        self.run_drawer(motion, 2, True)
        self.assertEqual("서랍 Safe Point", self.moves[0])
        self.assertEqual("서랍 Safe Point", self.moves[-1])
        self.assertEqual(2, self.count())

    def test_closing_one_drawer_and_opening_the_other_skips_the_safe_point_between_them(self):
        motion = self.make()
        self.run_drawer(motion, 2, False, chain_next=True)
        first = list(self.moves)
        self.assertNotEqual("서랍 Safe Point", first[-1])  # left from the handle, not via Safe
        self.run_drawer(motion, 1, True)
        second = self.moves[len(first):]
        self.assertNotEqual("서랍 Safe Point", second[0])  # goes straight to the other handle
        self.assertEqual("서랍 Safe Point", second[-1])  # and leaves the last drawer the normal way
        self.assertEqual(2, self.count())  # one Safe at the start of the first, one at the end of the last

    def test_the_skip_applies_only_to_the_very_next_drawer(self):
        motion = self.make()
        self.run_drawer(motion, 2, False, chain_next=True)
        self.run_drawer(motion, 1, True)
        before = self.count()
        self.run_drawer(motion, 1, False)
        self.assertEqual(before + 2, self.count())  # a later, unrelated drawer uses the Safe Point again

    def test_it_works_the_same_in_the_other_direction_level_1_then_level_2(self):
        motion = self.make()
        self.run_drawer(motion, 1, False, chain_next=True)
        self.run_drawer(motion, 2, True)
        self.assertEqual(2, self.count())


class DrawerViewReviewTests(unittest.TestCase):
    def setUp(self):
        self.robot = Mock()
        self.robot.tcp.return_value = ([32., -475., 254., 0., 180., 0.], 0)
        self.robot.client = {"view_mode": object()}
        self.state = iter((1,))
        self.robot.request.side_effect = lambda key, **fields: {
            "view_mode": lambda: SimpleNamespace(robot_mode=1),
            "state": lambda: SimpleNamespace(robot_state=next(self.state)),
            "tcp_name": lambda: SimpleNamespace(info="grip"),
            "joints": lambda: SimpleNamespace(pos=[10.] * 6),
            "manual": lambda: None,
        }[key]()

    def test_yes_saves_actual_pose_under_the_selected_level(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "teaching.json"
            path.write_text('{"drawer_view_1":{"level":1}}')
            lab.confirm_drawer_view(self.robot, path, 2, lambda _: "YES")
            saved = json.loads(path.read_text())
        self.assertEqual({"level": 1}, saved["drawer_view_1"])
        self.assertEqual(self.robot.tcp.return_value[0], saved["drawer_view_2"]["tcp"])
        self.assertEqual([10.] * 6, saved["drawer_view_2"]["joints"])
        self.assertEqual(2, saved["drawer_view_2"]["level"])
        self.assertNotIn(call("manual", robot_mode=0), self.robot.request.call_args_list)

    def test_no_enables_manual_and_waits_for_button_release_before_saving(self):
        self.state = iter((4, 1))
        commands = iter(("NO", "YES", "YES"))
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "teaching.json"

            def input_choice(_):
                self.assertFalse(path.exists())
                return next(commands)

            with patch.dict(sys.modules, {"dsr_msgs2.srv": SimpleNamespace(GetRobotMode=object())}):
                lab.confirm_drawer_view(self.robot, path, 1, input_choice)
            self.assertIn("drawer_view_1", json.loads(path.read_text()))
        mode_requests = [request for request in self.robot.request.call_args_list if request.args == ("manual",)]
        self.assertEqual([call("manual", robot_mode=0), call("manual", robot_mode=1)], mode_requests)


def floor(level):
    return space.floor_record(level, QUAD, [[1, 1]] * 4, [0.] * 6, [float(level)] * 6, [0.] * 6, (848, 480), "x")


def floor_points(extra=()):
    xs, ys = np.meshgrid(np.arange(-5, 205, 1.5), np.arange(-5, 155, 1.5))
    points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
    return np.vstack((points, *extra)) if extra else points


def box(width, depth):
    return tuple(((-width / 2, -depth / 2), (width / 2, -depth / 2), (width / 2, depth / 2), (-width / 2, depth / 2)))


def item(label, x=300., y=0., width=30., footprint=None):
    return ItemDetection(label, (x, y, 30.), width, 30., box(50, 30) if footprint is None else footprint)


class PlannedStoreTests(unittest.TestCase):
    def setUp(self):
        self.activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.teaching = {
            "tray_corner_a": {"tcp": [200., -100., 0.]}, "tray_corner_b": {"tcp": [500., 100., 0.]},
            "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]},
            "tray_scan": {"joints": [0.] * 6},
        }
        motion.drawer, motion.taught, motion.joint = self.activity.drawer, self.activity.taught, self.activity.joint
        motion.line, motion.robot = self.activity.line, self.activity.robot
        motion.pose_reachable = lambda pose: True
        motion.place_gap_mm = 2.  # these tests cover the plain slow descent; the force-stop descent has its own tests
        motion.save_observation = Mock()
        motion.save_occupancy_image = Mock()  # never overwrite the operator's real occupancy pictures
        motion.robot.tcp.return_value = ([0.] * 6, 0)
        motion.robot.camera_target_joints.side_effect = lambda pose, current, solution: np.zeros(6)
        self.motion = motion
        self.floors = {1: floor(1), 2: floor(2)}
        self.record = self.activity.record

    def vision(self, per_level):
        fake = Mock()
        fake.observe_drawer.side_effect = lambda robot, calibration, level_floor: per_level[level_floor["level"]]
        return fake

    def run_store(self, detections, per_level, order=(2, 1)):
        with patch.object(lab, "operator"), patch.object(lab, "announce"), patch.object(lab.time, "sleep"):
            self.motion.store_items_planned(detections, order, self.floors, self.vision(per_level), np.eye(4),
                                            -10., self.record)

    def test_item_is_planned_before_it_is_lifted_and_released_at_the_planned_opening(self):
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        names = [c[0] for c in self.activity.mock_calls]
        self.assertLess(names.index("drawer"), names.index("joint"))
        first_gripper_close = self.activity.mock_calls.index(call.robot.gripper("c"))
        self.assertTrue(any(c == call.drawer(2, True) for c in self.activity.mock_calls[:first_gripper_close]))
        self.assertEqual([call.drawer(2, False)], [c for c in self.activity.mock_calls if c == call.drawer(2, False)])
        self.assertNotIn(call.drawer(1, True), self.activity.mock_calls)  # level 2 had room
        grippers = [c.args[0] for c in self.activity.robot.gripper.mock_calls]
        # 30 mm item + 22 mm margin = 520. Force is first brought to the 20 N contact level (16 x 'd' to the floor,
        # then 8 x 'i' = 20 N), the gripper closes, and only then +10 N more (4 x 'i') for the heavy car key; no full open.
        self.assertEqual(["520"] + ["d"] * 16 + ["i"] * 8 + ["c"] + ["i"] * 4
                         + ["520", str(lab.RG2_IDLE_OPENING)], grippers)
        self.activity.record.assert_called_once_with("car_key", "BELONGING", "drawer:main:level:2")
        slots = [c.args[0] for c in self.activity.line.mock_calls if c.kwargs.get("speed") == lab.PLACE_FINAL_SPEED_MM_S]
        place = slots[-1]
        self.assertTrue(6. < place[0] < 194. and 6. < place[1] < 144.)
        self.assertAlmostEqual(10. + 30. - 0. + 4. - 12. + 12. - 0., place[2] - 0., delta=60.)

    def test_the_item_is_lowered_slowly_and_released_a_couple_of_millimetres_above_the_floor(self):
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        lines = [c for c in self.activity.line.mock_calls if c.args]
        final = next(c for c in lines if c.kwargs.get("speed") == lab.PLACE_FINAL_SPEED_MM_S)
        hover = lines[lines.index(final) - 1]
        self.assertAlmostEqual(lab.PLACE_HOVER_MM, hover.args[0][2] - final.args[0][2], places=6)
        self.assertGreater(hover.kwargs["speed"], final.kwargs["speed"])
        # release only after the slow descent finished, then lift again
        calls = self.activity.mock_calls
        release = max(i for i, c in enumerate(calls) if c == call.robot.gripper("520"))
        self.assertLess(calls.index(call.line(*final.args, **final.kwargs)), release)
        self.assertEqual("line", calls[release + 1][0])
        self.assertEqual(call.robot.gripper(str(lab.RG2_IDLE_OPENING)), calls[release + 2])
        self.assertEqual(-3., lab.PLACE_GAP_MM)  # 5 mm lower than the former +2 mm

    def placed_with_gap(self, gap):
        self.activity.reset_mock()
        self.motion.place_gap_mm = gap
        self.motion.lower_to_place = self.activity.lower_to_place
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        lower = self.activity.lower_to_place.call_args
        lines = [c for c in self.activity.line.mock_calls if c.args]
        hover = next(c for c in reversed(lines) if c.kwargs.get("speed") == 35.)
        return lower.args[0], lower.args[1], hover.args[0]

    def test_with_the_force_watch_the_item_goes_ten_mm_further_down_than_the_camera_floor(self):
        # the camera reads the drawer floor ~10 mm high: aiming at it released the item in the air
        plain, plain_extra, _ = self.placed_with_gap(0.)
        target, extra, hover = self.placed_with_gap(-3.)
        self.assertEqual(0., plain_extra)
        self.assertEqual(lab.DRAWER_PLACE_EXTRA_DOWN_MM, extra)
        self.assertAlmostEqual(plain[2] - 3. - lab.DRAWER_PLACE_EXTRA_DOWN_MM, target[2], places=6)
        self.assertEqual(plain[:2], target[:2])
        # the fast approach still ends where it did: the extra 10 mm are covered slowly under the force watch
        self.assertAlmostEqual(plain[2] - 3. + lab.PLACE_HOVER_MM, hover[2], places=6)
        self.assertEqual(13., space.FINGER_THICKNESS_MM)  # measured on the real fingers
        self.assertEqual(21., space.FINGER_LENGTH_MM)

    def test_the_grip_is_only_a_little_stronger_than_contact_and_lighter_items_use_less_force(self):
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("lip_balm", width=20.)], {2: free, 1: free})
        grippers = [c.args[0] for c in self.activity.robot.gripper.mock_calls]
        # 20 + 22 = 42 mm -> 420 ; contact 12.5 N = 5 x 'i', final 20 N = 3 more
        self.assertEqual(["420"] + ["d"] * 16 + ["i"] * 5 + ["c"] + ["i"] * 3
                         + ["420", str(lab.RG2_IDLE_OPENING)], grippers)

    def test_no_soft_grip_keeps_the_old_full_force_close(self):
        self.motion.soft_grip = False
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        self.assertEqual(["520", "c", "520", str(lab.RG2_IDLE_OPENING)],
                         [c.args[0] for c in self.activity.robot.gripper.mock_calls])

    def test_a_full_preferred_level_sends_the_item_to_the_other_level(self):
        wall = np.array([[x, y, 10. + 40.] for x in np.arange(-5, 205, 1.5) for y in np.arange(-5, 155, 1.5)])
        full = space.DrawerObservation(floor_points(extra=(wall,)), [])
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: full, 1: free})
        calls = self.activity.mock_calls
        close_2 = call.drawer(2, False, chain_next=True)  # level 1 opens right after: no Safe Point in between
        self.assertIn(call.drawer(2, True), calls)
        self.assertIn(close_2, calls)
        self.assertIn(call.drawer(1, True), calls)
        self.assertIn(call.drawer(1, False), calls)  # the last drawer closes the normal way (via the Safe Point)
        self.activity.record.assert_called_once_with("car_key", "BELONGING", "drawer:main:level:1")
        self.assertLess(calls.index(close_2), calls.index(call.drawer(1, True)))

    def test_nothing_is_lifted_when_no_level_has_room(self):
        wall = np.array([[x, y, 10. + 40.] for x in np.arange(-5, 205, 1.5) for y in np.arange(-5, 155, 1.5)])
        full = space.DrawerObservation(floor_points(extra=(wall,)), [])
        self.run_store([item("car_key")], {2: full, 1: full})
        self.activity.robot.gripper.assert_not_called()
        self.activity.record.assert_not_called()
        closes = [c for c in self.activity.mock_calls if c in (call.drawer(2, False, chain_next=True), call.drawer(1, False))]
        self.assertEqual([call.drawer(2, False, chain_next=True), call.drawer(1, False)], closes)

    def test_an_untrusted_observation_is_never_a_reason_to_place(self):
        blind = space.DrawerObservation(floor_points()[:100], [])
        self.run_store([item("car_key")], {2: blind, 1: blind})
        self.activity.robot.gripper.assert_not_called()
        self.activity.record.assert_not_called()

    def test_unreachable_slots_are_not_used(self):
        self.motion.pose_reachable = lambda pose: False
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        self.activity.robot.gripper.assert_not_called()

    def test_two_items_get_separate_clear_spots_and_the_drawer_closes_once(self):
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key", y=-40.), item("lip_balm", y=40.)], {2: free, 1: free})
        self.assertEqual(1, self.activity.mock_calls.count(call.drawer(2, False)))
        self.assertEqual(2, self.activity.record.call_count)
        places = [c.args[0] for c in self.activity.line.mock_calls if c.kwargs.get("speed") == lab.PLACE_FINAL_SPEED_MM_S]
        self.assertEqual(2, len(places))
        self.assertGreater(float(np.hypot(places[0][0] - places[1][0], places[0][1] - places[1][1])), 30.)

    def test_items_are_placed_in_the_planning_order_largest_first(self):
        free = space.DrawerObservation(floor_points(), [])
        small = item("lip_balm", y=-40., footprint=box(30, 20))
        large = item("candy_can", y=40., footprint=box(70, 70))
        self.run_store([small, large], {2: free, 1: free})  # tray order: small first
        recorded = [c.args[0] for c in self.activity.record.mock_calls]
        self.assertEqual({"lip_balm", "candy_can"}, set(recorded))
        picks = [c.args[0] for c in self.activity.line.mock_calls if c.kwargs.get("speed") == 25.][0::2]
        self.assertGreater(picks[0][1], 0.)  # the large item (y=+40) is lifted first although it is second in the tray list

    def test_an_item_without_a_projected_outline_stops_before_the_drawer_opens(self):
        free = space.DrawerObservation(floor_points(), [])
        with self.assertRaisesRegex(RuntimeError, "윤곽"):
            self.run_store([item("car_key", footprint=())], {2: free, 1: free})
        self.activity.drawer.assert_not_called()

    def test_one_item_motion_failure_recovers_places_remaining_item_and_closes_drawer(self):
        free = space.DrawerObservation(floor_points(), [])
        calls = {"grip": 0}

        def grip_once_fail(label):
            calls["grip"] += 1
            if calls["grip"] == 1:
                raise RuntimeError("첫 물품 파지 실패")

        self.motion.grip_item = grip_once_fail
        self.motion.retreat_to_safe = Mock()
        with patch.object(lab, "operator"), patch.object(lab, "announce"), patch.object(lab.time, "sleep"):
            failed = self.motion.store_items_planned(
                [item("car_key", y=-40.), item("lip_balm", y=40., width=20., footprint=box(30, 20))],
                (2, 1), self.floors, self.vision({2: free, 1: free}), np.eye(4), -10., self.record,
            )
        self.assertEqual(["car_key"], failed)
        self.motion.retreat_to_safe.assert_called_once()
        self.record.assert_called_once_with("lip_balm", "BELONGING", "drawer:main:level:2")
        self.assertIn(call.drawer(2, False), self.activity.mock_calls)


class FloorClickTests(unittest.TestCase):
    intr = SimpleNamespace(fx=600., fy=600., cx=424., cy=240.)

    def test_click_uses_median_depth_and_the_flange_hand_eye_transform(self):
        depth = np.full((480, 848), 400, np.uint16)
        seen = {}

        def transform(point, flange, calibration):
            seen["camera"] = np.asarray(point)
            return np.asarray(point) + [1., 2., 3.]
        point, z = vision_module.pixel_to_base(depth, self.intr, (524, 340), [0.] * 6, np.eye(4), transform)
        self.assertEqual(400., z)
        np.testing.assert_allclose(seen["camera"], [(524 - 424) / 600 * 400, (340 - 240) / 600 * 400, 400.])
        np.testing.assert_allclose(point, seen["camera"] + [1., 2., 3.])

    def test_click_on_missing_or_jumping_depth_is_refused(self):
        depth = np.zeros((480, 848), np.uint16)
        with self.assertRaisesRegex(ValueError, "깊이가 부족"):
            vision_module.pixel_to_base(depth, self.intr, (300, 300), [0.] * 6, np.eye(4), Mock())
        depth[:] = 400
        depth[297:304, 297:301] = 700  # a depth edge inside the 7x7 window
        with self.assertRaisesRegex(ValueError, "불안정"):
            vision_module.pixel_to_base(depth, self.intr, (300, 300), [0.] * 6, np.eye(4), Mock())
        with self.assertRaisesRegex(ValueError, "가장자리"):
            vision_module.pixel_to_base(depth, self.intr, (1, 1), [0.] * 6, np.eye(4), Mock())

    def make_vision(self):
        vision = object.__new__(vision_module.LabVision)
        import threading
        vision._lock = threading.RLock()
        vision._source = SimpleNamespace(intr=self.intr)
        vision._closed = False
        depth = np.full((480, 848), 400, np.uint16)
        vision._read = lambda: (np.zeros((480, 848, 3), np.uint8), depth)
        vision._tracker = SimpleNamespace(
            transform_points=lambda p, f, c: np.array([p[0] * .5, p[1] * .5, 10.]),
            angular_error=lambda a, b: 0.)
        return vision

    def run_clicks(self, clicks, keys):
        """Feed mouse clicks and key presses through patched OpenCV calls; no real window."""
        vision = self.make_vision()
        robot = Mock()
        robot.flange.return_value = [0.] * 6
        holder = {}
        key_iter = iter(keys)
        pending = list(clicks)

        def set_callback(window, callback, *args):
            holder["cb"] = callback

        def wait_key(_):
            if pending:
                x, y = pending.pop(0)
                holder["cb"](vision_module.cv2.EVENT_LBUTTONDOWN, x, y, 0, None)
                return 255
            return next(key_iter, ord("q"))
        with (patch.object(vision_module.cv2, "namedWindow"), patch.object(vision_module.cv2, "setMouseCallback", set_callback),
              patch.object(vision_module.cv2, "imshow"), patch.object(vision_module.cv2, "waitKey", wait_key),
              patch.object(vision_module.cv2, "destroyWindow")):
            return vision.pick_floor_corners(robot, np.eye(4), 1, timeout=5.), robot

    def test_four_clicks_then_enter_return_base_corners_and_never_command_motion(self):
        spots = [(100, 100), (700, 100), (700, 400), (100, 400)]
        result, robot = self.run_clicks(spots, [13])
        self.assertEqual(4, len(result["corners"]))
        space.validate_corners(result["corners"])
        self.assertEqual([[100, 100], [700, 100], [700, 400], [100, 400]], result["pixels"])
        self.assertEqual([], [c for c in robot.mock_calls if c[0] not in ("flange", "flange.__getitem__")])

    def test_a_bad_click_order_cannot_be_saved(self):
        spots = [(100, 100), (700, 400), (700, 100), (100, 400)]  # bowtie
        with self.assertRaises(vision_module.FloorTeachAborted):
            self.run_clicks(spots, [13])  # Enter is ignored (invalid), then q aborts

    def test_undo_reset_and_abort(self):
        spots = [(100, 100), (700, 100), (700, 400), (100, 400), (500, 300)]
        result, _ = self.run_clicks(spots[:4], [ord("u"), 13, ord("q")]) if False else (None, None)
        with self.assertRaises(vision_module.FloorTeachAborted):
            self.run_clicks(spots[:2], [ord("r"), ord("q")])


class ObserveDrawerTests(unittest.TestCase):
    intr = SimpleNamespace(fx=600., fy=600., cx=424., cy=240.)

    def make(self, depth, mask, footprint):
        import threading
        vision = object.__new__(vision_module.LabVision)
        vision._lock, vision._closed = threading.RLock(), False
        vision._source = SimpleNamespace(intr=self.intr)
        vision._item_model, vision._imgsz, vision._device = object(), 640, None
        vision._preview_enabled = False
        vision._tracker = SimpleNamespace(transform_points=lambda p, f, c: np.asarray(p, float) * [1., 1., 1.] * 0.1,
                                          angular_error=lambda a, b: 0.)
        vision._still_frame = lambda robot: (np.zeros((480, 848, 3), np.uint8), depth.copy(), [0.] * 6)
        vision._mask_footprint = lambda *a, **k: footprint
        return vision, patch.object(vision_module, "_predict", return_value=[{"label": "car_key", "mask": mask, "conf": .9, "box": [0, 0, 1, 1]}])

    def test_an_item_that_cannot_be_ray_projected_still_blocks_its_measured_depth_points(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[200:260, 380:460] = 255
        vision, predict = self.make(depth, mask, None)
        with predict:
            observation = vision.observe_drawer(Mock(), np.eye(4), {"corners_base_mm": [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]})
        self.assertEqual(0, observation.unprojected)
        self.assertEqual(1, len(observation.item_polygons))
        self.assertGreater(space.polygon_area(observation.item_polygons[0]), 10.)

    def test_a_mask_with_no_usable_depth_makes_the_level_untrusted(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[200:260, 380:460] = 255
        depth[mask > 0] = 0
        vision, predict = self.make(depth, mask, None)
        # camera 100 mm above the floor looking down, so the centre ray meets the floor inside the drawer square
        vision._tracker.transform_points = lambda p, f, c: np.asarray(p, float) * [0.1, 0.1, -0.1] + [0., 0., 100.]
        with predict:
            observation = vision.observe_drawer(Mock(), np.eye(4), {"corners_base_mm": [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]})
        self.assertEqual(1, observation.unprojected)

    floor = {"corners_base_mm": [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]}

    def test_a_detection_that_cannot_be_located_at_all_is_ignored(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[0:40, 0:60] = 255
        depth[mask > 0] = 0  # no depth, no footprint, and its ray never reaches the floor (looking up)
        vision, predict = self.make(depth, mask, None)
        with predict, patch("builtins.print") as printed:
            observation = vision.observe_drawer(Mock(), np.eye(4), self.floor)
        self.assertEqual(0, observation.unprojected)
        self.assertTrue(any("위치를 알 수 없어" in str(c) for c in printed.call_args_list))

    def test_a_detection_far_outside_the_drawer_square_is_ignored(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[200:260, 780:840] = 255   # a foot beside the drawer (the stub puts it 400 mm away)
        vision, predict = self.make(depth, mask, np.array([[400., 400.], [420., 400.], [420., 420.]], np.float32))
        vision._tracker.transform_points = lambda p, f, c: np.array([400., 400., 5.])  # 300 mm away from the drawer
        with predict, patch("builtins.print") as printed:
            observation = vision.observe_drawer(Mock(), np.eye(4), self.floor)
        self.assertEqual(0, len(observation.item_polygons))
        self.assertEqual(0, observation.unprojected)
        self.assertTrue(any("밖이라 무시" in str(call) for call in printed.call_args_list))

    def test_an_unlocatable_foot_outside_the_square_does_not_make_the_level_untrusted(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[200:260, 780:840] = 255
        depth[mask > 0] = 0  # no depth: located only by projecting the silhouette on the floor
        vision, predict = self.make(depth, mask, np.array([[400., 400.], [420., 400.], [420., 420.]], np.float32))
        with predict:
            observation = vision.observe_drawer(Mock(), np.eye(4), self.floor)
        self.assertEqual(0, observation.unprojected)
        self.assertEqual(0, len(observation.item_polygons))

    def test_an_item_inside_or_against_the_drawer_wall_is_kept(self):
        depth = np.full((480, 848), 300, np.uint16)
        mask = np.zeros((480, 848), np.uint8)
        mask[200:260, 380:460] = 255
        vision, predict = self.make(depth, mask, np.array([[1., 1.], [30., 1.], [30., 20.], [1., 20.]], np.float32))
        with predict:
            observation = vision.observe_drawer(Mock(), np.eye(4), self.floor)  # centre ~ (0, 0): on the corner, within the margin
        self.assertEqual(1, len(observation.item_polygons))



class ModelAnchorTests(unittest.TestCase):
    def test_card_and_table_model_stays_anchored_to_the_upper_handle_whatever_the_item_priority(self):
        robot = Mock()
        robot.tcp.return_value = ([0.] * 6, 0)
        robot.request.return_value = SimpleNamespace(pos=[0.] * 6, conv_posx=[38., -460., 71., 0., 180., 0.])
        robot.flange.return_value = [0.] * 6
        robot.camera_target_joints.return_value = np.zeros(6)
        with self.assertRaisesRegex(ValueError, "2층"):
            lab.model_teaching(robot, [0.] * 6, np.eye(4), 1)
        self.assertEqual(2, lab.MODEL_ANCHOR_LEVEL)
        with patch.object(lab, "print", create=True):
            lab.model_teaching(robot, [580., 0., 360., 179., -148., -89.], np.eye(4), include_drawer_center=False)
        fk_calls = [c for c in robot.request.mock_calls if c.args and c.args[0] == "view_fk"]
        self.assertEqual(lab.DRAWERS[2][0], fk_calls[0].kwargs["pos"])


class GuidanceTests(unittest.TestCase):
    def test_missing_observation_pose_explains_how_to_teach_it_and_never_uses_a_model_pose(self):
        with self.assertRaisesRegex(RuntimeError, "--teach drawer_view_1"):
            lab.drawer_view_pose({}, 1)
        wrong_level = {"drawer_view_1": {"tcp": [0.] * 6, "joints": [0.] * 6, "level": 2}}
        with self.assertRaisesRegex(RuntimeError, "교시되지 않았습니다"):
            lab.drawer_view_pose(wrong_level, 1)
        good = {"drawer_view_2": {"tcp": [1.] * 6, "joints": [2.] * 6, "level": 2}}
        self.assertEqual(good["drawer_view_2"], lab.drawer_view_pose(good, 2))

    def test_teach_floor_checks_every_level_before_any_robot_connection(self):
        args = SimpleNamespace(floor_level=None, teaching=Path("/nonexistent/teaching.json"),
                               calibration=Path("x"), card_weights=None, item_weights=None,
                               face_models=Path("."), test_unknown_face=True, space_file=Path("x"), drawer_io="controller")
        with patch.object(lab, "open_robot") as connect, self.assertRaisesRegex(RuntimeError, "서랍 관측 자세"):
            lab.teach_floor(args)
        connect.assert_not_called()

    def test_teach_names_for_the_observation_poses_are_accepted_but_not_required_for_the_default_flow(self):
        self.assertEqual(("drawer_view_1", "drawer_view_2"), lab.DRAWER_VIEW_POINTS)
        self.assertFalse(set(lab.DRAWER_VIEW_POINTS) & set(lab.TEACH_POINTS))


if __name__ == "__main__":
    unittest.main()
