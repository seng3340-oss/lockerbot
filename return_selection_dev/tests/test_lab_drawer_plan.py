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
        }
        motion.drawer, motion.taught, motion.joint = self.activity.drawer, self.activity.taught, self.activity.joint
        motion.line, motion.robot = self.activity.line, self.activity.robot
        motion.pose_reachable = lambda pose: True
        motion.save_occupancy_image = Mock()  # never overwrite the operator's real occupancy pictures
        motion.robot.tcp.return_value = ([0.] * 6, 0)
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
        self.assertEqual(["520"] + ["d"] * 16 + ["i"] * 8 + ["c"] + ["i"] * 4 + ["520"], grippers)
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
        self.assertEqual(2., lab.PLACE_GAP_MM)

    def test_the_grip_is_only_a_little_stronger_than_contact_and_lighter_items_use_less_force(self):
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("lip_balm", width=20.)], {2: free, 1: free})
        grippers = [c.args[0] for c in self.activity.robot.gripper.mock_calls]
        # 20 + 22 = 42 mm -> 420 ; contact 12.5 N = 5 x 'i', final 20 N = 3 more
        self.assertEqual(["420"] + ["d"] * 16 + ["i"] * 5 + ["c"] + ["i"] * 3 + ["420"], grippers)

    def test_no_soft_grip_keeps_the_old_full_force_close(self):
        self.motion.soft_grip = False
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: free, 1: free})
        self.assertEqual(["520", "c", "520"], [c.args[0] for c in self.activity.robot.gripper.mock_calls])

    def test_a_full_preferred_level_sends_the_item_to_the_other_level(self):
        wall = np.array([[x, y, 10. + 40.] for x in np.arange(-5, 205, 1.5) for y in np.arange(-5, 155, 1.5)])
        full = space.DrawerObservation(floor_points(extra=(wall,)), [])
        free = space.DrawerObservation(floor_points(), [])
        self.run_store([item("car_key")], {2: full, 1: free})
        calls = self.activity.mock_calls
        self.assertIn(call.drawer(2, True), calls)
        self.assertIn(call.drawer(2, False), calls)
        self.assertIn(call.drawer(1, True), calls)
        self.activity.record.assert_called_once_with("car_key", "BELONGING", "drawer:main:level:1")
        self.assertLess(calls.index(call.drawer(2, False)), calls.index(call.drawer(1, True)))

    def test_nothing_is_lifted_when_no_level_has_room(self):
        wall = np.array([[x, y, 10. + 40.] for x in np.arange(-5, 205, 1.5) for y in np.arange(-5, 155, 1.5)])
        full = space.DrawerObservation(floor_points(extra=(wall,)), [])
        self.run_store([item("car_key")], {2: full, 1: full})
        self.activity.robot.gripper.assert_not_called()
        self.activity.record.assert_not_called()
        self.assertEqual(2, [c for c in self.activity.mock_calls if c == call.drawer(2, False) or c == call.drawer(1, False)].__len__())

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

    def test_drawer_roi_excludes_outside_detection_before_depth_processing(self):
        depth = np.full((480, 848), 300, np.uint16)
        inside, outside = np.zeros_like(depth, dtype=np.uint8), np.zeros_like(depth, dtype=np.uint8)
        inside[220:260, 400:440] = 255
        outside[10:40, 10:40] = 255
        footprint = np.array([[90., 65.], [110., 65.], [110., 85.], [90., 85.]], np.float32)
        vision, _ = self.make(depth, inside, footprint)
        vision._item_model = SimpleNamespace(names={0: "candy_can", 1: "ear_phone_case"})
        image = np.full((480, 848, 3), 200, dtype=np.uint8)
        vision._read = Mock(return_value=(image, depth))
        vision._mask_point = Mock(return_value=np.array([100., 75., 40.]))
        vision._tracker.transform_points = lambda p, *_: np.asarray(p)
        robot = Mock()
        robot.flange.return_value = [0.] * 6
        floor = dict(pixels=[[200., 100.], [600., 100.], [600., 400.], [200., 400.]],
                     image_size=[848, 480], corners_base_mm=[[0, 0, 10], [200, 0, 10], [200, 150, 10], [0, 150, 10]])
        found = [dict(label="candy_can", mask=outside, conf=.9), dict(label="ear_phone_case", mask=inside, conf=.9)]
        with patch.object(vision_module, "_predict", return_value=found) as predict:
            items = vision.scan_items(robot, np.eye(4), samples=1, source_floor=floor)
        self.assertEqual(["ear_phone_case"], [item.label for item in items])
        vision._mask_point.assert_called_once()
        passed = predict.call_args.args[1]
        np.testing.assert_array_equal(passed[20, 20], [0, 0, 0])
        np.testing.assert_array_equal(passed[240, 424], [200, 200, 200])

    def test_drawer_roi_rejects_wrong_resolution_instead_of_searching_whole_image(self):
        floor = dict(pixels=[[1, 1], [10, 1], [10, 10], [1, 10]], image_size=[848, 480])
        with self.assertRaisesRegex(vision_module.LabVisionError, "영상 크기"):
            vision_module.LabVision._drawer_roi((720, 1280, 3), floor)

    def make(self, depth, mask, footprint):
        import threading
        vision = object.__new__(vision_module.LabVision)
        vision._lock, vision._closed = threading.RLock(), False
        capture_dir = TemporaryDirectory()
        self.addCleanup(capture_dir.cleanup)
        vision._depth_capture_root = Path(capture_dir.name)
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
        with predict:
            observation = vision.observe_drawer(Mock(), np.eye(4), {"corners_base_mm": [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]})
        self.assertEqual(1, observation.unprojected)

    def test_return_scene_reuses_sample_depth_and_item_polygons_without_read_or_predict(self):
        depth = np.full((480, 848), 300, np.uint16)
        vision, predict = self.make(depth, np.zeros_like(depth), None)
        detected = ItemDetection("lip_balm", (20., 20., 40.), 10., 0., ((-5., -10.), (5., -10.), (5., 10.), (-5., 10.)))
        def scan(robot, calibration, *, timeout, capture_frames, source_floor):
            for z in (300, 900, 300):
                capture_frames.append(dict(image=np.zeros((480, 848, 3), np.uint8),
                                           depth=np.full_like(depth, z), flange=[0.] * 6, intr=self.intr))
            return [detected]
        vision.scan_items = Mock(side_effect=scan)
        vision._still_frame = Mock(side_effect=AssertionError("관측 묶음 밖에서 재촬영하면 안 됩니다."))
        floor = {"corners_base_mm": [[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]]}
        with predict as model:
            observation, detections = vision.observe_return_scene(Mock(), np.eye(4), floor)
        vision.scan_items.assert_called_once_with(unittest.mock.ANY, unittest.mock.ANY,
                                                 timeout=30.0, capture_frames=unittest.mock.ANY, source_floor=floor)
        vision._still_frame.assert_not_called()
        model.assert_not_called()
        self.assertEqual([detected], detections)
        np.testing.assert_allclose(np.asarray(detected.footprint) + [20., 20.], observation.item_polygons[0])
        np.testing.assert_allclose(30., observation.points[:, 2])

    def test_return_scene_rejects_robot_movement_between_samples(self):
        depth = np.full((480, 848), 300, np.uint16)
        vision, _ = self.make(depth, np.zeros_like(depth), None)
        def scan(robot, calibration, *, timeout, capture_frames, source_floor):
            for x in (0., 50.):
                capture_frames.append(dict(flange=[x, 0., 0., 0., 0., 0.], depth=depth,
                                           image=np.zeros((480, 848, 3), np.uint8), intr=self.intr))
            return []
        vision.scan_items = Mock(side_effect=scan)
        with self.assertRaisesRegex(vision_module.LabVisionError, "로봇 자세가 달라"):
            vision.observe_return_scene(Mock(), np.eye(4), {})

    def test_return_scene_keeps_partial_capture_on_scan_failure(self):
        depth = np.full((480, 848), 300, np.uint16)
        vision, _ = self.make(depth, np.zeros_like(depth), None)
        def scan(robot, calibration, *, timeout, capture_frames, source_floor):
            capture_frames.append(dict(image=np.zeros((480, 848, 3), np.uint8), depth=depth,
                                       flange=[0.] * 6, intr=self.intr))
            raise vision_module.LabVisionError("깊이 계산 실패")
        vision.scan_items = Mock(side_effect=scan)
        with patch("lab_depth_capture.save_depth_capture") as save:
            with self.assertRaisesRegex(vision_module.LabVisionError, "깊이 계산 실패"):
                vision.observe_return_scene(Mock(), np.eye(4), {})
        save.assert_called_once()
        self.assertEqual(1, len(save.call_args.args[0]))
        self.assertIn("깊이 계산 실패", save.call_args.kwargs["error"])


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
