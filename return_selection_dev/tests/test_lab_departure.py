"""Going out / leaving work: drawer pick planning, press-and-drag, card to tray, task flow and records. No robot."""

from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "ws_cobot2/src/lockerbot_storage"))
sys.path.insert(0, str(ROOT / "return_selection_dev"))
sys.path.insert(0, str(ROOT / "scripts/card_tracker"))
import lab_departure as dep
import lab_drawer_space as space
import lab_entry as lab
from lab_entry_vision import ItemDetection
from lab_push_force import PushForceExceeded

QUAD = np.array([[0., 0., 10.], [160., 0., 10.], [160., 100., 10.], [0., 100., 10.]])


def record():
    floor = space.floor_record(1, QUAD, [[1, 1]] * 4, [0.] * 6, [1., 2., 3., 4., 5., 6.], [0.] * 6, (848, 480), "x")
    floor["observe_joints"] = [1., 2., 3., 4., 5., 6.]
    return floor


def floor_points(extra=()):
    xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
    points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
    return np.vstack((points, *extra)) if extra else points


def slab(x0, x1, y0, y1, height=24.):
    return np.array([[x, y, 10. + height] for x in np.arange(x0, x1, 1.5) for y in np.arange(y0, y1, 1.5)])


def box(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)


def observation(boxes, labels, silhouettes=None):
    points = floor_points(extra=[slab(b[0][0], b[1][0], b[0][1], b[2][1]) for b in boxes])
    return space.DrawerObservation(points, list(silhouettes or boxes), 0, 0, list(labels))


def occupancy(boxes, labels, silhouettes=None):
    return space.build_occupancy(record(), observation(boxes, labels, silhouettes), unknown_blocks=False)


TEACHING = {"tray_corner_a": {"tcp": [200., -100., 0.]}, "tray_corner_b": {"tcp": [500., 100., 0.]},
            "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}}


# ----------------------------------------------------------------------------- planning
class GraspRoomTests(unittest.TestCase):
    def test_an_item_in_the_open_has_room_for_the_fingers(self):
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"])  # 40 x 20 mm, closes across Y
        width, axis, _ = space.object_grasp(occ.objects[0])
        self.assertIsNone(space.grasp_clearance(occ, 0, width + 22., axis, width))

    def test_an_item_against_the_wall_leaves_no_room_for_the_outer_finger(self):
        occ = occupancy([box(60, 100, 3, 23)], ["car_key"])  # 3 mm from the y = 0 wall
        width, axis, _ = space.object_grasp(occ.objects[0])
        self.assertIn("벽", space.grasp_clearance(occ, 0, width + 22., axis, width))

    def test_the_drag_goes_toward_the_middle_and_just_far_enough(self):
        occ = occupancy([box(60, 100, 3, 23)], ["car_key"])
        width, axis, _ = space.object_grasp(occ.objects[0])
        slide, why = space.plan_center_slide(occ, 0, width + 22., axis, width)
        self.assertIsNotNone(slide, why)
        self.assertGreater(slide.direction[1], 0.)  # away from the y = 0 wall, toward the middle (y = 50)
        self.assertLessEqual(slide.distance_mm, space.SLIDE_MAX_MM)
        moved = occ.moved(0, np.asarray(slide.direction) * slide.distance_mm)
        self.assertIsNone(space.grasp_clearance(moved, 0, width + 22., axis, width))
        shorter = occ.moved(0, np.asarray(slide.direction) * (slide.distance_mm - space.SLIDE_STEP_MM))
        self.assertIsNotNone(space.grasp_clearance(shorter, 0, width + 22., axis, width))  # not farther than needed

    def test_an_item_touching_the_wall_can_still_be_dragged_away_from_it(self):
        occ = occupancy([box(60, 100, 0, 20)], ["lip_balm"])  # flat against the y = 0 wall (lip balm case)
        width, axis, _ = space.object_grasp(occ.objects[0])
        self.assertIsNotNone(space.grasp_clearance(occ, 0, width + 22., axis, width))
        slide, why = space.plan_center_slide(occ, 0, width + 22., axis, width)
        self.assertIsNotNone(slide, why)
        self.assertGreater(slide.direction[1], 0.)

    def test_a_drag_that_would_hit_a_neighbour_is_not_planned(self):
        occ = occupancy([box(60, 100, 3, 23), box(50, 110, 30, 97)], ["car_key", "ear_phone_case"])
        width, axis, _ = space.object_grasp(occ.objects[0])
        slide, why = space.plan_center_slide(occ, 0, width + 22., axis, width)
        self.assertIsNone(slide)
        self.assertTrue(why)

    def test_the_pick_uses_the_depth_outline_centre_not_the_camera_silhouette(self):
        silhouette = [box(60, 100, 40, 72)]  # the camera silhouette sticks out 12 mm on +y (side face)
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"], silhouette)
        plan = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10.)
        self.assertAlmostEqual(50., plan["pick"][1], delta=2.)  # middle of the real footprint (40..60)
        self.assertAlmostEqual(80., plan["pick"][0], delta=2.)

    def test_the_pick_depth_keeps_clearance_for_a_shallow_item(self):
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"])
        obj = occ.objects[0]
        plan = dep.drawer_pick(record(), obj, TEACHING, -10.)
        top = 10. + obj.height_mm
        self.assertAlmostEqual(top - 10. - lab.ITEM_TABLE_CLEARANCE_MM, plan["depth"])
        self.assertAlmostEqual(top - plan["depth"], plan["pick"][2], delta=0.5)  # tool straight down
        self.assertGreaterEqual(plan["pick"][2], 10. + lab.ITEM_TABLE_CLEARANCE_MM - 1e-6)

    def test_the_drawer_pick_descends_an_extra_ten_mm_when_there_is_room(self):
        outline = box(60, 100, 40, 60)
        obj = space.DrawerObject("candy_can", outline, height_mm=70., center=outline.mean(axis=0))
        plan = dep.drawer_pick(record(), obj, TEACHING, -10.)
        old_depth = lab.item_grasp_depth(plan["top"], plan["bottom"], -10.)
        self.assertAlmostEqual(old_depth, plan["depth"])
        self.assertAlmostEqual(plan["pick"][2] - 10., plan["lower_pick"][2])

    def test_camera_floor_height_is_logged_against_the_taught_plane(self):
        points = floor_points()
        points[:, 2] -= 3.5
        observed = space.DrawerObservation(points)
        occ = space.build_occupancy(record(), observed, unknown_blocks=False)
        taught, camera, samples = dep.drawer_floor_observation(record(), occ, points)
        self.assertAlmostEqual(10., taught)
        self.assertAlmostEqual(6.5, camera)
        self.assertGreater(samples, 50)

    def test_two_items_of_the_same_class_cannot_be_told_apart(self):
        occ = occupancy([box(20, 50, 40, 60), box(100, 130, 40, 60)], ["car_key", "car_key"])
        with self.assertRaises(dep.ItemMotionError) as caught:
            dep.find_object(occ, "car_key")
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)


# ----------------------------------------------------------------------------- press and drag
class PressSlideTests(unittest.TestCase):
    def setUp(self):
        self.activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.robot = self.activity.robot
        motion.robot.tcp.return_value = ([80., 13., 150., 0., 180., 0.], 0)
        motion.line, motion.joint = self.activity.line, self.activity.joint
        motion.guarded_line, motion.calibrate_force = self.activity.guarded, self.activity.calibrate
        motion.pose_reachable = lambda pose: True
        motion.soft_grip = False
        self.motion = motion
        self.slide = space.Slide(0, "car_key", (0., 1.), 20., (80., 13.), (80., 33.))

    def test_without_contact_nothing_is_dragged(self):
        from lab_push_force import SlideRecovered

        stopped = ([80., 13., 30., 0., 180., 0.], 0)
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), stopped]
        with patch.object(dep.time, "sleep"), self.assertRaisesRegex(SlideRecovered, "접촉"):
            self.motion.press_slide(record(), self.slide, 34., [0., 180., 0.])
        self.assertEqual(1, self.activity.guarded.call_count)  # only the descent
        calls = self.activity.mock_calls
        lift = call.line([80., 13., 114., 0., 180., 0.], speed=lab.PRESS_LIFT_SPEED_MM_S)
        safe = call.joint("서랍 Safe Point", lab.SAFE)
        reset = call.robot.gripper(str(lab.RG2_IDLE_OPENING))
        self.assertLess(calls.index(lift), calls.index(safe))
        self.assertLess(calls.index(safe), calls.index(reset))
        descent = self.activity.guarded.call_args
        self.assertAlmostEqual(10. + lab.PRESS_FLOOR_GUARD_MM, descent.args[0][2])  # searched down to the floor guard
        self.assertAlmostEqual(lab.PRESS_FORCE_N, descent.kwargs["monitor"].limit_z)

    def test_on_contact_it_drags_in_strokes_at_the_contact_height(self):
        contact = [80., 13., 32.5, 0., 180., 0.]
        def guard(target, *, speed, monitor):
            if self.activity.guarded.call_count == 1:
                monitor.peak_z = lab.PRESS_FORCE_N + 0.5
                raise PushForceExceeded("닿음")
        self.activity.guarded.side_effect = guard
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), (contact, 0), (contact, 0), ([80., 33., 32.5, 0., 180., 0.], 0)]
        with patch("builtins.print"):
            self.motion.press_slide(record(), self.slide, 34., [0., 180., 0.])
        drag_calls = self.activity.guarded.call_args_list[1:]
        strokes = [c.args[0] for c in drag_calls]
        drag_monitor = drag_calls[0].kwargs["monitor"]
        self.assertEqual((10., 10.), (drag_monitor.limit_xy, drag_monitor.limit_z))
        # Force is measured relative to the contact preload established before the first stroke.
        drag_monitor.calibrate([(0., 0., 4.6)] * 3)
        for _ in range(drag_monitor.debounce):
            self.assertIsNone(drag_monitor.update((5., 0., 9.8)))  # the demo's +5.2 N spike
        for _ in range(drag_monitor.debounce):
            stop = drag_monitor.update((5., 0., 14.7))
        self.assertIn("외력 한계 초과", stop)
        self.assertEqual(2, len(strokes))  # 20 mm in 10 mm strokes
        self.assertTrue(all(abs(p[2] - 32.5) < 1e-9 for p in strokes))  # dragged at the touch height, not lifted
        calls = [c[0] for c in self.activity.mock_calls]
        first_stroke = [i for i, c in enumerate(calls) if c == "guarded"][1]
        self.assertNotIn("line", calls[:first_stroke])  # no lift between the touch and the drag
        self.assertAlmostEqual(33., strokes[-1][1])
        self.assertEqual(str(lab.RG2_IDLE_OPENING), self.activity.robot.gripper.call_args.args[0])

    def test_it_never_presses_below_the_floor_guard(self):
        with self.assertRaisesRegex(RuntimeError, "접촉"):
            self.motion.press_slide(record(), self.slide, 14., [0., 180., 0.])  # a 4 mm flat item on a z = 10 floor
        lowest = self.activity.guarded.call_args.args[0][2]
        self.assertGreaterEqual(lowest, 10. + lab.PRESS_FLOOR_GUARD_MM - 1e-9)

    def test_it_keeps_going_down_past_a_camera_top_that_is_too_high(self):
        # real run: the camera top was ~10 mm above the real lip balm; stopping 4 mm below it never touched
        contact = [80., 13., 25., 0., 180., 0.]  # 9 mm below the 34 mm the camera reported
        def guard(target, *, speed, monitor):
            if self.activity.guarded.call_count == 1:
                self.assertLess(target[2], 25.)
                monitor.peak_z = lab.PRESS_FORCE_N + 0.5
                raise PushForceExceeded("닿음")
        self.activity.guarded.side_effect = guard
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), (contact, 0), (contact, 0),
                                               ([80., 33., 25., 0., 180., 0.], 0)]
        with patch("builtins.print"):
            self.motion.press_slide(record(), self.slide, 34., [0., 180., 0.])
        self.assertTrue(all(abs(c.args[0][2] - 25.) < 1e-9 for c in self.activity.guarded.call_args_list[1:]))

    def test_a_touch_just_above_the_floor_is_not_dragged(self):
        from lab_push_force import SlideRecovered

        contact = [80., 13., 10. + lab.PRESS_FLOOR_GUARD_MM + 1., 0., 180., 0.]
        def guard(target, *, speed, monitor):
            monitor.peak_z = lab.PRESS_FORCE_N + 0.5
            raise PushForceExceeded("닿음")
        self.activity.guarded.side_effect = guard
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), (contact, 0), (contact, 0)]
        with patch("builtins.print"), patch.object(dep.time, "sleep"), self.assertRaisesRegex(SlideRecovered, "바닥"):
            self.motion.press_slide(record(), self.slide, 34., [0., 180., 0.])
        self.assertEqual(1, self.activity.guarded.call_count)  # no drag stroke

    def test_a_failed_drag_stroke_aborts_without_a_lift_or_gripper_command(self):
        contact = [80., 13., 32.5, 0., 180., 0.]
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), (contact, 0)]

        def guard(target, *, speed, monitor):
            if self.activity.guarded.call_count == 1:
                monitor.peak_z = lab.PRESS_FORCE_N + 0.5
                raise PushForceExceeded("닿음")
            raise PushForceExceeded("옆으로 걸림")

        self.activity.guarded.side_effect = guard
        self.activity.robot.require_standby.side_effect = RuntimeError("로봇 보호 정지")
        with patch("builtins.print"), self.assertRaisesRegex(RuntimeError, "자동 닫기 보류"):
            self.motion.press_slide(record(), self.slide, 34., [0., 180., 0.])
        self.assertEqual(2, self.activity.guarded.call_count)
        self.activity.line.assert_not_called()  # no lift at all: neither before the drag nor after the failure
        self.activity.robot.gripper.assert_called_once_with("c")


# ----------------------------------------------------------------------------- card
class CardTests(unittest.TestCase):
    def holder(self, pick_xy=(100., -420.)):
        slot = SimpleNamespace(name="유지환", pick=SimpleNamespace(posx=[*pick_xy, 160., 0., 180., 0.]))
        return SimpleNamespace(slot=lambda user: slot, view=SimpleNamespace(posj=[0.] * 6))

    def departure(self, edge_xy):
        motion = Mock()
        motion.teaching = TEACHING
        motion.robot.tcp.return_value = ([0., 0., 300., 0., 180., 0.], 0)
        vision = Mock()
        vision.card_target.return_value = SimpleNamespace(edge=[*edge_xy, 230.], inward=[0., 0., -1.])
        vision.scan_items.return_value = []
        return dep.Departure(motion, vision, np.eye(4), {}, correction=-10., holder=self.holder()), motion

    def test_a_card_far_from_the_taught_slot_is_not_grabbed(self):
        departure, motion = self.departure((140., -420.))  # 40 mm off
        with patch("builtins.print"), self.assertRaises(dep.ItemMotionError) as caught:
            departure.return_card("jihwan", "jihwan_card")
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)
        motion.grab_card.assert_not_called()

    def test_the_card_is_pulled_out_along_the_card_and_laid_on_the_tray(self):
        departure, motion = self.departure((103., -418.))
        with patch("builtins.print"):
            departure.return_card("jihwan", "jihwan_card")
        self.assertEqual(lab.CARD_PULL_MM, motion.grab_card.call_args.kwargs["lift_mm"])
        motion.card_to_tray.assert_called_once()
        xy = motion.card_to_tray.call_args.args[0]
        self.assertTrue(200. <= xy[0] <= 500. and -100. <= xy[1] <= 100.)
        motion.line.assert_not_called()  # no raise and no separate turn to vertical after the pull
        self.assertFalse(motion.card_to_tray.call_args.kwargs["via_tray_scan"])  # straight on to the tray
        self.assertEqual(1, motion.joint.call_count)  # only the holder view before looking; none after the grab
        calls = [c[0] for c in motion.mock_calls]
        self.assertEqual(calls.index("grab_card") + 1, calls.index("card_to_tray"))  # nothing in between

    def test_card_to_tray_stops_on_contact_and_opens_only_partly(self):
        activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.robot, motion.line, motion.taught = activity.robot, activity.line, activity.taught
        motion.guarded_line, motion.calibrate_force = activity.guarded, activity.calibrate
        motion.pose_reachable = lambda pose: True
        motion.card_reach_mm = 25.
        motion.robot.tcp.return_value = ([300., 0., 200., 0., 170., 0.], 0)
        activity.guarded.side_effect = PushForceExceeded("닿음")
        with patch("builtins.print"), patch.object(lab.time, "sleep"):
            angles = motion.card_to_tray((300., 0.), 0., 0.)
        self.assertEqual(180., angles[1])  # straight down
        lowest = activity.guarded.call_args.args[0]
        from lab_card_geometry import CARD_LONG_MM
        from track_card_v3 import BITE_MM
        self.assertAlmostEqual(CARD_LONG_MM - BITE_MM - 25. - 8., lowest[2])
        self.assertEqual([call(str(lab.CARD_RELEASE_OPENING)), call(str(lab.RG2_IDLE_OPENING))],
                         activity.robot.gripper.call_args_list)


# ----------------------------------------------------------------------------- task flow
class FakeStorage:
    def __init__(self, rows):
        self.rows = {r["item_id"]: dict(r) for r in rows}
        self.results, self.attendance, self.pending = [], [], {}

    def initialize_departure(self):
        pass

    def require_no_pending_departure(self):
        if self.pending:
            raise RuntimeError("pending")

    def list_items(self, user_id, *, stored_only=False):
        return [dict(r) for r in self.rows.values()]

    def set_departure_pending(self, task_id, user_id, detail):
        self.pending[task_id] = detail

    def clear_departure_pending(self, task_id):
        self.pending.pop(task_id, None)

    def record_item_result(self, user_id, item_id, action, **kwargs):
        self.results.append((item_id, action, kwargs["outcome"], kwargs["target_location"]))

    def record_attendance(self, user_id, event_type, **kwargs):
        self.attendance.append(event_type)


def row(item_id, kind="BELONGING", location="drawer:main:level:1"):
    return dict(item_id=item_id, owner_id="jihwan", name=item_id, kind=kind, status="STORED", location=location,
                updated_at="2026-12-01T00:00:00+00:00", last_confirmed_status="STORED",
                last_confirmed_location=location, last_confirmed_at="2026-12-01T00:00:00+00:00")


class PresenceScanTests(unittest.TestCase):
    """real run: the confirmation scan after placing the lip balm failed on '짧은 폭 방향이 안정되지 않았습니다'."""

    def test_an_unstable_axis_is_an_error_only_when_the_axis_is_needed(self):
        from lab_entry_vision import LabVision, LabVisionError
        grasps = [(20., 10., 180.), (20., 60., 180.), (21., 100., 180.)]  # the axis jumps between frames
        with self.assertRaises(LabVisionError):
            LabVision._stable_grasp(grasps)
        import inspect
        self.assertIn("require_axis", inspect.signature(LabVision.scan_items).parameters)
        self.assertTrue(inspect.signature(LabVision.scan_items).parameters["require_axis"].default)  # picks stay strict


class FlowTests(unittest.TestCase):
    def run_flow(self, intent, rows, *, said=None, item_error=None, card_error=None, blocked=None):
        from lockerbot_return_selection.selection import AuthenticatedSession

        storage = FakeStorage(rows)
        session = AuthenticatedSession("s", "jihwan", datetime.now(timezone.utc) + timedelta(minutes=5), True)
        dialog = Mock()
        dialog.last_task = said or {"text": "", "parsed": {"scope": "DEFAULT", "include": [], "exclude": []}}
        motion = Mock()
        returned = []

        class FakeDeparture:
            def __init__(self, *a, **k):
                pass

            def prepare_tray(self):
                returned.append("tray")

            def return_item(self, level, label):
                if blocked and label == blocked[0] and (level, blocked[1]) not in returned:
                    raise dep.GraspSpaceUnavailable("이웃 물품 간섭", "FAILED_UNCHANGED")
                if item_error and label == item_error[0]:
                    raise dep.ItemMotionError("x", item_error[1], drawer_safe=len(item_error) == 3)
                returned.append((level, label))

            def return_card(self, user, label):
                if card_error:
                    raise dep.ItemMotionError("x", card_error)
                returned.append(("card", label))

        with patch.object(dep, "Departure", FakeDeparture), patch("builtins.print"):
            try:
                dep.run_departure(storage, session, intent, dialog, motion, Mock(), np.eye(4), {1: {}, 2: {}},
                                  correction=-10., holder=Mock())
                error = None
            except RuntimeError as caught:
                error = caught
        self.last_dialog = dialog
        return storage, motion, returned, error

    ROWS = [row("car_key"), row("lip_balm", location="drawer:main:level:2"), row("jihwan_card", "ACCESS_CARD", "badge-slot:jihwan")]

    def test_going_out_returns_only_the_chosen_items_and_keeps_the_card(self):
        said = {"text": "외출할게 립밤 줘", "parsed": {"scope": "ONLY", "include": ["lip"], "exclude": []}}
        storage, motion, returned, error = self.run_flow("GO_OUT", self.ROWS, said=said)
        self.assertIsNone(error)
        self.assertEqual(["tray", (2, "lip_balm")], returned)
        self.assertEqual([("lip_balm", "RETURN", "SUCCESS", "tray:1")], storage.results)
        self.assertEqual(["GO_OUT"], storage.attendance)
        self.assertEqual({}, storage.pending)
        self.assertEqual([call(2, True), call(2, False, chain_next=False)], motion.drawer.call_args_list)

    def test_going_out_with_nothing_chosen_does_not_move(self):
        storage, motion, returned, error = self.run_flow("GO_OUT", self.ROWS)  # just "외출할게"
        self.assertEqual([], returned)
        motion.drawer.assert_not_called()
        self.assertEqual(["GO_OUT"], storage.attendance)  # going out is still recorded

    def test_retrieve_items_returns_chosen_items_without_changing_attendance_or_card(self):
        said = {"text": "립밤 줘", "parsed": {"scope": "ONLY", "include": ["lip"], "exclude": []}}
        storage, motion, returned, error = self.run_flow("RETRIEVE_ITEMS", self.ROWS, said=said)
        self.assertIsNone(error)
        self.assertEqual(["tray", (2, "lip_balm")], returned)
        self.assertEqual([("lip_balm", "RETURN", "SUCCESS", "tray:1")], storage.results)
        self.assertEqual([], storage.attendance)  # attendance stays untouched
        self.assertEqual({}, storage.pending)
        self.assertEqual([call(2, True), call(2, False, chain_next=False)], motion.drawer.call_args_list)

    def test_retrieve_items_refuses_badge_only_without_moving_or_recording_attendance(self):
        said = {"text": "출입증 줘", "parsed": {"scope": "ONLY", "include": ["badge"], "exclude": []}}
        storage, motion, returned, error = self.run_flow("RETRIEVE_ITEMS", self.ROWS, said=said)
        self.assertIsNone(error)
        self.assertEqual([], returned)
        motion.drawer.assert_not_called()
        self.assertEqual([], storage.attendance)
        spoken = " ".join(c.args[0] for c in self.last_dialog.say.call_args_list)
        self.assertIn("출입증은 퇴근할 때 돌려드릴게요.", spoken)

    def test_leaving_returns_every_belonging_level_by_level_then_the_card(self):
        storage, motion, returned, error = self.run_flow("CHECK_OUT", self.ROWS)
        self.assertIsNone(error)
        self.assertEqual(["tray", (1, "car_key"), (2, "lip_balm"), ("card", "jihwan_card")], returned)
        self.assertEqual([call(1, True), call(1, False, chain_next=True), call(2, True), call(2, False, chain_next=False)],
                         motion.drawer.call_args_list)  # straight from one drawer to the other
        self.assertEqual(["CHECK_OUT"], storage.attendance)
        self.assertEqual(3, len([r for r in storage.results if r[2] == "SUCCESS"]))

    def test_another_requested_item_on_the_same_floor_can_clear_blocked_grasp_space(self):
        rows = [row("car_key"), row("lip_balm"), row("jihwan_card", "ACCESS_CARD", "badge-slot:jihwan")]
        storage, _, returned, error = self.run_flow("CHECK_OUT", rows, blocked=("car_key", "lip_balm"))
        self.assertIsNone(error)
        self.assertEqual(["tray", (1, "lip_balm"), (1, "car_key"), ("card", "jihwan_card")], returned)
        self.assertTrue(all(outcome == "SUCCESS" for _, _, outcome, _ in storage.results))

    def test_an_untouched_failure_is_recorded_and_the_rest_continues_with_tts_without_raising(self):
        storage, motion, returned, error = self.run_flow("CHECK_OUT", self.ROWS, item_error=("car_key", "FAILED_UNCHANGED"))
        self.assertIsNone(error)
        self.assertIn(("car_key", "RETURN", "FAILED_UNCHANGED", "tray:1"), storage.results)
        self.assertIn((2, "lip_balm"), returned)
        self.assertIn(("card", "jihwan_card"), returned)
        self.assertEqual(("car_key",), motion.last_failures)
        self.assertEqual({}, storage.pending)
        self.assertEqual([], storage.attendance)
        spoken = " ".join(c.args[0] for c in self.last_dialog.say.call_args_list)
        self.assertIn("차 키를 가져오지 못했어요", spoken)

    def test_an_unknown_outcome_recovers_closes_drawers_and_completes_remaining_items(self):
        storage, motion, returned, error = self.run_flow("CHECK_OUT", self.ROWS, item_error=("car_key", "UNKNOWN"))
        self.assertIsNone(error)
        self.assertIn((2, "lip_balm"), returned)
        self.assertIn(("card", "jihwan_card"), returned)
        self.assertEqual({}, storage.pending)
        motion.retreat_to_safe.assert_called_once()
        self.assertEqual(
            [call(1, True), call(1, False, chain_next=True), call(2, True), call(2, False, chain_next=False)],
            motion.drawer.call_args_list,
        )
        spoken = " ".join(c.args[0] for c in self.last_dialog.say.call_args_list)
        self.assertIn("차 키를 가져오지 못했어요", spoken)

    def test_a_recovered_slide_skips_redundant_retreat_closes_drawers_and_continues(self):
        storage, motion, returned, error = self.run_flow(
            "CHECK_OUT", self.ROWS, item_error=("car_key", "FAILED_UNCHANGED", "drawer_safe"))
        self.assertIsNone(error)
        motion.retreat_to_safe.assert_not_called()
        self.assertIn((2, "lip_balm"), returned)
        self.assertIn(("card", "jihwan_card"), returned)
        self.assertEqual({}, storage.pending)
        self.assertEqual([], storage.attendance)

    def test_a_previous_unfinished_run_is_cleared_and_retry_with_card_already_on_tray_succeeds(self):
        retry_rows = [
            row("car_key", location="drawer:main:level:1"),
            {**row("lip_balm", location="tray:1"), "status": "ON_TRAY"},
            {**row("jihwan_card", "ACCESS_CARD", "tray:1"), "status": "ON_TRAY"},
        ]
        storage = FakeStorage(retry_rows)
        storage.pending["old"] = "이전 미완료"
        from lockerbot_return_selection.selection import AuthenticatedSession
        session = AuthenticatedSession("s", "jihwan", datetime.now(timezone.utc) + timedelta(minutes=5), True)
        dialog = Mock()
        dialog.last_task = {"text": "퇴근할게", "parsed": {"scope": "DEFAULT", "include": [], "exclude": []}}
        motion = Mock()
        returned = []

        class RetryDeparture:
            def __init__(self, *a, **k):
                pass

            def prepare_tray(self):
                returned.append("tray")

            def return_item(self, level, label):
                returned.append((level, label))

        with patch.object(dep, "Departure", RetryDeparture), patch("builtins.print"):
            dep.run_departure(storage, session, "CHECK_OUT", dialog, motion, Mock(), np.eye(4), {1: {}, 2: {}},
                              correction=-10., holder=Mock())
        self.assertEqual(["tray", (1, "car_key")], returned)
        self.assertEqual(["CHECK_OUT"], storage.attendance)
        self.assertEqual({}, storage.pending)


class StoragePendingTests(unittest.TestCase):
    def test_pending_marker_blocks_until_cleared(self):
        from lockerbot_storage import Storage, StorageError
        with tempfile.TemporaryDirectory() as folder:
            storage = Storage(Path(folder) / "lab.sqlite3")
            storage.initialize()
            storage.register_user("jihwan", "유지환")
            storage.require_no_pending_departure()  # an old database without the table is fine
            storage.initialize_departure()
            storage.set_departure_pending("t1", "jihwan", "진행 중")
            with self.assertRaises(StorageError):
                storage.require_no_pending_departure()
            with self.assertRaises(StorageError):
                storage.set_departure_pending("t2", "jihwan", "다른 작업")
            storage.clear_departure_pending("t1")
            storage.require_no_pending_departure()


class RequestedItemsTests(unittest.TestCase):
    STORED = ["candy_can", "car_key", "ear_phone_case", "lip_balm"]

    def ask(self, intent, scope="DEFAULT", include=(), exclude=(), text=""):
        task = {"text": text, "parsed": {"scope": scope, "include": list(include), "exclude": list(exclude)}}
        return dep.requested_items(intent, task, self.STORED)

    def test_going_out_without_naming_anything_hands_out_nothing(self):
        self.assertEqual(([], []), self.ask("GO_OUT"))

    def test_going_out_with_named_items_hands_out_only_those(self):
        self.assertEqual((["car_key", "lip_balm"], []), self.ask("GO_OUT", "ONLY", ["car_key", "lip"]))
        self.assertEqual((["ear_phone_case"], []), self.ask("GO_OUT", "DEFAULT", ["earphone"]))

    def test_going_out_with_everything_but_one(self):
        self.assertEqual((["candy_can", "car_key", "ear_phone_case"], []), self.ask("GO_OUT", "ALL", exclude=["lip"]))

    def test_leaving_hands_out_everything_unless_something_is_left(self):
        self.assertEqual((self.STORED, []), self.ask("CHECK_OUT"))
        self.assertEqual((["candy_can", "car_key", "ear_phone_case"], []), self.ask("CHECK_OUT", "ALL", exclude=["lip", "badge"]))

    def test_a_named_item_that_is_not_stored_is_reported(self):
        chosen, missing = dep.requested_items("GO_OUT", {"text": "", "parsed": {"scope": "ONLY", "include": ["car_key"], "exclude": []}},
                                              ["lip_balm"])
        self.assertEqual(([], ["car_key"]), (chosen, missing))

    def test_without_the_language_model_item_names_in_the_sentence_are_used(self):
        self.assertEqual((["car_key", "lip_balm"], []), dep.requested_items("GO_OUT", {"text": "외출할게 차키랑 립밤 줘", "parsed": None}, self.STORED))
        self.assertEqual(([], []), dep.requested_items("GO_OUT", {"text": "잠깐 나갔다 올게", "parsed": None}, self.STORED))

    def test_the_dialog_keeps_the_sentence_that_gave_the_task(self):
        import lab_dialog
        dialog = lab_dialog.Dialog("x", speak=False, typed=True, input_fn=lambda prompt: "외출할게 차키 줘")
        dialog.understand = Mock(return_value={"intent": "GO_OUT", "scope": "ONLY", "include": ["car_key"], "exclude": []})
        self.assertEqual("GO_OUT", dialog.ask_task("지환"))
        self.assertEqual("외출할게 차키 줘", dialog.last_task["text"])
        self.assertEqual(["car_key"], dialog.last_task["parsed"]["include"])


def touch_floor(motion, below_mm, floor_z=10.):
    """guarded_line stand-in: the closed fingertips touch the floor `below_mm` under the camera's estimate."""
    def guarded(target, *, speed, monitor):
        motion.robot.tcp.return_value = ([*target[:2], floor_z - below_mm, *target[3:]], 0)
        raise PushForceExceeded("바닥에 닿음")
    return guarded


# ----------------------------------------------------------------------------- one item, end to end (fake robot)
class NoRefine:
    """The close re-look has its own tests (RefinePickTests); flow tests keep the drawer-wide plan."""
    def setUp(self):
        super().setUp()
        refine = patch.object(dep.Departure, "refine_pick", lambda self, level, occupancy, index, plan: (plan, None))
        refine.start()
        self.addCleanup(refine.stop)


class ReturnItemTests(unittest.TestCase):
    def setUp(self):
        patcher = patch.object(dep, "PROBE_FLOOR", True)  # these tests drive the touch-the-floor measurement
        patcher.start()
        self.addCleanup(patcher.stop)
        refine = patch.object(dep.Departure, "refine_pick", lambda self, level, occupancy, index, plan: (plan, None))
        refine.start()  # the close re-look has its own tests (RefinePickTests)
        self.addCleanup(refine.stop)

    def run_item(self, looks, label="car_key", *, slide_error=None):
        motion = Mock()
        motion.teaching, motion.place_gap_mm = TEACHING, -3.
        motion.pose_reachable = lambda pose: True
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        motion.guarded_line.side_effect = [PushForceExceeded("바닥에 닿음"), None]
        motion.press_slide.side_effect = slide_error
        motion.robot.tcp.return_value = ([80., 50., 5., 0., 180., 0.], 0)
        placed = {}
        motion.lower_to_place.side_effect = lambda target: placed.update(xy=target[:2])
        vision = Mock()
        sequence = iter(looks)
        vision.observe_drawer.side_effect = lambda robot, calibration, floor: next(sequence)

        def scan(robot, calibration, *, finger_opening_mm, max_base_z_mm, require_axis=True):
            self.assertEqual(lab.RG2_IDLE_OPENING / 10., finger_opening_mm)
            self.assertEqual(lab.tray_ceiling(TEACHING), max_base_z_mm)  # airborne detections are not tray items
            self.assertFalse(require_axis)  # tray scans only need where items are, not a stable grasp axis
            if "xy" not in placed:
                return []
            return [ItemDetection(label, (*placed["xy"], 20.), 20., 0., ())]
        vision.scan_items.side_effect = scan
        departure = dep.Departure(motion, vision, np.eye(4), {1: record()}, correction=-10.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"):
            departure.return_item(1, label)
        return motion, vision, placed

    def test_an_item_with_room_is_picked_at_its_depth_centre_and_placed_on_the_tray(self):
        motion, vision, placed = self.run_item([observation([box(60, 100, 40, 60)], ["car_key"])])
        motion.press_slide.assert_not_called()
        pick = next(c.args[0] for c in motion.line.call_args_list if c.kwargs.get("speed") == 25.)
        self.assertAlmostEqual(pick[2] - 10., motion.guarded_line.call_args.args[0][2])
        self.assertAlmostEqual(80., pick[0], delta=2.)
        self.assertAlmostEqual(50., pick[1], delta=2.)
        self.assertTrue(200. <= placed["xy"][0] <= 500. and -100. <= placed["xy"][1] <= 100.)
        calls = [c[0] for c in motion.mock_calls]
        self.assertLess(calls.index("grip_item"), calls.index("lower_to_place"))

    def test_the_tray_map_marks_where_the_item_really_lies_and_the_next_one_avoids_it(self):
        # real run: items from the same departure were put partly on top of each other. The map held only the planned
        # polygon; the item really lay ~2 cm off it (grasp offset, smaller top-face outline).
        tray, _ = dep.tray_occupancy(TEACHING)
        lip = space.ItemShape("lip_balm", box(-36, 36, -10, 10), 42., 90., 20.)
        placement, _ = space.plan_slot(tray, lip)
        actual = (placement.xy[0] + 22., placement.xy[1] + 18.)
        real_outline = tuple(map(tuple, box(-40, 40, -13, 13)))  # wider than the drawer top face
        found = ItemDetection("lip_balm", (*actual, 20.), 26., 90., real_outline)
        other = ItemDetection("candy_can", (450., 60., 30.), 60., None, tuple(map(tuple, box(-30, 30, -30, 30))))
        with patch("builtins.print"):
            dep.Departure.mark_tray(tray, placement, "lip_balm", 20., found, [found, other])
        cell = lambda xy: tuple(np.round(tray.grid.to_px(np.array([xy]))[0]).astype(int))
        col, row = cell((actual[0] + 39., actual[1]))  # inside the real outline, outside the planned one
        self.assertTrue(tray.occupied[row, col])
        col, row = cell((450., 60.))
        self.assertTrue(tray.occupied[row, col])  # another item seen in the same scan is blocked where it is now
        nxt, _ = space.plan_slot(tray, space.ItemShape("ear_phone_case", box(-23, 23, -28, 28), 68., 0., 46.))
        real = tray.grid.fill(box(-40, 40, -13, 13) + np.array(actual)) > 0
        self.assertFalse((tray.grid.fill(nxt.polygon) > 0)[real].any())

    def test_items_on_the_tray_keep_a_wider_gap_than_in_the_drawer(self):
        import cv2
        tray, _ = dep.tray_occupancy(TEACHING)
        self.assertEqual(dep.TRAY_ITEM_CLEARANCE_MM, tray.item_clearance_mm)
        self.assertEqual(space.ITEM_CLEARANCE_MM, occupancy([box(60, 100, 40, 60)], ["car_key"]).item_clearance_mm)
        first, _ = space.plan_slot(tray, space.ItemShape("lip_balm", box(-36, 36, -10, 10), 42., 90., 20.))
        tray.add_item(first.polygon, "lip_balm", 20.)
        second, _ = space.plan_slot(tray, space.ItemShape("car_key", box(-35, 35, -17, 17), 57., 90., 35.))
        a = (tray.grid.fill(first.polygon) == 0).astype(np.uint8)
        gap = cv2.distanceTransform(a, cv2.DIST_L2, 5) * tray.grid.step
        self.assertGreaterEqual(float(gap[tray.grid.fill(second.polygon) > 0].min()),
                                dep.TRAY_ITEM_CLEARANCE_MM - 2. * tray.grid.step)

    def test_without_a_scanned_outline_the_planned_polygon_is_kept(self):
        tray, _ = dep.tray_occupancy(TEACHING)
        placement, _ = space.plan_slot(tray, space.ItemShape("car_key", box(-20, 20, -10, 10), 42., 90., 20.))
        found = ItemDetection("car_key", (*placement.xy, 20.), 20., 0., ())
        with patch("builtins.print"):
            dep.Departure.mark_tray(tray, placement, "car_key", 20., found, [found])
        self.assertTrue((tray.occupied & (tray.grid.fill(placement.polygon) > 0)).any())

    def test_an_item_against_the_wall_is_pressed_toward_the_middle_then_looked_at_again(self):
        # lip balm: never taken across its length, so a wall on its short side means press-and-drag
        looks = [observation([box(60, 100, 3, 23)], ["lip_balm"]), observation([box(60, 100, 25, 45)], ["lip_balm"])]
        motion, vision, placed = self.run_item(looks, "lip_balm")
        motion.press_slide.assert_called_once()
        slide = motion.press_slide.call_args.args[1]
        self.assertGreater(slide.direction[1], 0.)
        angles = motion.press_slide.call_args.args[3]
        tool = Rotation.from_euler("ZYZ", angles, degrees=True)
        self.assertAlmostEqual(0., tool.apply([1., 0., 0.])[1], places=6)  # fingers along BASE X (parallel to the Y wall)
        self.assertLess(tool.apply([0., 0., 1.])[1], 0.)  # leaned: the body moves away from the y = 0 wall
        self.assertEqual(2, vision.observe_drawer.call_count)  # looked again before picking
        pick = next(c.args[0] for c in motion.line.call_args_list if c.kwargs.get("speed") == 25.)
        self.assertAlmostEqual(35., pick[1], delta=2.)  # picked where it is after the drag

    def test_an_item_against_a_left_right_wall_is_pressed_with_the_fingers_along_that_wall(self):
        # real run: pressing with the fingers along BASE X put the finger joints into the left/right (X) wall
        looks = [observation([box(3, 23, 30, 70)], ["lip_balm"]), observation([box(25, 45, 30, 70)], ["lip_balm"])]
        motion, vision, placed = self.run_item(looks, "lip_balm")
        motion.press_slide.assert_called_once()
        self.assertGreater(motion.press_slide.call_args.args[1].direction[0], 0.)  # dragged away from the x = 0 wall
        tool = Rotation.from_euler("ZYZ", motion.press_slide.call_args.args[3], degrees=True)
        self.assertAlmostEqual(0., tool.apply([1., 0., 0.])[0], places=6)  # fingers along BASE Y (parallel to the X wall)
        self.assertLess(tool.apply([0., 0., 1.])[0], 0.)  # leaned: the body moves away from the x = 0 wall

    def test_the_press_tool_leans_away_from_the_wall_by_the_tilt_angle(self):
        for closing, direction in ((90., (1., 0.)), (0., (0., 1.)), (-90., (-1., 0.)), (0., (0.6, 0.8))):
            vertical = [math.remainder(closing - 180., 360.), 180., 0.]
            before = Rotation.from_euler("ZYZ", vertical, degrees=True)
            after = Rotation.from_euler("ZYZ", dep.tilt_away_from_wall(vertical, direction), degrees=True)
            z = after.apply([0., 0., 1.])
            self.assertAlmostEqual(dep.PRESS_TILT_DEG, math.degrees(math.acos(-z[2])), places=6)
            flange = -z[:2]  # the body above the fingertips
            self.assertAlmostEqual(1., float(flange @ direction) / float(np.linalg.norm(flange)), places=6)  # toward the drag
            self.assertTrue(np.allclose(before.apply([1., 0., 0.])[:2], after.apply([1., 0., 0.])[:2], atol=0.02))

    def test_the_lean_points_away_from_the_walls_seen_in_the_map(self):
        cases = [(box(60, 100, 3, 23), (0., 1.)),       # against y = 0
                 (box(3, 23, 30, 70), (1., 0.)),        # against x = 0
                 (box(137, 157, 30, 70), (-1., 0.)),    # against x = 160
                 (box(60, 100, 78, 98), (0., -1.)),     # against y = 100
                 (box(2, 42, 2, 22), (0.7071, 0.7071))]  # in the x = 0 / y = 0 corner: the diagonal
        for outline, expected in cases:
            occ = occupancy([outline], ["car_key"])
            away, walls = dep.away_from_walls(record(), occ, 0)
            self.assertIsNotNone(away, outline)
            self.assertTrue(np.allclose(away, expected, atol=1e-3), (outline, away, walls))
        free = occupancy([box(60, 100, 40, 60)], ["car_key"])
        self.assertEqual((None, ""), dep.away_from_walls(record(), free, 0))

    def test_the_lean_follows_the_wall_not_the_drag(self):
        # against the x = 0 wall but dragged along it (+Y): the body must still lean away from x = 0
        looks = [observation([box(3, 23, 30, 70)], ["lip_balm"]), observation([box(25, 45, 30, 70)], ["lip_balm"])]
        along = space.Slide(0, "lip_balm", (0., 1.), 20., (13., 50.), (13., 70.))
        with patch.object(space, "plan_best_slide", return_value=(along, "")):
            motion, vision, placed = self.run_item(looks, "lip_balm")
        tool = Rotation.from_euler("ZYZ", motion.press_slide.call_args.args[3], degrees=True)
        z = tool.apply([0., 0., 1.])
        self.assertLess(z[0], 0.)                 # body toward +X, away from the wall
        self.assertAlmostEqual(0., z[1], places=6)  # not toward the drag

    def test_press_direction_follows_the_nearest_wall(self):
        near_y = occupancy([box(60, 100, 3, 23)], ["car_key"])
        near_x = occupancy([box(3, 23, 30, 70)], ["car_key"])
        self.assertEqual(0., dep.press_closing_deg(near_y, 0, 10.))
        self.assertEqual(180., dep.press_closing_deg(near_y, 0, 170.))
        self.assertEqual(90., dep.press_closing_deg(near_x, 0, 80.))
        self.assertEqual(-90., dep.press_closing_deg(near_x, 0, -100.))

    def test_candy_can_makes_room_before_grasping(self):
        looks = [observation([box(60, 100, 3, 23)], ["candy_can"]),
                 observation([box(60, 100, 25, 45)], ["candy_can"])]
        motion, vision, _ = self.run_item(looks, "candy_can")
        motion.press_slide.assert_called_once()
        motion.grip_item.assert_called_once_with("candy_can")
        self.assertEqual(2, vision.observe_drawer.call_count)

    def _alternate_axes(self, label, outline, clear):
        """Axes alternate_grasp tries for `label` with `outline`; `clear(closing, plan_closing)` decides room."""
        occ = occupancy([outline], [label])
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        departure = dep.Departure(motion, Mock(), np.eye(4), {1: record()}, correction=-10.)
        departure.floor_offset[1] = -10.
        first = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., label=label, floor_offset=-10.)
        tried = []

        def clearance(occupancy, index, opening, closing, width, center=None):
            tried.append(closing)
            return None if clear(closing, first["closing"]) else "blocked"

        with patch.object(space, "grasp_clearance", side_effect=clearance):
            result = departure.alternate_grasp(1, occ, 0, first["closing"], first["axis_width"])
        return first, result, tried

    def test_elongated_items_do_not_try_the_long_axis(self):
        for label in ("candy_can", "car_key", "lip_balm"):
            off = lambda c, first: abs(math.remainder(c - first, 180.))
            first, result, tried = self._alternate_axes(label, box(40, 110, 30, 60), lambda c, f: off(c, f) > 45.)
            self.assertIsNone(result, label)
            self.assertTrue(tried)
            self.assertTrue(all(off(axis, first["closing"]) <= dep.SIDE_ALT_TOLERANCE_DEG for axis in tried))

    def test_candy_can_is_not_round_no_oblique_axis(self):
        # only oblique axes would have room: no alternate, so the caller presses and drags
        first, result, tried = self._alternate_axes(
            "candy_can", box(40, 110, 30, 60),
            lambda c, f: abs(math.remainder(c - f, 90.)) > dep.SIDE_ALT_TOLERANCE_DEG)
        self.assertIsNone(result)
        self.assertTrue(all(abs(math.remainder(c - first["closing"], 90.)) <= dep.SIDE_ALT_TOLERANCE_DEG + 0.5 for c in tried))

    def test_a_car_key_against_the_wall_is_shifted_then_scanned(self):
        looks = [observation([box(60, 100, 3, 23)], ["car_key"]),
                 observation([box(60, 100, 25, 45)], ["car_key"])]
        motion, vision, _ = self.run_item(looks, "car_key")
        motion.press_slide.assert_called_once()
        motion.grip_item.assert_called_once_with("car_key")
        self.assertEqual(2, vision.observe_drawer.call_count)

    def refine_says(self, *answers):
        """refine_pick answering in turn: None = room, text = no room for the fingers at the refined position."""
        answers, calls = list(answers), []

        def refine(departure, level, occupancy, index, plan):
            calls.append(plan["closing"])
            why = answers.pop(0) if answers else None
            return {**plan, "center": (plan["center"][0], plan["center"][1] + 3.)}, why
        return patch.object(dep.Departure, "refine_pick", refine), calls

    def test_no_room_at_the_close_look_tries_another_axis_before_pressing(self):
        # real run: room at the drawer-wide look, the close look (+3 mm, 50 -> 54 mm) put a finger on the wall,
        # and the item was given up. Now: another axis at the close look first.
        patcher, calls = self.refine_says("손가락 1이 서랍 벽(여유 2 mm)에 닿습니다", None)
        with patcher:
            motion, vision, _ = self.run_item([observation([box(60, 100, 30, 50)], ["candy_can"])], "candy_can")
        self.assertEqual(2, len(calls))
        self.assertGreater(abs(math.remainder(calls[1] - calls[0], 180.)), 1.)  # not the same axis again
        motion.press_slide.assert_not_called()
        motion.grip_item.assert_called_once_with("candy_can")

    def test_no_room_at_the_close_look_and_no_other_axis_presses_drags_and_looks_again(self):
        no_room = "손가락 1이 서랍 벽(여유 2 mm)에 닿습니다"
        looks = [observation([box(60, 100, 3, 23)], ["lip_balm"]), observation([box(60, 100, 25, 45)], ["lip_balm"])]
        with patch.object(dep.Departure, "alternate_grasp", return_value=None), patch.object(
                space, "grasp_clearance", side_effect=lambda *a, **k: None):  # the drawer-wide look always says room
            patcher, calls = self.refine_says(no_room, None)
            with patcher, patch.object(space, "plan_best_slide",
                                       return_value=(space.Slide(0, "lip_balm", (0., 1.), 10., (80., 13.), (80., 23.)), "")) as plan_slide:
                motion, vision, _ = self.run_item(looks, "lip_balm")
        motion.press_slide.assert_called_once()  # pressed and dragged instead of giving up
        self.assertEqual(2, vision.observe_drawer.call_count)  # looked again after the drag
        motion.grip_item.assert_called_once_with("lip_balm")
        room_width = plan_slide.call_args.args[4]
        self.assertGreater(room_width, 20. + 2. * 3. - 0.5)  # the drag makes room for the wider, shifted grasp

    def test_no_room_at_the_close_look_every_time_gives_up_after_the_drag_limit(self):
        looks = [observation([box(60, 100, 3, 23)], ["lip_balm"])] * (dep.MAX_SLIDES_PER_ITEM + 1)
        with patch.object(dep.Departure, "alternate_grasp", return_value=None), patch.object(
                space, "grasp_clearance", side_effect=lambda *a, **k: None):
            patcher, _ = self.refine_says(*["손가락 1이 서랍 벽에 닿습니다"] * (dep.MAX_SLIDES_PER_ITEM + 1))
            with patcher, patch.object(space, "plan_best_slide",
                                       return_value=(space.Slide(0, "lip_balm", (0., 1.), 10., (80., 13.), (80., 23.)), "")):
                with self.assertRaisesRegex(dep.ItemMotionError, "끌어도 손가락 자리가 없습니다"):
                    self.run_item(looks, "lip_balm")

    def test_failure_before_dragging_still_requires_the_operator_to_check(self):
        looks = [observation([box(60, 100, 3, 23)], ["lip_balm"])]
        with self.assertRaises(dep.ItemMotionError) as caught:
            self.run_item(looks, "lip_balm", slide_error=RuntimeError("도착 확인 실패"))
        self.assertEqual("UNKNOWN", caught.exception.outcome)

    def test_the_grasp_force_baseline_is_taken_at_the_pick_pose(self):
        # real run (1F): baseline taken 80 mm higher -> stopped at exactly 3 N with nothing touched
        motion = Mock()
        departure = dep.Departure(motion, None, None, {1: record()}, correction=0.)
        plan = {"pick": [80., 50., 10., 0., 180., 0.], "lower_pick": [80., 50., 0., 0., 180., 0.],
                "above": [80., 50., 100., 0., 180., 0.]}
        departure.lower_for_grasp(plan)
        calls = [c[0] for c in motion.mock_calls]
        self.assertEqual(["line", "calibrate_force", "guarded_line"], [c for c in calls if c in
                                                                        ("line", "calibrate_force", "guarded_line")])
        self.assertEqual(plan["pick"], motion.line.call_args.args[0])

    def test_extra_descent_retracts_if_it_hits_something(self):
        motion = Mock()
        motion.robot.tcp.return_value = ([80., 50., 5., 0., 180., 0.], 0)
        motion.guarded_line.side_effect = PushForceExceeded("contact")
        departure = dep.Departure(motion, None, None, {1: record()}, correction=0.)
        plan = {"pick": [80., 50., 10., 0., 180., 0.],
                "lower_pick": [80., 50., 0., 0., 180., 0.],
                "above": [80., 50., 100., 0., 180., 0.]}
        with patch("builtins.print"), self.assertRaisesRegex(RuntimeError, "추가 하강"):
            departure.lower_for_grasp(plan)
        self.assertEqual([call(plan["pick"], speed=25.), call(plan["above"])], motion.line.call_args_list)

    def test_an_item_not_seen_on_the_tray_afterwards_is_an_unknown_outcome(self):
        motion = Mock()
        motion.teaching, motion.place_gap_mm = TEACHING, -3.
        motion.pose_reachable = lambda pose: True
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        motion.guarded_line.side_effect = [PushForceExceeded("바닥에 닿음"), None]
        motion.robot.tcp.return_value = ([80., 50., 5., 0., 180., 0.], 0)
        vision = Mock()
        vision.observe_drawer.return_value = observation([box(60, 100, 40, 60)], ["car_key"])
        vision.scan_items.return_value = []
        departure = dep.Departure(motion, vision, np.eye(4), {1: record()}, correction=-10.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"), self.assertRaises(dep.ItemMotionError) as caught:
            departure.return_item(1, "car_key")
        self.assertEqual("UNKNOWN", caught.exception.outcome)


class FloorProbeTests(NoRefine, unittest.TestCase):
    def departure(self, below_mm=5., *, no_contact=False, busy=False):
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        motion.soft_grip = False
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        if no_contact:
            motion.guarded_line.side_effect = lambda target, *, speed, monitor: None
        else:
            motion.guarded_line.side_effect = touch_floor(motion, below_mm)
        boxes = [box(5, 155, 5, 95)] if busy else [box(20, 50, 40, 60)]
        occ = occupancy(boxes, ["car_key"])
        return dep.Departure(motion, Mock(), np.eye(4), {1: record()}, correction=-10.), motion, occ

    def test_the_offset_is_where_the_fingertips_touched_minus_the_camera_floor(self):
        departure, motion, occ = self.departure(5.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"):
            offset = departure.probe_floor(1, occ)
        self.assertAlmostEqual(-5., offset)
        self.assertEqual({1: offset}, departure.floor_offset)
        target = motion.guarded_line.call_args.args[0]
        self.assertAlmostEqual(10. - dep.FLOOR_PROBE_DOWN_MM, target[2])  # looks that far below the camera estimate
        self.assertAlmostEqual(lab.PRESS_SPEED_MM_S, motion.guarded_line.call_args.kwargs["speed"])
        self.assertAlmostEqual(dep.FLOOR_PROBE_FORCE_N, motion.guarded_line.call_args.kwargs["monitor"].limit_z)
        self.assertEqual(str(lab.RG2_IDLE_OPENING), motion.robot.gripper.call_args.args[0])

    def test_the_probe_spot_is_free_floor_away_from_every_item(self):
        departure, motion, occ = self.departure(5.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"):
            departure.probe_floor(1, occ)
        x, y = motion.guarded_line.call_args.args[0][:2]
        gap = math.hypot(max(abs(x - 35.) - 15., 0.), max(abs(y - 50.) - 10., 0.))  # distance to the item's box
        self.assertGreater(gap, dep.FLOOR_PROBE_FREE_RADIUS_MM - 8.)

    def test_no_contact_within_reach_stops_before_any_pick(self):
        departure, motion, occ = self.departure(no_contact=True)
        with patch("builtins.print"), patch.object(dep.time, "sleep"), self.assertRaises(dep.ItemMotionError) as caught:
            departure.probe_floor(1, occ)
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)
        self.assertEqual({}, departure.floor_offset)

    def test_an_implausible_floor_difference_is_refused(self):
        departure, motion, occ = self.departure(30.)  # 30 mm below: not the floor, something else
        with patch("builtins.print"), patch.object(dep.time, "sleep"), self.assertRaises(dep.ItemMotionError):
            departure.probe_floor(1, occ)
        departure, motion, occ = self.departure(-12.)  # contact 12 mm ABOVE the estimate: something lies there
        with patch("builtins.print"), patch.object(dep.time, "sleep"), self.assertRaises(dep.ItemMotionError):
            departure.probe_floor(1, occ)

    def test_a_drawer_with_no_free_spot_is_not_probed(self):
        departure, motion, occ = self.departure(busy=True)
        with patch("builtins.print"), self.assertRaises(dep.ItemMotionError) as caught:
            departure.probe_floor(1, occ)
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)
        motion.guarded_line.assert_not_called()

    def test_a_lower_floor_moves_the_bottom_and_the_pick_but_not_the_measured_top(self):
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"])
        camera = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10.)
        touched = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., floor_offset=-5.)
        self.assertAlmostEqual(camera["top"], touched["top"])  # the depth camera measures the item's top directly
        self.assertAlmostEqual(camera["bottom"] - 5., touched["bottom"])
        self.assertLess(touched["pick"][2], camera["pick"][2])
        # the fingertips go to the same small clearance above the (real) floor as at check-in
        self.assertAlmostEqual(lab.ITEM_TABLE_CLEARANCE_MM, touched["pick"][2] - touched["bottom"], delta=0.6)

    def test_the_item_is_picked_lower_after_the_probe_and_the_probe_happens_once_per_drawer(self):
        patcher = patch.object(dep, "PROBE_FLOOR", True)
        patcher.start()
        self.addCleanup(patcher.stop)
        motion = Mock()
        motion.teaching, motion.place_gap_mm = TEACHING, -3.
        motion.pose_reachable = lambda pose: True
        motion.soft_grip = False
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        def guard(target, *, speed, monitor):
            if motion.guarded_line.call_count == 1:
                touch_floor(motion, 6.)(target, speed=speed, monitor=monitor)
        motion.guarded_line.side_effect = guard
        placed = {}
        motion.lower_to_place.side_effect = lambda target: placed.update(xy=target[:2])
        vision = Mock()
        vision.observe_drawer.side_effect = lambda *a: observation([box(60, 100, 40, 60)], ["car_key"])
        vision.scan_items.side_effect = lambda *a, **kw: ([ItemDetection("car_key", (*placed["xy"], 20.), 20., 0., ())] if placed else [])
        departure = dep.Departure(motion, vision, np.eye(4), {1: record()}, correction=-10.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"):
            departure.return_item(1, "car_key")
            first = next(c.args[0] for c in motion.line.call_args_list if c.kwargs.get("speed") == 25.)
            departure.return_item(1, "car_key")
        self.assertEqual(3, motion.guarded_line.call_count)  # one floor probe, two guarded grasps
        plain = dep.drawer_pick(record(), occupancy([box(60, 100, 40, 60)], ["car_key"]).objects[0], TEACHING, -10.)
        self.assertAlmostEqual(plain["pick"][2] - 6., first[2], delta=0.6)


class FloorOffsetDefaultTests(NoRefine, unittest.TestCase):
    def test_by_default_the_pick_is_10_mm_lower_without_touching_the_floor(self):
        self.assertEqual(-10., dep.DRAWER_FLOOR_OFFSET_MM)
        self.assertFalse(dep.PROBE_FLOOR)
        motion = Mock()
        motion.teaching, motion.place_gap_mm = TEACHING, -3.
        motion.pose_reachable = lambda pose: True
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        placed = {}
        motion.lower_to_place.side_effect = lambda target: placed.update(xy=target[:2])
        vision = Mock()
        vision.observe_drawer.return_value = observation([box(60, 100, 40, 60)], ["car_key"])
        vision.scan_items.side_effect = lambda *a, **kw: ([ItemDetection("car_key", (*placed["xy"], 20.), 20., 0., ())] if placed else [])
        departure = dep.Departure(motion, vision, np.eye(4), {1: record()}, correction=-10.)
        with patch("builtins.print"), patch.object(dep.time, "sleep"):
            departure.return_item(1, "car_key")
        motion.guarded_line.assert_called_once()  # the guarded grasp, with no separate floor probe
        pick = next(c.args[0] for c in motion.line.call_args_list if c.kwargs.get("speed") == 25.)
        plain = dep.drawer_pick(record(), occupancy([box(60, 100, 40, 60)], ["car_key"]).objects[0], TEACHING, -10.)
        self.assertAlmostEqual(plain["pick"][2] - 10., pick[2], delta=0.6)
        self.assertAlmostEqual(pick[2] - 10., motion.guarded_line.call_args.args[0][2])
        self.assertAlmostEqual(10. - 10. + 6., pick[2] - 0., delta=7.)  # about 6 mm above the real floor (z = 0)


class PressDescentTests(unittest.TestCase):
    def setUp(self):
        self.activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.robot = self.activity.robot
        motion.robot.tcp.return_value = ([80., 13., 150., 0., 180., 0.], 0)
        motion.line, motion.joint = self.activity.line, self.activity.joint
        motion.guarded_line, motion.calibrate_force = self.activity.guarded, self.activity.calibrate
        motion.pose_reachable = lambda pose: True
        motion.soft_grip = False
        self.motion = motion
        self.slide = space.Slide(0, "car_key", (0., 1.), 20., (80., 13.), (80., 33.))

    def test_a_controller_stop_during_descent_never_starts_dragging(self):
        from lab_push_force import MoveStoppedShort
        contact = [80., 13., 4.3, 0., 180., 0.]
        self.activity.guarded.side_effect = [MoveStoppedShort("도착 확인 실패"), None, None]
        self.activity.robot.tcp.side_effect = [([80., 13., 150., 0., 180., 0.], 0), (contact, 0), (contact, 0),
                                               ([80., 33., 4.3, 0., 180., 0.], 0)]
        self.activity.robot.require_standby.side_effect = RuntimeError("로봇 보호 정지")
        with patch("builtins.print"), self.assertRaisesRegex(RuntimeError, "자동 닫기 보류"):
            self.motion.press_slide(record(), self.slide, 20., [0., 180., 0.])
        self.activity.guarded.assert_called_once()
        self.activity.line.assert_not_called()

    def test_unexpected_descent_failure_leaves_the_arm_where_it_stopped(self):
        self.activity.guarded.side_effect = RuntimeError("외력 감시 이동이 제시간에 끝나지 않아 정지했습니다.")
        self.activity.robot.require_standby.side_effect = RuntimeError("로봇 보호 정지")
        with patch("builtins.print"), self.assertRaises(RuntimeError):
            self.motion.press_slide(record(), self.slide, 20., [0., 180., 0.])
        self.activity.line.assert_not_called()

    def test_guarded_line_reports_a_stop_short_distinctly(self):
        from types import SimpleNamespace
        from lab_push_force import ForceMonitor, MoveStoppedShort
        motion = object.__new__(lab.LabMotion)
        robot = Mock()
        states = __import__("itertools").chain([2, 2], __import__("itertools").repeat(1))
        robot.request.side_effect = lambda key, **f: (SimpleNamespace(tool_force=[0., 0., 0., 0., 0., 0.]) if key == "tool_force"
                                                      else SimpleNamespace(robot_state=next(states)) if key == "state"
                                                      else SimpleNamespace(success=True))
        robot.tcp.return_value = ([80., 13., 4.3, 0., 180., 0.], 0)  # stopped 15 mm above the target
        robot.check_segments.return_value = True
        robot.client = {"tool_force": (Mock(), Mock())}
        motion.robot = robot
        mod = {"track_card_v2": SimpleNamespace(ACCELERATION=(70., 20.), ROTATION_SPEED=20.),
               "track_card_v4": SimpleNamespace(MOVING=2, QUICK_STOP=1,
                                                verify_move_arrival=Mock(side_effect=RuntimeError("도착 확인 실패")))}
        monitor = ForceMonitor(10.)
        monitor.calibrate([[0., 0., 0.]] * 4)
        with patch.dict(sys.modules, mod), patch.object(lab.time, "sleep"), \
                patch.object(lab, "GUARDED_STALL_SECONDS", 0.05), self.assertRaises(MoveStoppedShort):
            motion.guarded_line([80., 13., -11., 0., 180., 0.], speed=5., monitor=monitor)


class FingerNoiseToleranceTests(unittest.TestCase):
    def test_a_one_cell_speck_in_the_clearance_zone_does_not_block_the_grasp(self):
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"])
        width, axis, _ = space.object_grasp(occ.objects[0])
        pad = space.finger_polygons(width + 22., axis, width)[1] + occ.objects[0].center
        centre = pad.mean(axis=0)
        col, row = np.round(occ.grid.to_px(centre + [0., 0.])).astype(int)
        occ.occupied[row, col] = True  # a single noisy cell right inside the pad's zone
        self.assertIsNone(space.grasp_clearance(occ, 0, width + 22., axis, width))

    def test_a_real_neighbour_still_blocks(self):
        occ = occupancy([box(60, 100, 40, 60), box(60, 100, 70, 95)], ["car_key", "lip_balm"])
        width, axis, _ = space.object_grasp(occ.objects[0])
        self.assertIsNotNone(space.grasp_clearance(occ, 0, width + 22., axis, width))


class ResetToolTests(unittest.TestCase):
    def test_it_corrects_an_item_clears_the_marker_and_keeps_a_backup(self):
        import lab_departure_reset as reset
        from lockerbot_storage import Storage
        with tempfile.TemporaryDirectory() as folder:
            db = Path(folder) / "lab.sqlite3"
            storage = Storage(db)
            storage.initialize()
            storage.register_user("jihwan", "유지환")
            storage.register_item("car_key", "jihwan", "car_key", "BELONGING")
            storage.initialize_departure()
            storage.set_departure_pending("t1", "jihwan", "반환 중")
            with patch("builtins.print"):
                reset.main(["--db", str(db), "--user", "jihwan", "--item", "car_key", "--location", "drawer:main:level:1"])
            row = storage.list_items("jihwan")[0]
            self.assertEqual(("STORED", "drawer:main:level:1"), (row["status"], row["location"]))
            storage.require_no_pending_departure()
            self.assertEqual(1, len(list(Path(folder).glob("lab.sqlite3.bak-*"))))

    def test_it_refuses_an_unknown_item_or_a_missing_location(self):
        import lab_departure_reset as reset
        with self.assertRaises(SystemExit), patch("sys.stderr"):
            reset.main(["--user", "jihwan", "--item", "car_key"])


class GraspPlacementTests(unittest.TestCase):
    def pick(self, outline_box, label="car_key", **kwargs):
        occ = occupancy([outline_box], [label])
        return dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., label=label, **kwargs), occ

    def test_the_fingers_are_centred_on_the_middle_of_the_extent_along_the_closing_axis(self):
        # an asymmetric item: a 40 x 20 mm body with a 14 x 12 mm head on one end (a key)
        body = np.array([[60., 40.], [100., 40.], [100., 60.], [60., 60.]])
        head = np.array([[100., 44.], [114., 44.], [114., 56.], [100., 56.]])
        outline = np.vstack([body, head])
        occ = occupancy([box(60, 114, 40, 60)], ["car_key"])
        obj = occ.objects[0]
        obj.polygon = outline[[0, 1, 5, 6, 2, 3]] if False else np.array([[60., 40.], [100., 40.], [100., 44.], [114., 44.],
                                                                          [114., 56.], [100., 56.], [100., 60.], [60., 60.]])
        obj.center = obj.polygon.mean(axis=0)  # the area centre lies toward the body
        plan = dep.drawer_pick(record(), obj, TEACHING, -10., label="car_key", closing_deg=0.)  # fingers close along X
        extent_mid_x = (60. + 114.) / 2.
        self.assertAlmostEqual(extent_mid_x, plan["center"][0], delta=0.6)
        self.assertGreater(abs(obj.center[0] - extent_mid_x), 2.)  # so the old (area centre) pick was off by this much
        left = plan["center"][0] - plan["width"] / 2. - 60.
        right = 114. - (plan["center"][0] + plan["width"] / 2.)
        self.assertAlmostEqual(left, right, delta=0.6)  # the same gap on both sides

    def test_the_grip_width_is_the_real_extent_along_the_closing_axis(self):
        plan, occ = self.pick(box(60, 100, 40, 60))
        self.assertGreaterEqual(plan["width"], 19.)
        self.assertAlmostEqual((plan["opening"] / 10. - plan["width"]) / 2., 11., delta=0.2)  # the margin is split evenly

    def test_a_square_item_opens_for_the_widest_extent_within_the_axis_tolerance(self):
        # 54 x 54 mm earphone case: its side direction may be off by up to 15 deg, so the fingers open for 54(cos15 + sin15)
        plan, _ = self.pick(box(60, 114, 20, 74), label="ear_phone_case")
        worst = 54. * (math.cos(math.radians(15.)) + math.sin(math.radians(15.)))
        self.assertAlmostEqual(worst, plan["width"], delta=1.5)
        self.assertAlmostEqual(plan["opening"] / 10., plan["width"] + lab.ITEM_OPENING_MARGIN_MM, delta=0.1)

    def test_an_elongated_item_keeps_its_plain_width(self):
        plan, _ = self.pick(box(60, 100, 40, 60), label="car_key")
        self.assertEqual(plan["axis_width"], plan["width"])  # no axis tolerance: the short side is well defined
        self.assertLess(plan["width"], 25.)

    def test_a_square_item_read_fifteen_degrees_off_still_leaves_finger_room(self):
        # the case really lies square to the walls, but the outline was read 15 deg rotated (real 2F run: 20 deg)
        plan, _ = self.pick(box(60, 114, 20, 74), label="ear_phone_case")
        real = box(60, 114, 20, 74) - [87., 47.]
        for error in (-15., 15.):
            radians = math.radians(plan["closing"] + error)
            projected = real @ [math.cos(radians), math.sin(radians)]
            gap = (plan["opening"] / 10. - (projected.max() - projected.min())) / 2.
            self.assertGreaterEqual(gap, lab.ITEM_OPENING_MARGIN_MM / 2. - 1.5)

    def test_the_lateral_shift_constant_moves_the_pick_along_the_closing_direction(self):
        base, _ = self.pick(box(60, 100, 40, 60))
        with patch.object(dep, "GRASP_LATERAL_SHIFT_MM", 3.):
            shifted, _ = self.pick(box(60, 100, 40, 60))
        step = np.array(shifted["center"]) - np.array(base["center"])
        self.assertAlmostEqual(3., float(np.hypot(*step)), delta=0.01)
        radians = math.radians(base["closing"])
        self.assertAlmostEqual(3., float(step @ [math.cos(radians), math.sin(radians)]), delta=0.01)

    def test_a_square_ish_item_blocked_on_one_side_is_taken_across_the_other_axis_without_pressing(self):
        # earphone case 46 x 56 mm, its short side (X) against the left wall, the long side (Y) has room on both sides
        deep = np.array([[0., 0., 10.], [160., 0., 10.], [160., 200., 10.], [0., 200., 10.]])
        floor = space.floor_record(1, deep, [[1, 1]] * 4, [0.] * 6, [1., 2., 3., 4., 5., 6.], [0.] * 6, (848, 480), "x")
        floor["observe_joints"] = [1., 2., 3., 4., 5., 6.]
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 205, 1.5))
        points = np.vstack([np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.))), slab(8, 54, 70, 126, 25.)])
        outline = box(8, 54, 70, 126)
        occ = space.build_occupancy(floor, space.DrawerObservation(points, [outline], 0, 0, ["ear_phone_case"]), unknown_blocks=False)
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        departure = dep.Departure(motion, Mock(), np.eye(4), {1: floor}, correction=-10.)
        departure.floor_offset[1] = -10.
        first = dep.drawer_pick(floor, occ.objects[0], TEACHING, -10., label="ear_phone_case", floor_offset=-10.)
        self.assertIsNotNone(space.grasp_clearance(occ, 0, first["opening"] / 10., first["closing"], first["width"],
                                                   center=first["center"]))  # blocked across the short side
        alternate = departure.alternate_grasp(1, occ, 0, first["closing"], first["axis_width"])
        self.assertIsNotNone(alternate)
        self.assertGreater(alternate["width"], first["width"])  # across the longer side instead
        self.assertLessEqual(abs(math.remainder(alternate["closing"] - first["closing"], 90.)), dep.SIDE_ALT_TOLERANCE_DEG)
        self.assertLessEqual(alternate["width"], first["width"] * dep.ALT_GRASP_WIDTH_FACTOR)
        self.assertIsNone(space.grasp_clearance(occ, 0, alternate["opening"] / 10., alternate["closing"],
                                                alternate["width"], center=alternate["center"]))

    def test_a_square_item_is_never_taken_across_its_diagonal(self):
        # real run: the earphone case blocked at 0 deg (wall) was taken at 45 deg (width 61 mm < 46 x 1.4) and the
        # fingers came down on its rounded corner. Only the sides may be tried; with both blocked, no alternate.
        occ = occupancy([box(40, 60, 86, 116)], ["ear_phone_case"])
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        departure = dep.Departure(motion, Mock(), np.eye(4), {1: record()}, correction=-10.)
        departure.floor_offset[1] = -10.
        plan = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., label="ear_phone_case", floor_offset=-10.)
        tried = []

        def clearance(occupancy, index, opening, closing, width, center=None):
            tried.append(closing)
            near_side = abs(math.remainder(closing - plan["closing"], 90.)) <= dep.SIDE_ALT_TOLERANCE_DEG
            return "blocked" if near_side else None  # only the diagonals would have room

        with patch.object(space, "grasp_clearance", side_effect=clearance):
            self.assertIsNone(departure.alternate_grasp(1, occ, 0, plan["closing"], plan["axis_width"]))
        self.assertTrue(tried)
        self.assertTrue(all(abs(math.remainder(c - plan["closing"], 90.)) <= dep.SIDE_ALT_TOLERANCE_DEG + 0.5
                            for c in tried))

    def test_a_long_thin_item_is_never_taken_across_its_length(self):
        occ = occupancy([box(8, 80, 40, 60)], ["lip_balm"])  # 72 x 20 mm against the wall: only the short axis is sensible
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        departure = dep.Departure(motion, Mock(), np.eye(4), {1: record()}, correction=-10.)
        departure.floor_offset[1] = -10.
        plan = dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., label="lip_balm", floor_offset=-10.)
        alternate = departure.alternate_grasp(1, occ, 0, plan["closing"], plan["axis_width"])
        if alternate is not None:
            self.assertLessEqual(alternate["width"], plan["width"] * dep.ALT_GRASP_WIDTH_FACTOR)


if __name__ == "__main__":
    unittest.main()


class RefinePickTests(unittest.TestCase):
    def departure(self, detections):
        motion = Mock()
        motion.teaching = TEACHING
        motion.pose_reachable = lambda pose: True
        motion.robot.tcp.return_value = ([80., 50., 200., 0., 180., 0.], 0)
        motion.robot.flange.return_value = [80., 50., 300., 0., 180., 0.]
        motion.robot.request.return_value = SimpleNamespace(pos=[0.] * 6)
        vision = Mock()
        vision.scan_items.return_value = detections
        floor = {**record(), "observe_tcp": [80., 50., 200., 0., 180., 0.]}
        departure = dep.Departure(motion, vision, np.eye(4), {1: floor}, correction=-10.)
        departure.floor_offset[1] = -10.
        occ = occupancy([box(60, 100, 40, 60)], ["car_key"])
        plan = dep.drawer_pick(floor, occ.objects[0], TEACHING, -10., label="car_key", floor_offset=-10.)
        return departure, occ, plan

    def footprint(self, x0, x1, y0, y1, cx, cy):
        return tuple(map(tuple, box(x0, x1, y0, y1) - [cx, cy]))

    def run_refine(self, detections):
        departure, occ, plan = self.departure(detections)
        with patch("builtins.print"), patch.object(dep.time, "sleep"), patch.object(lab.time, "sleep"):
            refined, why = departure.refine_pick(1, occ, 0, plan)
            self.assertIsNone(why)
            return refined, plan, departure

    def test_the_close_look_moves_the_pick_to_where_the_item_scan_sees_it(self):
        seen = ItemDetection("car_key", (77., 50., 20.), 20., 90., self.footprint(57, 97, 40, 60, 77., 50.))
        refined, plan, departure = self.run_refine([seen])
        self.assertAlmostEqual(77., refined["center"][0], delta=1.)
        self.assertAlmostEqual(plan["closing"], refined["closing"], delta=1e-6)  # the grasp axis is kept
        departure.motion.robot.move_camera_view.assert_not_called()  # scanned from the drawer observation pose
        departure.motion.joint.assert_not_called()
        departure.vision.scan_items.assert_called()

    def test_refine_pick_preserves_alternate_short_side_offset_and_rejects_long_axis(self):
        occ = occupancy([box(55, 95, 40, 60)], ["lip_balm"])
        seen = ItemDetection("lip_balm", (75., 50., 20.), 20., 90., self.footprint(55, 95, 40, 60, 75., 50.))
        motion = Mock()
        motion.teaching = TEACHING
        vision = Mock()
        vision.scan_items.return_value = [seen]
        departure = dep.Departure(motion, vision, np.eye(4), {1: record()}, correction=-10.)
        departure.floor_offset[1] = -10.
        alt_short = {**dep.drawer_pick(record(), occ.objects[0], TEACHING, -10., label="lip_balm",
                                       floor_offset=-10., closing_deg=85.), "keep_axis": True}
        with patch("builtins.print"):
            refined_ok, _ = departure.refine_pick(1, occ, 0, alt_short)
        self.assertAlmostEqual(85., refined_ok["closing"] % 180., delta=1e-6)
        wrong_long = {**alt_short, "closing": 0., "keep_axis": True}
        with patch("builtins.print"):
            refined_fix, why = departure.refine_pick(1, occ, 0, wrong_long)
        self.assertIsNotNone(why)
        self.assertAlmostEqual(90., refined_fix["closing"] % 180., delta=1e-6)

    def test_a_far_or_missing_item_is_not_picked(self):
        far = ItemDetection("car_key", (60., 50., 20.), 20., 90., self.footprint(40, 80, 40, 60, 60., 50.))
        with self.assertRaises(dep.ItemMotionError) as caught:
            self.run_refine([far])  # 20 mm from the drawer-wide estimate
        self.assertEqual("FAILED_UNCHANGED", caught.exception.outcome)
        with self.assertRaises(dep.ItemMotionError):
            self.run_refine([])



class WallMergeTests(unittest.TestCase):
    def test_a_real_lip_balm_against_the_back_wall_keeps_its_own_outline_and_can_be_dragged(self):
        import json
        data = np.load(Path(__file__).with_name("data_lip_balm_against_wall_1F.npz"))
        floor = json.loads(str(data["floor"]))
        observation = space.DrawerObservation(data["points"].astype(float), [data["polygon"]], 0, 0, ["lip_balm"])
        occ = space.build_occupancy(floor, observation, unknown_blocks=False)
        outline = np.asarray(occ.objects[0].polygon)
        self.assertLess(np.ptp(outline[:, 0]), 85.)  # 72 mm lip balm, not 108 mm with the wall
        width, axis, _ = space.object_grasp(occ.objects[0])
        self.assertLess(width, 25.)
        slide, why = space.plan_center_slide(occ, 0, width + 22., axis, width)
        self.assertIsNotNone(slide, why)
        self.assertLess(slide.direction[1], 0.)  # away from the wall


    def test_a_real_lip_balm_jammed_against_a_slanted_wall_is_dragged_away_not_stopped_at_0_mm(self):
        # real run (2F): the outline reached past the slightly slanted +Y wall. Counting every newly covered cell of the
        # wall band stopped the drag at 0 mm (one 2 mm cell at its end) although it moved AWAY from the wall.
        import json
        data = np.load(Path(__file__).with_name("data_lip_balm_against_slanted_wall_2F.npz"), allow_pickle=True)
        floor = json.loads(str(data["floor"]))
        observation = space.DrawerObservation(data["points"].astype(float), [np.asarray(p, float) for p in data["polygons"]],
                                              0, 0, list(data["labels"]))
        occ = space.build_occupancy(floor, observation, unknown_blocks=False)
        index = dep.find_object(occ, "lip_balm")
        plan = dep.drawer_pick(floor, occ.objects[index], TEACHING, -10., label="lip_balm", floor_offset=-10.)
        self.assertIsNotNone(space.grasp_clearance(occ, index, plan["opening"] / 10., plan["closing"], plan["width"]))
        slide, why = space.plan_center_slide(occ, index, plan["opening"] / 10., plan["closing"], plan["width"])
        self.assertIsNotNone(slide, why)
        self.assertLess(slide.direction[1], -0.9)  # away from the +Y wall
        self.assertEqual(180., abs(dep.press_closing_deg(occ, index, plan["closing"])))  # fingers along that wall

    def test_the_best_drag_goes_where_the_fingers_get_the_most_room_not_just_enough(self):
        # real 2F data: the lip balm against the +Y wall, the earphone case beside it. The old planner dragged 28 mm
        # straight off the wall (room just reached); the best one finds the roomiest place reachable in a straight line.
        import json
        data = np.load(Path(__file__).with_name("data_lip_balm_against_slanted_wall_2F.npz"), allow_pickle=True)
        floor = json.loads(str(data["floor"]))
        observation = space.DrawerObservation(data["points"].astype(float), [np.asarray(p, float) for p in data["polygons"]],
                                              0, 0, list(data["labels"]))
        occ = space.build_occupancy(floor, observation, unknown_blocks=False)
        index = dep.find_object(occ, "lip_balm")
        plan = dep.drawer_pick(floor, occ.objects[index], TEACHING, -10., label="lip_balm", floor_offset=-10.)
        args = (occ, index, plan["opening"] / 10., plan["closing"], plan["width"])
        old, _ = space.plan_center_slide(*args)
        best, why = space.plan_best_slide(*args)
        self.assertGreater(best.distance_mm, old.distance_mm)  # not stopped where the room just appears
        self.assertIsNotNone(best, why)
        end = np.asarray(best.end_xy)
        moved = occ.moved(index, end - np.asarray(best.start_xy))
        moved.objects[index].center = end
        self.assertIsNone(space.grasp_clearance(moved, index, *args[2:], center=end))  # the fingers fit there
        self.assertGreater(best.room_mm, 10.)  # comfortably, not just barely
        self.assertLess(best.direction[1], 0.)  # away from the +Y wall
        earphone = occ.objects[dep.find_object(occ, "ear_phone_case")].polygon
        for d in np.arange(0., best.distance_mm, 2.):  # the straight drag never runs into the earphone case
            path = occ.grid.fill(occ.objects[index].polygon + np.asarray(best.direction) * d) > 0
            self.assertFalse((path & (occ.grid.fill(earphone) > 0)).any())

    def test_the_best_drag_skips_targets_the_robot_cannot_reach(self):
        occ = occupancy([box(60, 100, 3, 23)], ["lip_balm"])
        width, axis, _ = space.object_grasp(occ.objects[0])
        best, _ = space.plan_best_slide(occ, 0, width + 22., axis, width)
        vetoed = []
        second, _ = space.plan_best_slide(occ, 0, width + 22., axis, width,
                                          accept=lambda slide: vetoed.append(slide.end_xy) or len(vetoed) > 1)
        self.assertEqual(best.end_xy, vetoed[0])  # the best one was asked first, refused
        self.assertNotEqual(best.end_xy, second.end_xy)

    def test_with_nowhere_to_go_the_best_drag_says_so(self):
        occ = occupancy([box(8, 150, 3, 23), box(8, 150, 30, 97)], ["lip_balm", "car_key"])  # boxed in by the key
        width, axis, _ = space.object_grasp(occ.objects[0])
        slide, why = space.plan_best_slide(occ, 0, width + 22., axis, width)
        self.assertIsNone(slide)
        self.assertTrue(why)

    def test_a_drag_into_a_wall_is_still_not_planned(self):
        occ = occupancy([box(60, 100, 10, 30)], ["car_key"])  # 10 mm from the y = 0 wall
        obj = occ.objects[0]
        with patch.object(space, "drawer_center_mm", return_value=np.array([80., -40.])):  # "middle" behind the wall
            slide, why = space.plan_center_slide(occ, 0, 40., 90., 20.)
        self.assertIsNone(slide)
        self.assertIn("막힘", why)


class PerUserItemTests(unittest.TestCase):
    def test_two_members_can_each_store_a_car_key(self):
        from lockerbot_storage import Storage
        with tempfile.TemporaryDirectory() as folder:
            db = Path(folder) / "lab.sqlite3"
            for user in ("jihwan", "soeun"):
                storage = lab.open_storage(db, user, user)
                lab.record_store(storage, user, "car_key", "BELONGING", "drawer:main:level:1")
            storage = Storage(db)
            for user in ("jihwan", "soeun"):
                (row,) = storage.list_items(user)
                self.assertEqual((f"{user}_car_key", "car_key", "STORED"), (row["item_id"], row["name"], row["status"]))
