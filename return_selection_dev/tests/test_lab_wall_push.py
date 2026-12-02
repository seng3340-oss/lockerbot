"""Wall push: planner (when and how far), tool lean, execution order and the re-observe loop. No robot."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
import unittest.mock
from unittest.mock import Mock, call, patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_drawer_space as space
import lab_entry as lab
from lab_entry_vision import ItemDetection

QUAD = np.array([[0., 0., 10.], [160., 0., 10.], [160., 100., 10.], [0., 100., 10.]])


def record():
    return space.floor_record(1, QUAD, [[1, 1]] * 4, [0.] * 6, [1., 2., 3., 4., 5., 6.], [0.] * 6, (848, 480), "x")


def floor_points(extra=()):
    xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
    points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
    return np.vstack((points, *extra)) if extra else points


def slab(x0, x1, y0, y1, height=24.):
    return np.array([[x, y, 10. + height] for x in np.arange(x0, x1, 1.5) for y in np.arange(y0, y1, 1.5)])


def box(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)


def occupancy(labels=("car_key",), polygons=None):
    polygons = polygons or [box(60, 100, 35, 65)]
    points = floor_points(extra=[slab(p[0][0], p[1][0], p[0][1], p[2][1]) for p in polygons])
    return space.build_occupancy(record(), space.DrawerObservation(points, polygons, 0, 0, list(labels)))


BIG = space.ItemShape("big", np.array([[-45, -20], [45, -20], [45, 20], [-45, 20.]]), 50., 90., 40.)


class PushPlannerTests(unittest.TestCase):
    def test_objects_keep_their_class_and_measured_height(self):
        occ = occupancy()
        self.assertEqual(["car_key"], [o.label for o in occ.objects])
        self.assertAlmostEqual(24., occ.objects[0].height_mm, delta=2.)

    def test_a_push_is_only_planned_when_the_new_item_does_not_fit_without_it(self):
        occ = occupancy()
        self.assertIsNone(space.plan_slot(occ, BIG)[0])
        pushes, placement, reason = space.plan_with_push(occ, BIG, pushable_labels={"car_key"})
        self.assertIsNotNone(placement, reason)
        self.assertEqual(1, len(pushes))
        small = space.ItemShape("small", np.array([[-10, -10], [10, -10], [10, 10], [-10, 10.]]), 30., 90., 20.)
        pushes, placement, _ = space.plan_with_push(occupancy(), small, pushable_labels={"car_key"})
        self.assertEqual([], pushes)  # fits as is: nothing is touched
        self.assertIsNotNone(placement)

    def test_the_push_moves_the_item_straight_toward_a_wall_and_never_beyond_the_margin(self):
        pushes, placement, _ = space.plan_with_push(occupancy(), BIG, pushable_labels={"car_key"})
        push = pushes[0]
        self.assertIn(push.direction, space.PUSH_DIRECTIONS)
        self.assertLessEqual(push.distance_mm, space.PUSH_MAX_MM)
        moved = occupancy().objects[0].polygon + np.asarray(push.direction) * push.distance_mm
        self.assertTrue(np.all(moved > space.WALL_MARGIN_MM - 1e-6) and moved[:, 0].max() < 160. - space.WALL_MARGIN_MM + 1e-6)
        # the tip starts behind the rear face of the item and travels exactly the push distance
        start, end = np.array(push.start_xy), np.array(push.end_xy)
        self.assertAlmostEqual(push.distance_mm, float(np.linalg.norm(end - start)), places=6)
        self.assertGreater(float((np.array(push.contact_xy) - start) @ np.asarray(push.direction)), 0.)

    def test_the_new_item_really_fits_in_the_space_the_push_frees(self):
        pushes, placement, _ = space.plan_with_push(occupancy(), BIG, pushable_labels={"car_key"})
        trial = occupancy().moved(0, np.asarray(pushes[0].direction) * pushes[0].distance_mm)
        gap = max(placement.polygon[:, 0].min() - trial.objects[0].polygon[:, 0].max(),
                  trial.objects[0].polygon[:, 0].min() - placement.polygon[:, 0].max())
        self.assertGreaterEqual(gap, space.ITEM_CLEARANCE_MM - 2.1)

    def test_round_or_unlisted_items_are_never_pushed(self):
        pushes, placement, reason = space.plan_with_push(occupancy(labels=("candy_can",)), BIG, pushable_labels={"car_key"})
        self.assertIsNone(placement)
        self.assertEqual([], pushes)
        self.assertIn("밀", reason)

    def test_no_push_when_even_after_pushing_the_free_area_is_too_small(self):
        huge = space.ItemShape("huge", np.array([[-75, -45], [75, -45], [75, 45], [-75, 45.]]), 40., 90., 90.)
        pushes, placement, reason = space.plan_with_push(occupancy(), huge, pushable_labels={"car_key"})
        self.assertIsNone(placement)
        self.assertIn("면적", reason)

    def test_an_item_already_at_the_wall_or_boxed_in_cannot_be_pushed_that_way(self):
        occ = occupancy(polygons=[box(6, 46, 35, 65)])
        self.assertIsNone(space.plan_push(occ, 0, (-1., 0.)))  # already touching the wall margin
        self.assertIsNone(space.plan_push(occ, 0, (1., 0.)))  # away from the wall: no room for the pusher behind it

    def test_the_pusher_body_must_have_room_behind_the_item(self):
        # the tip block trails 35 mm behind the contact point: with the item 20 mm from the back wall there is no room
        occ = occupancy(polygons=[box(26, 66, 35, 65)])
        self.assertIsNone(space.plan_push(occ, 0, (1., 0.)))

    def test_a_neighbour_in_the_path_limits_or_forbids_the_push(self):
        polygons = [box(50, 90, 35, 65), box(100, 130, 35, 65)]
        occ = occupancy(labels=("car_key", "car_key"), polygons=polygons)
        push = space.plan_push(occ, 0, (1., 0.))
        self.assertIsNone(push)  # only 10 mm between them: nothing useful to gain

    def test_steps_come_in_execution_order_push_before_the_placement_that_needed_it(self):
        steps, failed = space.plan_items_with_push(occupancy(), [BIG], pushable_labels={"car_key"})
        self.assertEqual({}, failed)
        self.assertEqual(["push", "place"], [step[0] for step in steps])


class ToolPoseTests(unittest.TestCase):
    def make(self):
        motion = object.__new__(lab.LabMotion)
        motion.robot = Mock()
        return motion

    def push(self, direction):
        return space.Push(0, "car_key", direction, 40., (60., 50.), (45., 50.), (85., 50.), 24.)

    def test_the_gripper_leans_forward_into_the_push_and_stays_above_the_floor(self):
        motion = self.make()
        for direction in ((1., 0.), (-1., 0.), (0., 1.), (0., -1.)):
            poses = motion.push_poses(record(), self.push(direction))
            tool_z = Rotation.from_euler("ZYZ", poses["start"][3:], degrees=True).apply([0., 0., 1.])
            self.assertGreater(float(tool_z @ np.append(direction, 0.)), np.sin(np.radians(lab.PUSH_TILT_DEG)) - 0.01, direction)
            self.assertLess(tool_z[2], -0.9)  # still pointing mostly down
            self.assertGreaterEqual(poses["start"][2] - 10., lab.PUSH_CONTACT_MIN_MM)
            self.assertAlmostEqual(lab.PUSH_CLEAR_Z_MM, poses["hover"][2] - poses["start"][2])

    def test_contact_height_follows_the_item_height_but_stays_in_range(self):
        motion = self.make()
        low = space.Push(0, "car_key", (1., 0.), 40., (60., 50.), (45., 50.), (85., 50.), 5.)
        high = space.Push(0, "car_key", (1., 0.), 40., (60., 50.), (45., 50.), (85., 50.), 200.)
        self.assertAlmostEqual(lab.PUSH_CONTACT_MIN_MM, motion.push_poses(record(), low)["start"][2] - 10., places=6)
        self.assertAlmostEqual(lab.PUSH_CONTACT_MAX_MM, motion.push_poses(record(), high)["start"][2] - 10., places=6)


    def test_push_lower_drops_the_contact_but_never_below_the_floor_guard(self):
        motion = self.make()
        motion.push_lower_mm = 0.
        flat = space.Push(0, "car_key", (1., 0.), 40., (60., 50.), (45., 50.), (85., 50.), 10.)
        base = motion.push_poses(record(), flat)["start"][2]
        motion.push_lower_mm = 2.
        self.assertAlmostEqual(base - 2., motion.push_poses(record(), flat)["start"][2], places=6)
        motion.push_lower_mm = 50.
        self.assertAlmostEqual(10. + lab.PUSH_FLOOR_GUARD_MM, motion.push_poses(record(), flat)["start"][2], places=6)


class OutwardPushTests(unittest.TestCase):
    """Pushes only go from the middle toward a wall, never toward the middle."""

    def directions(self, polygon):
        occ = occupancy(polygons=[polygon])
        return space.outward_directions(occ, occ.objects[0])

    def test_an_item_left_of_the_middle_is_only_pushed_to_the_left_wall(self):
        directions = self.directions(box(20, 60, 35, 65))  # x centre 40 < 80
        self.assertIn((-1., 0.), directions)
        self.assertNotIn((1., 0.), directions)
        self.assertIn((0., 1.), directions)  # y is centred: either way along y

    def test_an_item_off_centre_on_both_axes_gets_exactly_the_two_wallward_directions(self):
        directions = self.directions(box(110, 150, 10, 40))  # right of and below the middle
        self.assertEqual({(1., 0.), (0., -1.)}, set(directions))

    def test_the_planner_never_proposes_a_push_toward_the_middle(self):
        occ = occupancy(polygons=[box(20, 60, 35, 65)])
        pushes = space._candidate_pushes(occ, {"car_key"}, None, [])
        self.assertTrue(pushes)
        self.assertTrue(all(push.direction != (1., 0.) for push in pushes))


class DepthOutlineTests(unittest.TestCase):
    """The depth gives the real footprint; the camera silhouette of a tall item sticks out on the camera side."""

    def build(self, silhouette, slabs, labels=("car_key",)):
        points = floor_points(extra=[slab(*args) for args in slabs])
        return space.build_occupancy(record(), space.DrawerObservation(points, silhouette, 0, 0, list(labels)))

    def test_an_oversized_silhouette_is_replaced_by_the_depth_outline(self):
        occ = self.build([box(60, 112, 35, 65)], [(60, 100, 35, 65)])  # silhouette 12 mm too long on the +x side
        obj = occ.objects[0]
        self.assertIsNotNone(obj.mask_polygon)
        self.assertAlmostEqual(100., obj.polygon[:, 0].max(), delta=2.5)
        self.assertAlmostEqual(112., obj.mask_polygon[:, 0].max())

    def test_the_planned_push_starts_from_the_depth_face_not_the_silhouette_face(self):
        occ = self.build([box(48, 100, 35, 65)], [(60, 100, 35, 65)])  # silhouette 12 mm too long on the -x side
        push = space.plan_push(occ, 0, (1., 0.))
        self.assertIsNotNone(push)
        self.assertAlmostEqual(60., push.contact_xy[0], delta=2.5)  # rear face = where the item really is

    def test_a_silhouette_without_matching_depth_is_kept(self):
        occ = self.build([box(60, 100, 35, 65)], [])  # nothing tall under it
        self.assertIsNone(occ.objects[0].mask_polygon)

    def test_each_item_gets_its_own_height_not_the_tallest_cell_of_the_drawer(self):
        occ = self.build([box(20, 50, 35, 65), box(100, 130, 35, 65)],
                         [(20, 50, 35, 65, 20.), (100, 130, 35, 65, 55.)], labels=("car_key", "ear_phone_case"))
        self.assertAlmostEqual(20., occ.objects[0].height_mm, delta=3.)
        self.assertAlmostEqual(55., occ.objects[1].height_mm, delta=3.)


class LipBalmPushTests(unittest.TestCase):
    def test_lip_balm_is_pushable_by_default_in_any_allowed_direction(self):
        self.assertIn("lip_balm", lab.PUSHABLE_LABELS)
        self.assertNotIn("candy_can", lab.PUSHABLE_LABELS)

    def test_wall_gap_is_what_is_left_before_the_floor_edge(self):
        occ = occupancy(polygons=[box(20, 60, 35, 65)])
        gap = space.wall_gap_mm(occ, box(20, 60, 35, 65), (-1., 0.))
        self.assertAlmostEqual(20., gap, delta=2.)


class NoiseAndGlareTests(unittest.TestCase):
    def build(self, extra=(), polygons=(), labels=(), points=None):
        pts = floor_points(extra=list(extra)) if points is None else points
        return space.build_occupancy(record(), space.DrawerObservation(pts, list(polygons), 0, 0, list(labels)))

    def test_a_lone_flying_pixel_far_above_the_floor_is_ignored_and_does_not_block_the_pusher(self):
        speck = np.array([[x, y, 10. + 40.] for x in np.arange(30, 36, 1.5) for y in np.arange(50, 56, 1.5)])
        occ = self.build(extra=[slab(60, 100, 35, 65), speck], polygons=[box(60, 100, 35, 65)], labels=["car_key"])
        col, row = np.round(occ.grid.to_px([33., 52.])).astype(int)
        self.assertFalse(occ.occupied[row - 1:row + 2, col - 1:col + 2].any())
        self.assertGreaterEqual(occ.specks, 1)

    def test_a_real_item_sized_patch_is_kept(self):
        occ = self.build(extra=[slab(60, 100, 35, 65)])
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])

    def test_an_item_stays_blocked_even_inside_an_oversized_silhouette(self):
        occ = self.build(extra=[slab(60, 100, 35, 65)], polygons=[box(60, 112, 35, 65)], labels=["car_key"])
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])

    def test_a_glare_hole_without_any_depth_is_blocked_and_counted(self):
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
        pts = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        keep = (xs.ravel() - 80.) ** 2 + (ys.ravel() - 50.) ** 2 > 22. ** 2  # a 44 mm round hole
        occ = self.build(points=pts[keep])
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])
        self.assertGreater(occ.hole_mm2, space.HOLE_RETRY_MM2)

    def test_a_pinpoint_hole_is_not_an_obstacle_and_a_clean_floor_has_no_hole_area(self):
        self.assertLess(self.build().hole_mm2, 100.)
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
        pts = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        keep = (xs.ravel() - 80.) ** 2 + (ys.ravel() - 50.) ** 2 > 3. ** 2
        occ = self.build(points=pts[keep])
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertFalse(occ.occupied[row, col])

    def test_a_second_look_from_another_angle_fills_the_hole(self):
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
        full = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        hole = (xs.ravel() - 80.) ** 2 + (ys.ravel() - 50.) ** 2 > 22. ** 2
        other = (xs.ravel() - 30.) ** 2 + (ys.ravel() - 50.) ** 2 > 22. ** 2  # the glare moved
        first = space.DrawerObservation(full[hole], [], 10, 0, [])
        second = space.DrawerObservation(full[other], [], 10, 0, [])
        merged = space.merge_observations(first, second)
        self.assertGreater(space.build_occupancy(record(), first).hole_mm2, space.HOLE_RETRY_MM2)
        self.assertLess(space.build_occupancy(record(), merged).hole_mm2, 100.)
        self.assertEqual(20, merged.pixel_count)


class GlareFreeByDefaultTests(unittest.TestCase):
    """Nothing but trained items can be in the drawer: where the camera has no depth at all, the floor is free."""

    def hole_points(self, extra=()):
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
        pts = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        keep = (xs.ravel() - 80.) ** 2 + (ys.ravel() - 50.) ** 2 > 22. ** 2
        return np.vstack((pts[keep], *extra)) if extra else pts[keep]

    def test_a_depth_hole_is_free_when_unknown_does_not_block(self):
        occ = space.build_occupancy(record(), space.DrawerObservation(self.hole_points(), [], 0, 0, []), unknown_blocks=False)
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertFalse(occ.occupied[row, col])
        self.assertTrue(occ.trusted)
        self.assertIn("빈 곳으로 봄", occ.detail)

    def test_the_strict_mode_still_blocks_the_hole(self):
        occ = space.build_occupancy(record(), space.DrawerObservation(self.hole_points(), [], 0, 0, []), unknown_blocks=True)
        col, row = np.round(occ.grid.to_px([80., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])

    def test_measured_height_still_blocks_even_without_a_detection(self):
        occ = space.build_occupancy(record(), space.DrawerObservation(self.hole_points([slab(30, 60, 35, 65)]), [], 0, 0, []),
                                    unknown_blocks=False)
        col, row = np.round(occ.grid.to_px([45., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])  # an undetected but really tall thing is not walked over

    def test_a_detected_item_blocks_its_outline_even_where_the_depth_is_missing(self):
        outline = box(70, 100, 40, 60)  # inside the hole
        occ = space.build_occupancy(record(), space.DrawerObservation(self.hole_points(), [outline], 0, 0, ["car_key"]),
                                    unknown_blocks=False)
        col, row = np.round(occ.grid.to_px([85., 50.])).astype(int)
        self.assertTrue(occ.occupied[row, col])

    def test_a_blind_camera_is_still_not_trusted(self):
        pts = np.array([[10., 10., 10.]])  # hardly any depth: the arm may be in the way
        occ = space.build_occupancy(record(), space.DrawerObservation(pts, [], 0, 0, []), unknown_blocks=False)
        self.assertFalse(occ.trusted)


class GlareRetryFlowTests(unittest.TestCase):
    def test_a_large_hole_makes_the_robot_look_again_from_a_turned_viewpoint_only_when_needed(self):
        xs, ys = np.meshgrid(np.arange(-5, 165, 1.5), np.arange(-5, 105, 1.5))
        full = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        hole = (xs.ravel() - 80.) ** 2 + (ys.ravel() - 50.) ** 2 > 22. ** 2
        looks = iter([space.DrawerObservation(full[hole], [], 1, 0, []), space.DrawerObservation(full, [], 1, 0, [])])
        vision = Mock()
        vision.observe_drawer.side_effect = lambda robot, calibration, floor: next(looks)
        activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.teaching = {"tray_corner_a": {"tcp": [200., -100., 0.]}, "tray_corner_b": {"tcp": [500., 100., 0.]},
                           "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}}
        motion.drawer, motion.taught, motion.joint = activity.drawer, activity.taught, activity.joint
        motion.line, motion.robot = activity.line, activity.robot
        motion.robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        motion.pose_reachable = lambda pose: True
        motion.place_gap_mm = 2.
        motion.save_observation, motion.save_occupancy_image = Mock(), Mock()
        motion.wall_push, motion.pushable_labels = False, ()
        motion.strict_depth = True  # only the strict mode treats a hole as blocked and therefore looks again
        floor = record()
        floor["observe_joints"] = [10., 20., 30., 40., 50., 60.]
        item = ItemDetection("ear_phone_case", (300., 0., 30.), 30., 30.,
                             tuple(map(tuple, np.array([[-20, -10], [20, -10], [20, 10], [-20, 10.]]))))
        with patch.object(lab, "operator"), patch.object(lab, "announce"), patch.object(lab.time, "sleep"):
            motion.store_items_planned([item], (1,), {1: floor}, vision, np.eye(4), -10., Mock())
        self.assertEqual(2, vision.observe_drawer.call_count)  # the second look happened
        turned = [c for c in activity.joint.call_args_list if "시점" in str(c.args[0])]
        self.assertEqual(1, len(turned))
        self.assertAlmostEqual(floor["observe_joints"][0] + lab.DRAWER_REVIEW_J1_DEG[0], turned[0].args[1][0])


class NarrowGapPushTests(unittest.TestCase):
    """Two items only about 34 mm apart: the pusher fits between them because the tip starts only 5 mm behind the face."""

    def two_items(self, gap):
        top = box(60, 100, 60 + 0., 80)  # pushed toward the +Y wall, the pusher stands in the gap below it
        low = box(60, 100, 60 - gap - 20., 60 - gap)
        occ = occupancy(labels=("ear_phone_case", "car_key"), polygons=[top, low])
        occ.push_directions = ((0., 1.), (0., -1.))
        return occ

    def test_the_tip_starts_5_mm_behind_the_rear_face(self):
        self.assertEqual(5., space.PUSH_APPROACH_GAP_MM)

    def test_a_34_mm_gap_is_enough_for_the_pusher_to_go_in_behind_the_item(self):
        occ = self.two_items(34.)
        explain = []
        push = space.plan_push(occ, 0, (0., 1.), explain)
        self.assertIsNotNone(push, explain)
        self.assertAlmostEqual(5., float(np.linalg.norm(np.array(push.contact_xy) - np.array(push.start_xy))), places=6)

    def test_the_former_8_mm_approach_gap_would_have_refused_the_same_scene(self):
        with patch.object(space, "PUSH_APPROACH_GAP_MM", 8.):
            self.assertIsNone(space.plan_push(self.two_items(34.), 0, (0., 1.)))

    def test_a_much_narrower_gap_is_still_refused(self):
        explain = []
        self.assertIsNone(space.plan_push(self.two_items(14.), 0, (0., 1.), explain))
        self.assertIn("뒤쪽 공간", explain[0])


class SidePushOnlyTests(unittest.TestCase):
    """The drawer opens along BASE X: pushing along X would drag the gripper against the drawer."""

    def test_the_lab_only_pushes_sideways_perpendicular_to_the_drawer_opening(self):
        self.assertTrue(all(d[0] == 0. and d[1] in (-1., 1.) for d in lab.PUSH_SIDE_DIRECTIONS))
        self.assertEqual(2, len(lab.PUSH_SIDE_DIRECTIONS))

    def test_with_side_directions_no_candidate_goes_along_x(self):
        occ = occupancy(polygons=[box(60, 100, 20, 50)])
        occ.push_directions = lab.PUSH_SIDE_DIRECTIONS
        pushes = space._candidate_pushes(occ, {"car_key"}, None, [])
        self.assertTrue(pushes)
        self.assertTrue(all(push.direction[0] == 0. for push in pushes))

    def test_the_restriction_survives_a_simulated_push(self):
        occ = occupancy(polygons=[box(60, 100, 20, 50)])
        occ.push_directions = lab.PUSH_SIDE_DIRECTIONS
        self.assertEqual(lab.PUSH_SIDE_DIRECTIONS, occ.moved(0, (0., 5.)).push_directions)

    def test_the_planner_gives_up_instead_of_pushing_along_x_when_only_x_would_work(self):
        occ = occupancy(polygons=[box(60, 100, 35, 65)])  # 30 mm in Y: too tight for a sideways push
        occ.push_directions = lab.PUSH_SIDE_DIRECTIONS
        pushes, placement, reason = space.plan_with_push(occ, BIG, pushable_labels={"car_key"})
        self.assertEqual([], pushes)


class PushLineThroughCenterTests(unittest.TestCase):
    """The pusher must hit the middle of the item's footprint or the item (a car key) spins."""

    def test_the_rear_face_point_is_on_the_line_through_the_center(self):
        poly = np.array([[0., 0.], [60., 0.], [60., 20.], [0., 20.]])
        point = space.rear_face_point(poly, np.array([40., 10.]), np.array([1., 0.]))
        self.assertAlmostEqual(0., point[0])
        self.assertAlmostEqual(10., point[1])  # same Y as the centre, not the Y of some corner

    def test_an_off_centre_mass_moves_the_whole_push_line(self):
        occ = occupancy(polygons=[box(60, 100, 40, 60)])
        obj = occ.objects[0]
        before = space.plan_push(occ, 0, (0., 1.))
        obj.center = obj.center + np.array([6., 0.])  # heavy end 6 mm to the +x side
        after = space.plan_push(occ, 0, (0., 1.))
        self.assertAlmostEqual(6., after.contact_xy[0] - before.contact_xy[0], delta=0.5)
        self.assertAlmostEqual(6., after.start_xy[0] - before.start_xy[0], delta=0.5)

    def test_the_depth_footprint_center_is_not_pulled_by_an_oversized_silhouette(self):
        points = floor_points(extra=[slab(60, 100, 35, 65)])
        silhouette = box(60, 112, 35, 65)  # camera silhouette sticks out 12 mm
        occ = space.build_occupancy(record(), space.DrawerObservation(points, [silhouette], 0, 0, ["car_key"]))
        self.assertAlmostEqual(80., occ.objects[0].center[0], delta=2.)
        self.assertGreater(silhouette.mean(axis=0)[0], 85.)

    def test_a_moved_object_moves_its_center_too(self):
        occ = occupancy(polygons=[box(60, 100, 20, 50)])
        before = occ.objects[0].center.copy()
        moved = occ.moved(0, (0., 7.))
        self.assertAlmostEqual(7., moved.objects[0].center[1] - before[1])


class PushResultReportTests(unittest.TestCase):
    def test_the_measured_shift_is_compared_with_the_plan(self):
        motion = object.__new__(lab.LabMotion)
        before = np.array([80., 50.])
        motion.pending_push = (space.Push(0, "car_key", (-1., 0.), 40., (60., 50.), (68., 50.), (28., 50.), 24.), before, "car_key")
        after = occupancy(polygons=[box(24, 64, 35, 65)])  # moved 36 mm instead of 40
        with patch("builtins.print") as printed:
            motion.report_push_result(space, after)
        text = " ".join(str(c.args[0]) for c in printed.call_args_list)
        self.assertIn("계획 40 mm → 실제 36 mm", text)
        self.assertIsNone(motion.pending_push)

    def test_nothing_is_reported_without_a_push(self):
        motion = object.__new__(lab.LabMotion)
        motion.pending_push = None
        with patch("builtins.print") as printed:
            motion.report_push_result(space, occupancy())
        printed.assert_not_called()


class PlaceLowerTests(unittest.TestCase):
    """A negative place gap lowers the target below the floor estimate; the force sensor stops it at the floor."""

    def make(self, gap):
        motion = object.__new__(lab.LabMotion)
        self.activity = Mock()
        motion.line, motion.guarded_line, motion.calibrate_force = self.activity.line, self.activity.guarded, self.activity.calibrate
        motion.place_gap_mm = gap
        return motion

    TARGET = [100., 50., 70., 0., 180., 0.]

    def test_the_default_target_is_5_mm_lower_than_before(self):
        self.assertEqual(-3., lab.PLACE_GAP_MM)
        self.assertEqual(-3., lab.LabMotion.place_gap_mm)

    def test_a_non_negative_gap_is_the_plain_slow_descent(self):
        motion = self.make(2.)
        motion.lower_to_place(self.TARGET)
        self.activity.line.assert_called_once_with(self.TARGET, speed=lab.PLACE_FINAL_SPEED_MM_S)
        self.activity.guarded.assert_not_called()

    def test_a_negative_gap_descends_under_force_watch_with_a_vertical_limit(self):
        motion = self.make(-3.)
        motion.lower_to_place(self.TARGET)
        self.activity.line.assert_not_called()
        call_ = self.activity.guarded.call_args
        self.assertEqual(self.TARGET, call_.args[0])
        self.assertEqual(lab.PLACE_FINAL_SPEED_MM_S, call_.kwargs["speed"])
        self.assertAlmostEqual(lab.PLACE_CONTACT_FORCE_N, call_.kwargs["monitor"].limit_z)

    def test_touching_the_floor_stops_the_descent_and_the_caller_goes_on_to_release(self):
        from lab_push_force import PushForceExceeded
        motion = self.make(-3.)
        self.activity.guarded.side_effect = PushForceExceeded("외력 한계 초과")
        with patch("builtins.print") as printed:
            motion.lower_to_place(self.TARGET)  # must not raise
        self.assertTrue(any("바닥에 닿아" in str(c) for c in printed.call_args_list))

    def test_without_a_force_reading_a_negative_gap_is_cut_back_to_zero_not_pressed_into_the_floor(self):
        motion = self.make(-3.)
        self.activity.calibrate.side_effect = RuntimeError("외력 서비스에 연결하지 못했습니다")
        motion.lower_to_place(self.TARGET)
        self.activity.guarded.assert_not_called()
        final = self.activity.line.call_args.args[0]
        self.assertAlmostEqual(self.TARGET[2] + 3., final[2])  # target was 3 mm below the floor mark; back to 0

    def test_other_errors_of_the_descent_are_not_swallowed(self):
        motion = self.make(-3.)
        self.activity.guarded.side_effect = RuntimeError("도착 확인 실패")
        with self.assertRaises(RuntimeError):
            motion.lower_to_place(self.TARGET)


class PushExecutionTests(unittest.TestCase):
    def setUp(self):
        self.activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.teaching = {"tray_corner_a": {"tcp": [200., -100., 0.]}, "tray_corner_b": {"tcp": [500., 100., 0.]},
                           "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}}
        motion.drawer, motion.taught, motion.joint = self.activity.drawer, self.activity.taught, self.activity.joint
        motion.line, motion.robot = self.activity.line, self.activity.robot
        motion.guarded_line, motion.calibrate_force = self.activity.guarded, self.activity.calibrate
        motion.push_force_n, motion.push_lower_mm, motion.soft_grip = lab.PUSH_FORCE_LIMIT_N, 0., False
        motion.pose_reachable = lambda pose: True
        motion.place_gap_mm = 2.
        motion.save_observation = Mock()
        motion.save_occupancy_image = Mock()
        motion.robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        motion.wall_push, motion.pushable_labels = True, ("car_key", "ear_phone_case")
        self.motion = motion

    def push(self, distance=40.):
        return space.Push(0, "car_key", (1., 0.), distance, (60., 50.), (45., 50.), (45. + distance, 50.), 24.)

    def test_the_push_is_slow_in_short_strokes_with_a_closed_gripper_and_ends_with_a_lift(self):
        self.assertTrue(self.motion.execute_push(record(), self.push(40.)))
        guarded = [c.kwargs["speed"] for c in self.activity.guarded.mock_calls]
        self.assertEqual([lab.PUSH_SPEED_MM_S] * 4, guarded)  # watched descent + 3 strokes of <=15 mm
        plain = [c.kwargs["speed"] for c in self.activity.line.mock_calls]
        self.assertEqual([30., 30.], plain)  # fast part of the descent, lift
        grippers = [c.args[0] for c in self.activity.robot.gripper.mock_calls]
        self.assertEqual(["c", "o"], grippers)
        calls = self.activity.mock_calls
        self.assertLess(calls.index(call.robot.gripper("c")), calls.index(call.calibrate(unittest.mock.ANY)))
        self.assertLess(calls.index(call.calibrate(unittest.mock.ANY)), min(
            i for i, c in enumerate(calls) if c[0] in ("line", "guarded")))  # baseline before any contact move
        end = np.asarray(self.activity.guarded.mock_calls[-1].args[0][:3])
        start = np.asarray(self.activity.guarded.mock_calls[0].args[0][:3])
        self.assertAlmostEqual(40., float(np.linalg.norm(end - start)), places=6)
        above = np.asarray(self.activity.line.mock_calls[0].args[0][:3])
        self.assertAlmostEqual(lab.PUSH_DESCENT_GUARD_MM, float(above[2] - start[2]), places=6)

    def test_a_push_from_the_drawer_observation_pose_does_not_detour_through_the_safe_point(self):
        self.activity.robot.tcp.return_value = ([80., 50., 150., 0., 180., 0.], 0)  # above the drawer floor
        self.motion.execute_push(record(), self.push(30.))
        self.assertNotIn(call.joint("서랍 Safe Point", lab.SAFE), self.activity.mock_calls)
        self.activity.robot.move_camera_view.assert_called_once()

    def test_a_push_started_away_from_the_drawer_still_goes_through_the_safe_point_first(self):
        self.activity.robot.tcp.return_value = ([400., 200., 300., 0., 180., 0.], 0)  # over the table
        self.motion.execute_push(record(), self.push(30.))
        calls = self.activity.mock_calls
        self.assertIn(call.joint("서랍 Safe Point", lab.SAFE), calls)
        self.assertLess(calls.index(call.joint("서랍 Safe Point", lab.SAFE)),
                        min(i for i, c in enumerate(calls) if c[0] == "robot.move_camera_view"))

    def test_a_tool_too_low_inside_the_drawer_is_not_in_the_free_zone(self):
        motion = object.__new__(lab.LabMotion)
        self.assertTrue(motion.in_drawer_zone(record(), [80., 50., 100., 0., 180., 0.]))
        self.assertFalse(motion.in_drawer_zone(record(), [80., 50., 20., 0., 180., 0.]))  # next to the floor
        self.assertFalse(motion.in_drawer_zone(record(), [80., 400., 100., 0., 180., 0.]))  # far outside in Y

    def test_the_same_force_monitor_watches_every_move_of_one_push(self):
        self.motion.execute_push(record(), self.push(30.))
        monitors = {id(c.kwargs["monitor"]) for c in self.activity.guarded.mock_calls}
        self.assertEqual(1, len(monitors))
        self.assertEqual(lab.PUSH_FORCE_LIMIT_N, self.activity.guarded.mock_calls[0].kwargs["monitor"].limit_xy)

    def test_an_item_that_resists_stops_the_push_and_the_gripper_still_lifts_away(self):
        self.activity.guarded.side_effect = [None, None, RuntimeError("도착 확인 실패")]
        self.motion.execute_push(record(), self.push(40.))
        self.assertEqual(3, self.activity.guarded.call_count)
        self.assertEqual(30., self.activity.line.mock_calls[-1].kwargs["speed"])  # the lift still happened
        self.assertEqual("o", self.activity.robot.gripper.mock_calls[-1].args[0])

    def test_too_much_external_force_stops_the_push_and_the_gripper_lifts_away(self):
        from lab_push_force import PushForceExceeded
        self.activity.guarded.side_effect = [None, PushForceExceeded("외력 한계 초과")]
        with patch("builtins.print") as printed:
            self.assertTrue(self.motion.execute_push(record(), self.push(40.)))
        self.assertEqual(2, self.activity.guarded.call_count)  # no further stroke after the stop
        self.assertEqual(30., self.activity.line.mock_calls[-1].kwargs["speed"])
        self.assertTrue(any("밀기 중단" in str(c) for c in printed.mock_calls))

    def test_an_unreadable_force_sensor_means_nothing_is_touched(self):
        self.activity.calibrate.side_effect = RuntimeError("외력 서비스에 연결하지 못했습니다")
        self.assertIs(False, self.motion.execute_push(record(), self.push(40.)))
        self.activity.guarded.assert_not_called()
        self.assertEqual([], [c for c in self.activity.line.mock_calls])  # never moved down to the item
        self.assertEqual("o", self.activity.robot.gripper.mock_calls[-1].args[0])

    def test_an_unstable_rest_reading_also_refuses_the_push(self):
        self.activity.calibrate.side_effect = ValueError("정지 상태 외력 값이 불안정합니다")
        self.assertIs(False, self.motion.execute_push(record(), self.push(40.)))
        self.activity.guarded.assert_not_called()

    def test_planned_flow_pushes_looks_again_and_only_then_places(self):
        free = space.DrawerObservation(floor_points(extra=[slab(60, 100, 35, 65)]), [box(60, 100, 35, 65)], 0, 0, ["car_key"])
        moved = space.DrawerObservation(floor_points(extra=[slab(114, 154, 35, 65)]), [box(114, 154, 35, 65)], 0, 0, ["car_key"])
        sequence = iter([free, moved])
        vision = Mock()
        vision.observe_drawer.side_effect = lambda robot, calibration, floor: next(sequence)
        self.motion.drawer.side_effect = None
        item = ItemDetection("ear_phone_case", (300., 0., 30.), 30., 30.,
                             tuple(map(tuple, np.array([[-45, -20], [45, -20], [45, 20], [-45, 20.]]))))
        order = []
        self.motion.execute_push = lambda floor, push: order.append("push")
        self.motion.line = lambda target, *, speed=35.: order.append("line") if speed == lab.PLACE_FINAL_SPEED_MM_S else None
        with patch.object(lab, "operator"), patch.object(lab, "announce"), patch.object(lab.time, "sleep"):
            self.motion.store_items_planned([item], (1, 2), {1: record(), 2: record()}, vision, np.eye(4), -10., Mock())
        self.assertEqual(["push", "line"], order)  # push first, then the slow descent of the placement
        self.assertEqual(2, vision.observe_drawer.call_count)  # looked again after the push

    def test_without_wall_push_the_item_goes_to_the_other_drawer_instead_of_touching_anything(self):
        self.motion.wall_push = False
        busy = space.DrawerObservation(floor_points(extra=[slab(60, 100, 35, 65)]), [box(60, 100, 35, 65)], 0, 0, ["car_key"])
        free = space.DrawerObservation(floor_points(), [])
        vision = Mock()
        vision.observe_drawer.side_effect = lambda robot, calibration, floor: busy if floor is self.f1 else free
        self.f1, self.f2 = record(), record()
        item = ItemDetection("ear_phone_case", (300., 0., 30.), 30., 30.,
                             tuple(map(tuple, np.array([[-45, -20], [45, -20], [45, 20], [-45, 20.]]))))
        self.motion.execute_push = Mock()
        with patch.object(lab, "operator"), patch.object(lab, "announce"), patch.object(lab.time, "sleep"):
            self.motion.store_items_planned([item], (1, 2), {1: self.f1, 2: self.f2}, vision, np.eye(4), -10., Mock())
        self.motion.execute_push.assert_not_called()
        self.assertIn(call.drawer(2, True), self.activity.mock_calls)


if __name__ == "__main__":
    unittest.main()
