"""Offline tests for the taught drawer floor and the footprint placement planner (no ROS, no camera)."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_drawer_space as space

QUAD = np.array([[0., 0., 10.], [200., 0., 10.], [200., 150., 10.], [0., 150., 10.]])


def box(width, depth):
    return np.array([[-width / 2, -depth / 2], [width / 2, -depth / 2], [width / 2, depth / 2], [-width / 2, depth / 2]])


def record(level=1, corners=QUAD):
    return space.floor_record(level, corners, [[10, 10]] * 4, [0.] * 6, [1., 2., 3., 4., 5., 6.], [0.] * 6,
                              (848, 480), "hand_eye.json")


def floor_points(quad=QUAD, step=1.5, height=0., extra=()):
    xs, ys = np.meshgrid(np.arange(-5, 205, step), np.arange(-5, 155, step))
    points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10. + height)))
    return np.vstack((points, *extra)) if extra else points


class FloorRecordTests(unittest.TestCase):
    def test_a_clean_perimeter_ordered_quad_is_accepted(self):
        a, b, rms = space.validate_corners(QUAD)
        self.assertAlmostEqual(0., rms)

    def test_bowtie_order_tiny_and_off_plane_quads_are_rejected(self):
        bowtie = QUAD[[0, 2, 1, 3]]
        with self.assertRaisesRegex(ValueError, "둘레 순서"):
            space.validate_corners(bowtie)
        with self.assertRaisesRegex(ValueError, "너무 짧"):
            space.validate_corners(QUAD * [0.1, 0.1, 1.])
        warped = QUAD.copy()
        warped[2, 2] += 30.
        with self.assertRaisesRegex(ValueError, "평면에서"):
            space.validate_corners(warped)
        tilted = QUAD.copy()
        tilted[:, 2] += tilted[:, 0] * 0.5
        with self.assertRaisesRegex(ValueError, "기울"):
            space.validate_corners(tilted)

    def test_save_load_round_trip_merges_levels_and_revalidates(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "space.json"
            space.save_floor(path, record(1))
            self.assertEqual({1}, set(space.load_space(path, (1,))))
            with self.assertRaisesRegex(space.SpaceError, "2층 바닥 교시가 없습니다"):
                space.load_space(path, (1, 2))
            space.save_floor(path, record(2))
            self.assertEqual({1, 2}, set(space.load_space(path)))

    def test_only_clicked_records_are_trusted_and_missing_file_explains_the_commands(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "space.json"
            with self.assertRaisesRegex(space.SpaceError, "--teach drawer_view_<층>"):
                space.load_space(path)
            forged = record(1)
            forged["source"] = "model_layout"
            path.write_text(json.dumps({"floors": {"1": forged}}))
            with self.assertRaisesRegex(space.SpaceError, "클릭으로 저장된 값이 아닙니다"):
                space.load_space(path, (1,))
            empty = record(1)
            empty["corners_base_mm"] = [[0, 0, 0]] * 4
            path.write_text(json.dumps({"floors": {"1": empty}}))
            with self.assertRaises(space.SpaceError):
                space.load_space(path, (1,))


class OccupancyTests(unittest.TestCase):
    def observe(self, points, polygons=(), unprojected=0):
        return space.build_occupancy(record(), space.DrawerObservation(points, list(polygons), len(points), unprojected))

    def test_full_depth_with_nothing_inside_is_trusted_and_free(self):
        occupancy = self.observe(floor_points())
        self.assertTrue(occupancy.trusted)
        self.assertLess(int((occupancy.occupied & (occupancy.quad > 0)).sum()), 0.03 * int((occupancy.quad > 0).sum()))

    def test_missing_depth_is_untrusted_and_treated_as_blocked(self):
        points = floor_points()
        points = points[points[:, 0] < 60]  # only the left 30 percent was measured
        occupancy = self.observe(points)
        self.assertFalse(occupancy.trusted)
        grid = occupancy.grid
        col, row = np.round(grid.to_px([150., 75.])).astype(int)
        self.assertTrue(occupancy.occupied[row, col])

    def test_height_above_the_floor_plane_blocks_cells_without_segmentation(self):
        block = np.array([[x, y, 10. + 40.] for x in np.arange(80, 120, 1.5) for y in np.arange(50, 90, 1.5)])
        occupancy = self.observe(floor_points(extra=(block,)))
        col, row = np.round(occupancy.grid.to_px([100., 70.])).astype(int)
        self.assertTrue(occupancy.occupied[row, col])
        col, row = np.round(occupancy.grid.to_px([30., 30.])).astype(int)
        self.assertFalse(occupancy.occupied[row, col])

    def test_a_segmented_item_that_could_not_be_projected_makes_the_level_untrusted(self):
        self.assertFalse(self.observe(floor_points(), unprojected=1).trusted)


class PlannerTests(unittest.TestCase):
    def occupancy(self, polygons=(), points=None):
        return space.build_occupancy(
            record(), space.DrawerObservation(floor_points() if points is None else points, list(polygons)))

    def test_item_goes_where_the_whole_outline_fits(self):
        shape = space.ItemShape("a", box(60, 24), 40., 0., 24.)
        placement, reason = space.plan_slot(self.occupancy(), shape)
        self.assertIsNotNone(placement, reason)
        self.assertTrue(np.all(placement.polygon[:, 0] > 5.) and np.all(placement.polygon[:, 0] < 195.))
        self.assertTrue(np.all(placement.polygon[:, 1] > 5.) and np.all(placement.polygon[:, 1] < 145.))

    def test_drawer_keepout_blocks_the_finger_sweep_even_when_the_item_fits(self):
        floor = record()
        floor["work_area"] = {"left_inset_mm": 10., "keepout_rects_base_mm": [[0., 60., 36., 85.]]}
        obs = space.DrawerObservation(floor_points())
        unrestricted = space.build_occupancy(record(), obs)
        restricted = space.build_occupancy(floor, obs)
        shape = space.ItemShape("key", box(14, 14), 40., 0., 14.)

        def fits_at(occupancy, xy):
            col, row = occupancy.grid.to_px(xy).astype(int)
            return (row, col) in space._fits(occupancy, shape, rotation=0.)

        self.assertTrue(fits_at(unrestricted, (64., 70.)))
        self.assertFalse(fits_at(restricted, (64., 70.)))
        self.assertTrue(fits_at(restricted, (92., 70.)))
        self.assertTrue(fits_at(restricted, (64., 110.)))

    def test_area_alone_is_not_enough_an_outline_that_cannot_fit_is_refused(self):
        shape = space.ItemShape("long", box(230, 20), 40., 0., 20.)  # area 4600 mm2 < floor 30000 mm2
        placement, reason = space.plan_slot(self.occupancy(), shape)
        self.assertIsNone(placement)
        self.assertIn("윤곽", reason)

    def test_a_long_item_is_rotated_to_fit_a_narrow_drawer(self):
        narrow = QUAD * [0.4, 1., 1.]  # 80 mm wide, 150 mm deep
        narrow_record = space.floor_record(1, narrow, [[1, 1]] * 4, [0.] * 6, [0.] * 6, [0.] * 6, (848, 480), "x")
        xs, ys = np.meshgrid(np.arange(-5, 90, 1.5), np.arange(-5, 155, 1.5))
        points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        occupancy = space.build_occupancy(narrow_record, space.DrawerObservation(points, []))
        shape = space.ItemShape("key", box(110, 18), 30., 0., 18.)  # longer than the 80 mm width
        placement, reason = space.plan_slot(occupancy, shape)
        self.assertIsNotNone(placement, reason)
        self.assertNotEqual(0., placement.rotation_deg % 180.)  # axis-aligned cannot fit 110 mm in 80 mm
        self.assertTrue(np.all(placement.polygon[:, 0] > 4.) and np.all(placement.polygon[:, 0] < 76.))

    def test_existing_items_are_avoided_with_clearance(self):
        occupant = box(80, 80) + [100., 75.]
        shape = space.ItemShape("a", box(40, 40), 60., 0., 40.)
        placement, reason = space.plan_slot(self.occupancy([occupant]), shape)
        self.assertIsNotNone(placement, reason)
        center = np.array(placement.xy)
        gap = max(abs(center[0] - 100.) - 40. - 20., abs(center[1] - 75.) - 40. - 20.)
        self.assertGreaterEqual(gap, space.ITEM_CLEARANCE_MM - 2.1)

    def test_fingers_need_release_space_even_when_the_outline_fits(self):
        shape = space.ItemShape("a", box(40, 40), 240., 0., 40.)  # pads reach 120 + 13 mm each side: wider than even the floor diagonal
        placement, reason = space.plan_slot(self.occupancy(), shape)
        self.assertIsNone(placement)
        self.assertIn("RG2 손가락", reason)

    def test_pads_that_leave_the_raster_count_as_blocked_not_free(self):
        shape = space.ItemShape("a", box(40, 40), 300., 0., 40.)  # pads far outside the whole raster
        placement, reason = space.plan_slot(self.occupancy(), shape)
        self.assertIsNone(placement)

    def test_the_finger_sweep_from_item_width_to_release_width_is_checked(self):
        pads = space.finger_polygons(80., 0., 30.)
        xs = np.concatenate(pads)[:, 0]
        self.assertAlmostEqual(15., xs[xs > 0].min())  # starts at the item face (30 / 2)
        self.assertAlmostEqual(40. + space.FINGER_THICKNESS_MM, xs.max())  # ends past the open pad

    def test_candidate_veto_falls_through_to_the_next_best_slot_or_fails(self):
        shape = space.ItemShape("a", box(40, 40), 60., 0., 40.)
        first, _ = space.plan_slot(self.occupancy(), shape)
        second, _ = space.plan_slot(self.occupancy(), shape, accept=lambda p: p.xy != first.xy)
        self.assertNotEqual(first.xy, second.xy)
        none, reason = space.plan_slot(self.occupancy(), shape, accept=lambda p: False)
        self.assertIsNone(none)
        self.assertIn("도달", reason)

    def test_aligned_items_choose_the_lower_wrist_cost_and_reserve_retrieval_space(self):
        occupancy = self.occupancy()
        occupancy.item_clearance_mm = 20.
        outline = space.rotate(np.asarray(box(48, 20), dtype=float), 32.)
        alignment = space.long_axis_to_x(outline)
        rotations = (alignment, alignment + 180.)
        shapes = [space.ItemShape(label, outline, 42., 122., 20., rotations) for label in ("a", "b")]
        placed, failed = space.plan_items(occupancy, shapes, rotation_cost=lambda _, p: abs(p.rotation_deg - rotations[1]))
        self.assertEqual(2, len(placed), failed)
        for placement in placed.values():
            self.assertAlmostEqual(rotations[1], placement.rotation_deg)
            self.assertAlmostEqual(48., float(np.ptp(placement.polygon[:, 0])), places=4)
            self.assertAlmostEqual(20., float(np.ptp(placement.polygon[:, 1])), places=4)
        self.assertTrue(occupancy.retrieval_reserved.any())

    def test_items_are_packed_toward_the_back_corner_so_three_fit_where_centering_would_fit_two(self):
        wide = QUAD * [0.95, 0.67, 1.]  # 190 x 100 mm floor
        wide_record = space.floor_record(1, wide, [[1, 1]] * 4, [0.] * 6, [0.] * 6, [0.] * 6, (848, 480), "x")
        xs, ys = np.meshgrid(np.arange(-5, 200, 1.5), np.arange(-5, 105, 1.5))
        points = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, 10.)))
        occupancy = space.build_occupancy(wide_record, space.DrawerObservation(points, []))
        shapes = [space.ItemShape(f"i{n}", box(45, 45), 55., 90., 45.) for n in range(3)]  # fingers close along Y
        placed, failed = space.plan_items(occupancy, shapes)
        self.assertEqual(3, len(placed), failed)
        first = min(placed.values(), key=lambda p: p.xy[0])
        self.assertLess(first.xy[0], 40.)  # the first item sits against the back wall, not in the middle

    def test_several_items_do_not_overlap_and_the_one_that_does_not_fit_is_reported(self):
        shapes = [space.ItemShape(f"i{i}", box(70, 70), 90., 0., 70.) for i in range(6)]
        placed, failed = space.plan_items(self.occupancy(), shapes)
        self.assertGreaterEqual(len(placed), 2)
        self.assertTrue(failed)
        polygons = [placement.polygon for placement in placed.values()]
        for i, first in enumerate(polygons):
            for second in polygons[i + 1:]:
                gap = max(first[:, 0].min() - second[:, 0].max(), second[:, 0].min() - first[:, 0].max(),
                          first[:, 1].min() - second[:, 1].max(), second[:, 1].min() - first[:, 1].max())
                self.assertGreater(gap, 0.)


if __name__ == "__main__":
    unittest.main()


class ThinItemOutlineTests(unittest.TestCase):
    """차키처럼 일부가 12 mm 보다 낮은 물품: 낮은 기준으로 깊이 윤곽을 다시 만들어 카메라 윤곽(부풂)을 쓰지 않는다."""

    def test_thin_item_gets_a_depth_outline_and_its_real_center(self):
        import numpy as np
        import lab_drawer_space as space

        floor = {"corners_base_mm": [[0, 0, 0], [200, 0, 0], [200, 300, 0], [0, 300, 0]]}
        points = []
        for x in np.arange(0, 200, 2.):
            for y in np.arange(0, 300, 2.):
                z = 0.
                if 80 <= x <= 100 and 100 <= y <= 120:
                    z = 18.            # 손잡이(높음)
                elif 100 < x <= 150 and 105 <= y <= 115:
                    z = 9.             # 키 날(12 mm 보다 낮음)
                points.append((x, y, z))
        silhouette = [(74., 95.), (156., 95.), (156., 126.), (74., 126.)]   # 카메라 윤곽: 실제보다 크다
        observation = type("O", (), {"points": np.array(points), "item_polygons": [np.array(silhouette)],
                                     "item_labels": ["car_key"], "unprojected": 0})()
        occupancy = space.build_occupancy(floor, observation, unknown_blocks=False)
        key = occupancy.objects[0]
        self.assertIsNotNone(key.mask_polygon)                      # 깊이 윤곽으로 보정됨
        self.assertGreater(float(key.polygon[:, 0].max()), 140.)    # 키 날까지 포함
        self.assertLess(abs(float(key.center[1]) - 110.), 3.)       # 부푼 윤곽이 아니라 실제 중심
