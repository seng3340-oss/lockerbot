"""합성 표면으로 겹침/기울기/깊이/그리퍼 형상을 검증. 저장 RGB-D/ROS/로봇 미사용."""
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from lab_tray_types import SurfaceSample, TrayObservation, DIMENSIONS_MM, TrayUncertain
from lab_tray_overlap import analyze_overlap, estimate_item_pose
from lab_tray_grasp import make_grasp_plan, RG2Geometry, check_grasp_clearance, boxes_intersect, box_corners
from lab_entry import item_grasp_depth


def surface(label="car_key", center=(150., 150., 17.), tilt=0., yaw=0., fraction=1.):
    dims = sorted(DIMENSIONS_MM[label])
    thickness, width, length = dims
    x, y = np.meshgrid(np.linspace(-width / 2, width / 2 * fraction, 31), np.linspace(-length / 2, length / 2, 41))
    rotation = Rotation.from_euler("zy", [yaw, tilt], degrees=True)
    points = rotation.apply(np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))) + center
    return SurfaceSample(label, np.asarray(center, float), points, np.array([150., 150., 500.]), np.empty((0, 3)))


def scene(*items, floor=True):
    points, labels = [], []
    for item in items:
        points.extend(item.points)
        labels.extend([item.label] * len(item.points))
    if floor:
        x, y = np.meshgrid(np.arange(0., 301., 10.), np.arange(0., 301., 10.))
        ground = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
        points.extend(ground)
        labels.extend([""] * len(ground))
    return TrayObservation(tuple(items), np.array(points).reshape(-1, 3), np.array(labels, dtype="U32"), 42., 1.)


class OverlapTests(unittest.TestCase):
    def test_common_height_offset_does_not_invent_hidden_overlap(self):
        observation = scene(surface("candy_can", (150., 150., 35.)))
        points = observation.points.copy()
        points[observation.point_labels == "", 2] += 15.
        analysis = analyze_overlap(replace(observation, points=points), 0.)
        self.assertEqual("clear", analysis.state)

    def test_tilt_without_overlap_or_support_evidence_keeps_normal_path(self):
        observation = scene(surface("candy_can", (150., 150., 20.), tilt=4.))
        analysis = analyze_overlap(observation, 0.)
        self.assertEqual("clear", analysis.state)

    def tilted_candy_on_ear_case(self):
        lower = surface("ear_phone_case", (150., 150., 22.))
        upper = surface("candy_can", (165., 150., 47.634255), tilt=20.)
        return lower, upper

    def test_occluded_lower_pose_variation_does_not_block_stable_tilted_upper(self):
        lower, upper = self.tilted_candy_on_ear_case()
        lower = replace(lower, normal_spread_deg=20., axis_spread_deg=float("inf"),
                        position_spread_mm=10., width_spread_mm=8.)
        analysis = analyze_overlap(scene(lower, upper), 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertEqual(("candy_can",), analysis.candidates)

    def test_unstable_upper_is_still_rejected_and_reports_the_exceeded_metric(self):
        lower, upper = self.tilted_candy_on_ear_case()
        upper = replace(upper, normal_spread_deg=20.)
        observation = replace(scene(lower, upper), scan_detections=[
            SimpleNamespace(label=lower.label), SimpleNamespace(label=upper.label)])
        analysis = analyze_overlap(observation, 0.)
        self.assertEqual("uncertain", analysis.state)
        self.assertEqual((), analysis.candidates)
        self.assertIn("candy_can", analysis.reason)
        self.assertIn("표면 방향 변동 20.0도 > 5도", analysis.reason)

    def test_original_accepted_clear_scene_uses_original_stability_result(self):
        lower = replace(surface("ear_phone_case", (80., 100., 22.)), normal_spread_deg=20.,
                        axis_spread_deg=float("inf"), position_spread_mm=10., width_spread_mm=8.)
        other = surface("candy_can", (230., 200., 20.))
        observation = replace(scene(lower, other), scan_detections=[
            SimpleNamespace(label=lower.label), SimpleNamespace(label=other.label)])
        analysis = analyze_overlap(observation, 0.)
        self.assertEqual("clear", analysis.state)
        self.assertFalse(analysis.reason)

    def test_one_or_some_classes_can_use_normal_path(self):
        analysis = analyze_overlap(scene(surface(), surface("lip_balm", (250., 150., 18.))), 0.)
        self.assertEqual("clear", analysis.state)
        self.assertEqual(2, len(analysis.poses))

    def test_full_stack_selects_top_and_blocks_lower(self):
        analysis = analyze_overlap(scene(surface(), surface("lip_balm", (150., 150., 35.))), 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertEqual(("lip_balm",), analysis.candidates)

    def test_partly_supported_tilt_is_included(self):
        top_z = 17 + 20 * np.cos(np.deg2rad(15)) + 20 * np.sin(np.deg2rad(15))
        analysis = analyze_overlap(scene(surface(), surface("candy_can", (150., 150., top_z), tilt=15)), 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertEqual(("candy_can",), analysis.candidates)
        self.assertAlmostEqual(np.cos(np.deg2rad(15)), analysis.poses["candy_can"].normal[2], places=5)

    def test_fully_hidden_lower_is_not_invented(self):
        analysis = analyze_overlap(scene(surface("lip_balm", (150., 150., 35.))), 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertEqual(("lip_balm",), analysis.labels)

    def test_occluded_lower_geometry_does_not_discard_valid_top(self):
        lower = surface(fraction=-.3)
        top = surface("lip_balm", (140., 150., 35.))
        analysis = analyze_overlap(scene(lower, top), 0.)
        self.assertEqual("overlap", analysis.state)
        self.assertIn("lip_balm", analysis.candidates)

    def test_missing_depth_never_means_empty(self):
        observation = replace(scene(), issues=("물체 깊이 없음",))
        self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)

    def test_unlabelled_foreground_is_not_empty(self):
        observation = replace(scene(), unlabelled_foreground=True)
        self.assertEqual("uncertain", analyze_overlap(observation, 0.).state)

    def test_duplicate_class_and_unstable_normal_are_not_normal(self):
        self.assertEqual("uncertain", analyze_overlap(scene(surface(), surface()), 0.).state)
        moving = replace(surface(), normal_spread_deg=20.)
        self.assertEqual("uncertain", analyze_overlap(scene(moving), 0.).state)

    def test_overlapping_at_same_height_is_ambiguous(self):
        analysis = analyze_overlap(scene(surface(), surface("lip_balm", (150., 150., 17.))), 0.)
        self.assertEqual("uncertain", analysis.state)

    def test_box_sat_handles_tilt_and_touching(self):
        box = box_corners(np.array([-10., -20., -5.]), np.array([10., 20., 5.]))
        tilt = Rotation.from_euler("y", 15., degrees=True).apply(box)
        self.assertTrue(boxes_intersect(box, tilt))
        self.assertFalse(boxes_intersect(box, box + [0., 0., 10.]))
        self.assertFalse(boxes_intersect(box, box + [40., 0., 0.]))


class GraspTests(unittest.TestCase):
    def test_depth_limit_uses_actual_surface_instead_of_assuming_representative_is_on_it(self):
        from lab_entry import tcp_for_contact
        pose = estimate_item_pose(surface("candy_can", (150., 150., 20.)))
        center = np.array([150., 150., 35.])
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth,
                               table_z=0., source_xyz=center)
        expected_depth = item_grasp_depth(35., 0., -10.)
        np.testing.assert_allclose(plan.pick, tcp_for_contact(center, plan.pick[3:], -expected_depth))
        self.assertAlmostEqual(6., plan.pick[2])

    def test_true_upper_grasp_stays_above_support_for_different_representative_offsets(self):
        pose = estimate_item_pose(surface("candy_can", (150., 150., 38.)))
        for offset in (-5., 0., 15.):
            with self.subTest(offset=offset):
                center = pose.top + pose.normal * offset
                plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth,
                                       table_z=0., source_xyz=center)
                self.assertAlmostEqual(24., plan.pick[2])  # 상부 물품 하단 18 mm에서 기존 손끝 여유 6 mm
                self.assertGreater(plan.pick[2], 18.)

    def plan(self, item):
        return make_grasp_plan(estimate_item_pose(item), [0., 180., 0.], 42., -10., item_grasp_depth)

    def test_legacy_depth_is_limited_to_avoid_penetrating_upper_item(self):
        plan = self.plan(surface("lip_balm", (150., 150., 35.)))
        self.assertEqual(item_grasp_depth(18., 0., -10.), plan.depth_mm)
        self.assertGreater(plan.pick[2], 17.)
        self.assertLessEqual(plan.opening_mm, 110.)

    def test_original_depth_function_receives_observed_height_and_table(self):
        from lab_entry import tcp_for_contact
        pose = estimate_item_pose(surface("lip_balm", (150., 150., 40.), tilt=20.))
        depth = Mock(return_value=9.)
        source = np.array([151., 149., 39.])
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., depth,
                               table_z=7., source_xyz=source)
        depth.assert_called_once_with(39., 7., -10.)
        np.testing.assert_allclose(plan.pick, tcp_for_contact(source, plan.pick[3:], -9.))

    def test_tilt_then_vertical_lift_then_align_preserves_object_pose(self):
        item = surface("lip_balm", (150., 150., 40.), tilt=20.)
        pose, plan = estimate_item_pose(item), self.plan(item)
        grip = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True)
        aligned = Rotation.from_euler("ZYZ", plan.aligned[3:], degrees=True)
        np.testing.assert_allclose(grip.apply([0., 0., 1.]), -pose.normal, atol=1e-6)
        np.testing.assert_allclose(plan.lift[:2], plan.pick[:2])
        np.testing.assert_allclose(plan.lift[3:], plan.pick[3:])
        np.testing.assert_allclose(plan.lift[:3], plan.aligned[:3])
        np.testing.assert_allclose(aligned.apply([0., 0., 1.]), [0., 0., -1.], atol=1e-6)
        np.testing.assert_allclose(grip.apply(plan.object_in_tcp) + plan.pick[:3], pose.vertices, atol=1e-6)
        self.assertAlmostEqual(18., np.ptp(plan.stored_vertices[:, 2]), places=5)

    def test_existing_mesh_loads_and_opening_changes_finger_positions(self):
        geometry = RG2Geometry()
        closed, opened = list(geometry.boxes(0.)), list(geometry.boxes(110.))
        self.assertEqual(7, len(closed))
        self.assertFalse(np.allclose(closed[-1][2], opened[-1][2]))
        for _, rotation, _, low, high in opened:
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            self.assertTrue((high > low).all())

    def test_floor_and_neighbor_guard_rejects_interference(self):
        item = surface("lip_balm", (150., 150., 35.))
        observation = scene(item)
        analysis = analyze_overlap(observation, 0.)
        plan, geometry = self.plan(item), RG2Geometry()
        with self.assertRaises(TrayUncertain):
            check_grasp_clearance(plan, observation, analysis, 100., geometry)
        blocked = replace(observation, points=np.vstack((observation.points, plan.pick[:3])),
                          point_labels=np.concatenate((observation.point_labels, ["obstacle"])))
        # 손끝 중앙점은 손가락 사이이므로 본체 내부 점으로 대체한다.
        _, rot, offset, low, high = list(geometry.boxes(plan.opening_mm))[0]
        center = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True).apply(rot @ ((low + high) / 2) + offset) + plan.pick[:3]
        blocked = replace(blocked, points=np.vstack((blocked.points, center)), point_labels=np.concatenate((blocked.point_labels, ["obstacle"])))
        with self.assertRaises(TrayUncertain):
            check_grasp_clearance(plan, blocked, analysis, 0., geometry)

    def test_valid_top_of_stack_has_clear_gripper_path(self):
        lower, upper = surface(), surface("lip_balm", (150., 150., 35.))
        observation = scene(lower, upper)
        analysis = analyze_overlap(observation, 0.)
        self.assertTrue(check_grasp_clearance(self.plan(upper), observation, analysis, 0., RG2Geometry()))

    def test_supported_tilt_has_clear_lift_and_air_alignment(self):
        top_z = 17 + 20 * np.cos(np.deg2rad(15)) + 20 * np.sin(np.deg2rad(15))
        lower, upper = surface(), surface("candy_can", (150., 150., top_z), tilt=15.)
        observation = scene(lower, upper)
        analysis = analyze_overlap(observation, 0.)
        self.assertTrue(check_grasp_clearance(self.plan(upper), observation, analysis, 0., RG2Geometry()))


if __name__ == "__main__":
    unittest.main()
