"""반사성 깊이 누락 보조 경로의 조건부 회귀. 합성 점/프레임만 사용합니다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
from unittest.mock import Mock, patch
import unittest

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
from lab_tray_types import SurfaceSample, TrayUncertain
from lab_tray_overlap import estimate_item_pose, fit_surface, analyze_overlap
from lab_tray_flow import store_tray
from lab_entry import item_grasp_depth
from test_lab_tray_flow import FakeExecutor, TEACHING as FLOW_TEACHING
from lab_tray_grasp import make_grasp_plan
from lab_tray_original import overlap_execution_poses
from lab_entry import tcp_for_contact
from test_lab_tray_overlap import surface
from test_lab_tray_observation import virtual_camera, TEACHING


def partial_depth_sample(*, full=False):
    rotation = Rotation.from_euler('y', 20., degrees=True)
    center, origin = np.array([150., 150., 50.]), np.array([150., 150., 500.])
    xs = np.linspace(-20., 20. if full else -10., 31)
    x, y = np.meshgrid(xs, np.linspace(-38., 38., 41))
    points = rotation.apply(np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))) + center
    # 전체 외곽의 실제 깊이는 있고 내부 깊이만 누락된 합성 조건입니다.
    edges = []
    for x in np.linspace(-20., 20., 41):
        edges.extend(([x, -38., 0.], [x, 38., 0.]))
    for y in np.linspace(-38., 38., 77)[1:-1]:
        edges.extend(([-20., y, 0.], [20., y, 0.]))
    boundary = rotation.apply(np.array(edges)) + center
    sample = SurfaceSample('candy_can', center.copy(), points, origin, boundary - origin,
                           boundary_points=boundary.copy())
    return sample, center, rotation


# 사용자 확정 방향은 넓은 면 명목 치수 사용입니다.
# 이전 반사 fallback 계약의 회귀는 삭제하지 않고 실행을 보류해 비교/복구용으로 보관합니다.
@unittest.skip("넓은 면 고정 치수 설계로 전환: 이전 반사 fallback 회귀 보관")
class ReflectionTests(unittest.TestCase):
    def test_holes_recover_size_only_with_full_measured_boundary_and_explicit_optin(self):
        sample, center, rotation = partial_depth_sample()
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample)
        pose = estimate_item_pose(sample, allow_reflection=True)
        self.assertNotEqual('depth', pose.size_method)
        self.assertAlmostEqual(40., pose.width, places=4)
        self.assertAlmostEqual(76., pose.length, places=4)
        np.testing.assert_allclose(pose.top, center, atol=1e-4)
        np.testing.assert_allclose(pose.normal, rotation.apply([0., 0., 1.]), atol=1e-8)

    def test_all_boundary_depth_missing_is_not_restored_by_known_size(self):
        sample, _, _ = partial_depth_sample()
        sample = replace(sample, boundary_points=np.full_like(sample.boundary_points, np.nan))
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, allow_reflection=True)

    def test_only_top_part_supported_does_not_validate_missing_side_boundary(self):
        sample, center, rotation = partial_depth_sample()
        top = sample.boundary_points
        # 윗면 경계는 남지만 RGB 외곽의 옆면 부분에 깊이가 없는 반례입니다.
        side = top - rotation.apply([0., 0., 20.])
        rays = np.vstack((top, side)) - sample.ray_origin
        measured = np.vstack((top, np.full_like(side, np.nan)))
        sample = replace(sample, boundary_rays=rays, boundary_points=measured)
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, allow_reflection=True)

    def test_visible_side_plane_support_cannot_be_called_a_top_face(self):
        sample, _, rotation = partial_depth_sample()
        top = sample.boundary_points
        side = top - rotation.apply([0., 0., 20.])
        measured = np.vstack((top, side))
        sample = replace(sample, boundary_rays=measured - sample.ray_origin, boundary_points=measured)
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, allow_reflection=True)

    def test_occluded_thirty_mm_mask_cannot_fit_known_forty_mm_face(self):
        sample, center, rotation = partial_depth_sample()
        local = rotation.inv().apply(sample.boundary_points - center)
        local[:, 0] = np.minimum(local[:, 0], 10.)
        boundary = rotation.apply(local) + center
        sample = replace(sample, boundary_rays=boundary - sample.ray_origin, boundary_points=boundary)
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, allow_reflection=True)

    def test_wrong_plane_is_rejected_by_independent_measured_boundary(self):
        sample, _, _ = partial_depth_sample()
        point, normal, inliers, rms = fit_surface(sample.points)
        fitted = (point + normal * 20., normal, inliers, rms)
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, fitted=fitted, allow_reflection=True)

    def test_broken_rgb_outline_with_background_depth_is_rejected(self):
        sample, _, _ = partial_depth_sample()
        boundary = sample.boundary_points.copy()
        boundary[0] += [80., 0., -40.]
        sample = replace(sample, boundary_rays=boundary - sample.ray_origin, boundary_points=boundary)
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(sample, allow_reflection=True)

    def test_dense_valid_result_wins_even_when_boundary_metadata_is_unusable(self):
        sample, _, _ = partial_depth_sample(full=True)
        sample = replace(sample, boundary_points=np.full_like(sample.boundary_points, np.nan))
        before = estimate_item_pose(sample)
        after = estimate_item_pose(sample, allow_reflection=True)
        self.assertEqual('depth', after.size_method)
        self.assertEqual((before.width, before.length, before.thickness), (after.width, after.length, after.thickness))
        for field in ('top', 'normal', 'closing', 'vertices', 'footprint'):
            np.testing.assert_array_equal(getattr(before, field), getattr(after, field))

    def test_valid_fallback_reaches_confirmed_overlap_using_original_eight_frames(self):
        vision, robot, _, depth = virtual_camera(item=False)
        transform = vision._tracker.transform_points
        vision._tracker.transform_points = lambda points, *args: transform(points, *args) + [0., 0., 20.]
        depth[:] = 520.
        mask = np.zeros(depth.shape, np.uint8)
        mask[192:288, 295:346] = 255
        depth[mask > 0] = 0.
        depth[194:286, 297:332] = 480.
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        boundary = max(contours, key=cv2.contourArea).reshape(-1, 2)
        depth[boundary[:, 1], boundary[:, 0]] = 480.
        read = vision._read
        vision._read = Mock(side_effect=read)
        found = [{'label': 'candy_can', 'conf': .95, 'mask': mask}]
        with patch('lab_entry_vision._predict', return_value=found) as predict, redirect_stdout(io.StringIO()):
            original = vision.scan_items(robot, None)
        self.assertEqual(8, predict.call_count)
        vision._read.reset_mock()
        with patch('lab_entry_vision._predict', return_value=found) as predict, redirect_stdout(io.StringIO()):
            observation = vision.observe_tray(robot, None, TEACHING)
        self.assertEqual(8, vision._read.call_count)
        self.assertEqual(8, predict.call_count)
        self.assertEqual(original, observation.scan_detections)
        self.assertTrue(observation.overlap_detected)
        self.assertIn(('candy_can', None), observation.overlap_relations)
        self.assertFalse(observation.scan_error)

    def test_rejected_boundary_candidate_is_held_in_real_dispatch_not_sent_to_original_storage(self):
        for missing_all in (False, True):
            with self.subTest(missing_all=missing_all):
                vision, robot, _, depth = virtual_camera(item=False)
                transform = vision._tracker.transform_points
                vision._tracker.transform_points = lambda points, *args: transform(points, *args) + [0., 0., 20.]
                depth[:] = 520.
                mask = np.zeros(depth.shape, np.uint8)
                mask[192:288, 295:346] = 255
                depth[mask > 0] = 0.
                depth[194:286, 297:332] = 480.
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                boundary = max(contours, key=cv2.contourArea).reshape(-1, 2)
                depth[boundary[:, 1], boundary[:, 0]] = 480.
                bad = boundary if missing_all else boundary[:1]
                depth[bad[:, 1], bad[:, 0]] = 0.
                found = [{'label': 'candy_can', 'conf': .95, 'mask': mask}]
                with patch('lab_entry_vision._predict', return_value=found), redirect_stdout(io.StringIO()):
                    observation = vision.observe_tray(robot, None, TEACHING)
                self.assertEqual('uncertain', analyze_overlap(observation, 0.).state)
                fakevision, dialog, normal = Mock(), Mock(), Mock()
                fakevision.observe_tray.return_value = observation
                dialog.wait_for_rearrangement.return_value = 'timeout'
                executor = FakeExecutor()
                with patch('lab_tray_flow.time.sleep'), redirect_stdout(io.StringIO()):
                    result = store_tray(fakevision, robot, None, FLOW_TEACHING, dialog,
                                        executor, normal, item_grasp_depth, -10.)
                normal.assert_not_called()
                self.assertFalse(result.complete)
                self.assertEqual(('candy_can',), result.deferred)
                self.assertFalse(any(isinstance(e, tuple) and e[0] == 'execute' for e in executor.events))

    def test_size_support_does_not_replace_original_source_position_or_nominal_store_geometry(self):
        sample, _, _ = partial_depth_sample()
        pose = estimate_item_pose(sample, allow_reflection=True)
        source = sample.center + np.array([1., 2., 3.])
        depth = Mock(return_value=20.)
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., depth, source_xyz=source)
        depth.assert_called_once_with(float(source[2]), 0., -10.)
        np.testing.assert_allclose(plan.pick[:3], tcp_for_contact(source, plan.pick[3:], -plan.depth_mm)[:3])
        copies = [x.copy() for x in (plan.object_in_tcp, plan.stored_vertices, plan.footprint)]
        pick, lift, aligned = overlap_execution_poses(plan)
        axis = Rotation.from_euler('ZYZ', plan.pick[3:], degrees=True).apply([0., 0., 1.])
        np.testing.assert_allclose(np.subtract(pick[:3], plan.pick[:3]), axis * 20., atol=1e-12)
        self.assertEqual(plan.lift[2], lift[2])
        self.assertEqual(lift[:3], aligned[:3])
        self.assertAlmostEqual(6., -float(np.min(plan.stored_vertices[:, 2])), places=9)
        for before, after in zip(copies, (plan.object_in_tcp, plan.stored_vertices, plan.footprint)):
            np.testing.assert_array_equal(before, after)


if __name__ == '__main__':
    unittest.main()
