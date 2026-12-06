"""A 중심/법선과 B 크기 검증/반사 보완의 비교 회귀. 합성 자료·Mock만 사용합니다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
import os
import subprocess
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
from lab_entry import item_grasp_depth, LabMotion
from lab_tray_types import TrayUncertain
from lab_tray_overlap import estimate_item_pose, fit_surface, analyze_overlap
from lab_tray_grasp import make_grasp_plan
from lab_tray_original import overlap_execution_poses
from lab_tray_flow import store_tray
from test_lab_tray_reflection import partial_depth_sample
from test_lab_tray_flow import FakeExecutor
from test_lab_tray_nominal_face import TEACHING, original_body_fixture
from test_lab_tray_observation import CALIBRATION, virtual_camera


def camera_observation(method, *, missing_boundary=False, missing_all=False):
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
    if missing_all:
        depth[boundary[:, 1], boundary[:, 0]] = 0.
    elif missing_boundary:
        depth[boundary[0, 1], boundary[0, 0]] = 0.
    found = [{'label': 'candy_can', 'conf': .95, 'mask': mask}]
    read = vision._read
    vision._read = Mock(side_effect=read)
    with patch('lab_entry_vision._predict', return_value=found) as predict, redirect_stdout(io.StringIO()):
        observation = vision.observe_tray(robot, CALIBRATION, TEACHING, method=method)
    assert vision._read.call_count == predict.call_count == 8
    return observation, robot


class MethodComparisonTests(unittest.TestCase):
    def test_thin_launchers_show_shared_help_and_reject_mode_override(self):
        root = Path(__file__).resolve().parents[2]
        env = dict(os.environ, LOCKERBOT_LAB_PYTHON=sys.executable)
        for short, method in (('center', 'center_normal'), ('reflection', 'reflection')):
            with self.subTest(method=method):
                path = root / 'scripts' / f'run_lab_tray_{short}_test.sh'
                self.assertIn(f'--tray-method {method}', path.read_text())
                help_result = subprocess.run(['bash', str(path), '--help'], env=env,
                                             capture_output=True, text=True, timeout=15.)
                self.assertEqual(0, help_result.returncode, help_result.stderr)
                self.assertIn('--tray-method', help_result.stdout)
                for override in ('center_normal', 'reflection'):
                    rejected = subprocess.run(['bash', str(path), '--tray-method', override, '--help'],
                                              env=env, capture_output=True, text=True, timeout=5.)
                    self.assertEqual(2, rejected.returncode)
                    self.assertIn(method, rejected.stderr)

    def test_actual_entry_records_and_prints_selected_mode_with_mocked_devices_only(self):
        import lab_tray_test as entry
        from test_lab_tray_hardware_entry import HardwareEntryTests
        original_parser = entry.parser
        for method in ('center_normal', 'reflection'):
            with self.subTest(method=method):
                def parser():
                    value = original_parser()
                    value.set_defaults(tray_method=method)
                    return value
                output = io.StringIO()
                with patch.object(entry, 'parser', side_effect=parser), redirect_stdout(output):
                    state = HardwareEntryTests().run_hardware_entry()
                self.assertEqual(method, state.flow.call_args.kwargs['method'])
                for event in state.events:
                    if event['event'] in ('started', 'stored', 'finished'):
                        self.assertEqual(method, event['method'])
                started = next(e for e in state.events if e['event'] == 'started')
                self.assertEqual(method, started['options']['tray_method'])
                self.assertEqual(20., started['offset_mm'])
                self.assertEqual(8, started['samples'])
                self.assertEqual(15., started['scan_timeout_s'])
                self.assertIn(f'[트레이 시험 방식] {method}', output.getvalue())

    def test_b_success_validates_size_without_changing_a_position_or_nominal_motion(self):
        sample, _, _ = partial_depth_sample()
        sample = replace(sample, center=sample.center + [3., 1., 0.])
        a = estimate_item_pose(sample, method='center_normal')
        b = estimate_item_pose(sample, method='reflection')
        self.assertEqual('reflection_rays', b.size_method)
        self.assertEqual((40., 76., 20.), (a.width, a.length, a.thickness))
        self.assertEqual((a.width, a.length, a.thickness), (b.width, b.length, b.thickness))
        for field in ('top', 'normal', 'closing', 'vertices', 'footprint'):
            np.testing.assert_allclose(getattr(a, field), getattr(b, field), atol=1e-10)
        plans = [make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=sample.center) for pose in (a, b)]
        self.assertEqual(plans[0].depth_mm, plans[1].depth_mm)
        self.assertEqual(plans[0].opening_mm, plans[1].opening_mm)
        self.assertEqual(plans[0].pick, plans[1].pick)
        self.assertEqual(overlap_execution_poses(plans[0]), overlap_execution_poses(plans[1]))
        np.testing.assert_array_equal(plans[0].stored_vertices, plans[1].stored_vertices)

    def test_b_dense_pass_uses_depth_validation_without_requiring_reflection_boundary(self):
        sample, _, _ = partial_depth_sample(full=True)
        sample = replace(sample, boundary_points=None)
        pose = estimate_item_pose(sample, method='reflection')
        self.assertEqual('reflection_depth', pose.size_method)
        self.assertEqual((40., 76., 20.), (pose.width, pose.length, pose.thickness))

    def test_b_does_not_fall_back_to_a_for_missing_side_depth_occlusion_or_bad_plane(self):
        sample, center, rotation = partial_depth_sample()
        top, side = sample.boundary_points, sample.boundary_points - rotation.apply([0., 0., 20.])
        local = rotation.inv().apply(top - center)
        local[:, 0] = np.minimum(local[:, 0], 10.)
        clipped = rotation.apply(local) + center
        wrong_center, normal, points, rms = fit_surface(sample.points)
        broken = top.copy()
        broken[0] += [80., 0., -40.]
        cases = {
            'all_boundary_missing': (replace(sample, boundary_points=np.full_like(top, np.nan)), None),
            'side_boundary_missing': (replace(sample, boundary_rays=np.vstack((top, side)) - sample.ray_origin,
                                               boundary_points=np.vstack((top, np.full_like(side, np.nan)))), None),
            'side_plane': (replace(sample, boundary_rays=np.vstack((top, side)) - sample.ray_origin,
                                  boundary_points=np.vstack((top, side))), None),
            'occluded_mask': (replace(sample, boundary_rays=clipped - sample.ray_origin, boundary_points=clipped), None),
            'wrong_plane': (sample, (wrong_center + normal * 20., normal, points, rms)),
            'broken_rgb_outline': (replace(sample, boundary_rays=broken - sample.ray_origin, boundary_points=broken), None),
        }
        for name, (value, fitted) in cases.items():
            with self.subTest(name=name):
                # A의 명목 모델 사용과 B의 추가 크기 승인 여부는 서로 독립입니다.
                a = estimate_item_pose(value, method='center_normal')
                self.assertEqual((40., 76., 20.), (a.width, a.length, a.thickness))
                with self.assertRaises(TrayUncertain):
                    estimate_item_pose(value, method='reflection', **({'fitted': fitted} if fitted is not None else {}))

    def test_runtime_b_missing_boundary_is_uncertain_and_never_calls_normal_or_grasp(self):
        for missing_all in (False, True):
            with self.subTest(missing_all=missing_all):
                observation, robot = camera_observation('reflection', missing_boundary=True, missing_all=missing_all)
                self.assertEqual('reflection', observation.method)
                self.assertEqual('uncertain', analyze_overlap(observation, 0.).state)
                vision, dialog, normal = Mock(), Mock(), Mock()
                vision.observe_tray.return_value = observation
                dialog.wait_for_rearrangement.return_value = 'timeout'
                executor = FakeExecutor()
                with patch('lab_tray_flow.time.sleep'), redirect_stdout(io.StringIO()):
                    result = store_tray(vision, robot, None, TEACHING, dialog, executor, normal,
                                        item_grasp_depth, -10., method='reflection')
                normal.assert_not_called()
                self.assertFalse(result.complete)
                self.assertEqual(('candy_can',), result.deferred)
                self.assertFalse(any(isinstance(e, tuple) and e[0] == 'execute' for e in executor.events))

    def test_both_modes_call_original_body_once_with_identical_command_and_store_height(self):
        runs = []
        for method in ('center_normal', 'reflection'):
            observation, robot = camera_observation(method)
            empty = replace(observation, items=(), detected_labels=(), scan_detections=[],
                            points=np.empty((0, 3)), point_labels=np.array([], dtype=str),
                            overlap_detected=False, overlap_relations=(), issues=())
            owner, events = original_body_fixture()
            vision, dialog, normal = Mock(), Mock(), Mock()
            vision.observe_tray.side_effect = [observation, empty]
            original = LabMotion.store_items_planned
            with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                    patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
                result = store_tray(vision, owner.motion.robot, None, owner.motion.teaching,
                                    dialog, owner, normal, item_grasp_depth, -10., method=method)
            self.assertTrue(result.complete)
            self.assertEqual(('candy_can',), result.stored)
            self.assertEqual(1, body.call_count)
            self.assertEqual(2, vision.observe_tray.call_count)
            normal.assert_not_called()
            dialog.wait_for_rearrangement.assert_not_called()
            self.assertEqual(620, owner.motion.open_for_item.call_args.args[0])
            runs.append(([call.args[0] for call in owner.motion.line.call_args_list], owner.motion.lower_to_place.call_args.args[0]))
        for a, b in zip(runs[0][0], runs[1][0]):
            np.testing.assert_allclose(a, b, atol=1e-9)
        np.testing.assert_allclose(runs[0][1], runs[1][1], atol=1e-9)

    def test_both_runtime_modes_reuse_same_scan_and_accept_supported_upper(self):
        a, _ = camera_observation('center_normal')
        b, _ = camera_observation('reflection')
        self.assertEqual(a.scan_detections, b.scan_detections)
        self.assertTrue(a.overlap_detected)
        self.assertTrue(b.overlap_detected)
        self.assertEqual(a.overlap_relations, b.overlap_relations)
        self.assertEqual('overlap', analyze_overlap(a, 0.).state)
        self.assertEqual('overlap', analyze_overlap(b, 0.).state)
        self.assertEqual('center_normal', a.method)
        self.assertEqual('reflection', b.method)


if __name__ == '__main__':
    unittest.main()
