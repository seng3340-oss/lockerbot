"""진단만 추가하고 원본 스캔/파지 조건은 보존하는 회귀. 장비·모델은 Mock."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
import numpy as np
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
from lab_entry import item_grasp_depth
from lab_entry_vision import LabVisionTimeout
from test_lab_tray_dispatch_regressions import camera_scene
from test_lab_tray_observation import CALIBRATION, TEACHING as CAMERA_CORNERS

CAMERA_TEACHING = {**CAMERA_CORNERS, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}
from lab_tray_flow import store_tray
from lab_tray_overlap import estimate_item_pose
from lab_tray_types import TrayUncertain, TrayPolicy
from test_lab_tray_flow import FakeExecutor, TEACHING
from test_lab_tray_overlap import scene, surface
from native_source_baseline import verify_native_sources


class DiagnosticsTests(unittest.TestCase):
    def run_flow(self, observations, *, executor=None):
        vision, dialog, normal = Mock(), Mock(), Mock()
        normal.return_value = None  # 원본 정상 수납 콜백의 legacy 반환 계약.
        vision.observe_tray.side_effect = observations
        dialog.wait_for_rearrangement.return_value = 'timeout'
        executor = executor or FakeExecutor()
        output = io.StringIO()
        with patch('lab_tray_flow.time.sleep'), redirect_stdout(output):
            result = store_tray(vision, Mock(), None, TEACHING, dialog, executor,
                                normal, item_grasp_depth, -10.)
        return result, executor, vision, dialog, normal, output.getvalue()

    def test_four_scan_timeouts_finish_as_technical_hold_without_rearrangement(self):
        errors = [LabVisionTimeout('only 3/8 still frames within 15.0s') for _ in range(4)]
        result, executor, vision, dialog, normal, output = self.run_flow(errors)
        self.assertEqual(4, vision.observe_tray.call_count)
        self.assertFalse(result.complete)
        self.assertIn('3/8', result.reason)
        self.assertIn('기술', result.reason)
        dialog.wait_for_rearrangement.assert_not_called()
        normal.assert_not_called()
        self.assertFalse(any(isinstance(e, tuple) and e[0] == 'execute' for e in executor.events))
        for index in range(1, 5):
            self.assertIn(f'{index}/4', output)

    def test_timeout_after_upper_preserves_record_and_remaining_item(self):
        stack = scene(surface(), surface('lip_balm', (150., 150., 35.)))
        errors = [LabVisionTimeout('only 3/8 still frames within 15.0s') for _ in range(4)]
        result, _, vision, dialog, _, _ = self.run_flow([stack, *errors])
        self.assertEqual(5, vision.observe_tray.call_count)
        self.assertEqual(('lip_balm',), result.stored)
        self.assertEqual(('car_key',), result.deferred)
        self.assertFalse(result.complete)
        dialog.wait_for_rearrangement.assert_not_called()

    def test_attempt_diagnostic_output_failure_does_not_replace_scan_result_or_timeout(self):
        def output(*args, **kwargs):
            if args and str(args[0]).startswith('[트레이 관측 시도'):
                raise BrokenPipeError('diagnostic pipe closed')
        cases = ([scene(surface())], [LabVisionTimeout('only 3/8 still frames within 15.0s') for _ in range(4)])
        for observations in cases:
            with self.subTest(timeout=isinstance(observations[0], Exception)), \
                    patch('lab_tray_flow.print', side_effect=output, create=True):
                result, _, vision, dialog, normal, _ = self.run_flow(observations)
            if isinstance(observations[0], Exception):
                self.assertEqual(4, vision.observe_tray.call_count)
                self.assertIn('기술', result.reason)
                normal.assert_not_called()
            else:
                self.assertEqual(1, vision.observe_tray.call_count)
                normal.assert_called_once()
            dialog.wait_for_rearrangement.assert_not_called()

    def test_shape_uncertainty_keeps_existing_rearrangement(self):
        observation = replace(scene(surface()), issues=('shape mismatch',))
        result, _, _, dialog, _, _ = self.run_flow([observation])
        self.assertFalse(result.complete)
        dialog.wait_for_rearrangement.assert_called_once_with('shape mismatch', timeout=120.)

    def test_timeout_while_held_does_not_close_or_release_or_prompt(self):
        executor = FakeExecutor()
        executor.in_hand = True
        original_record = executor.record
        vision, dialog = Mock(), Mock()
        vision.observe_tray.side_effect = LabVisionTimeout('only 3/8 still frames within 15.0s')
        with patch('lab_tray_flow.time.sleep'), redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError):
                store_tray(vision, Mock(), None, TEACHING, dialog, executor, Mock(), item_grasp_depth, -10.)
        self.assertNotIn('close', executor.events)
        self.assertNotIn('park', executor.events)
        dialog.wait_for_rearrangement.assert_not_called()
        original_record.assert_not_called()

    def observed(self, kind, diagnostics):
        vision, robot, found, _ = camera_scene(kind)
        read = vision._read
        vision._read = Mock(side_effect=read)
        model = SimpleNamespace(names=vision._item_model.names, predict=Mock(return_value=found))
        vision._item_model = model
        common = vision.scan_items
        containers = []
        def scan(*args, **kwargs):
            result = common(*args, **kwargs)
            containers.append(result)
            return result
        output = io.StringIO()
        with patch.object(vision, 'scan_items', side_effect=scan) as scan_mock, \
                patch('lab_entry_vision._predict', side_effect=lambda m, image, **kw: m.predict(image, **kw)), \
                redirect_stdout(output):
            observation = vision.observe_tray(robot, CALIBRATION, CAMERA_TEACHING, diagnostics=diagnostics)
        return observation, vision, robot, model, scan_mock, containers, output.getvalue()

    def test_diagnostics_preserve_clear_and_overlap_counts_objects_and_outputs(self):
        for kind in ('normal_multi', 'tilted_stack'):
            with self.subTest(kind=kind):
                before = self.observed(kind, False)
                after = self.observed(kind, True)
                self.assertEqual(before[0].scan_detections, after[0].scan_detections)
                self.assertEqual(before[0].overlap_detected, after[0].overlap_detected)
                self.assertEqual(before[0].overlap_relations, after[0].overlap_relations)
                self.assertIs(before[5][0], before[0].scan_detections)
                self.assertIs(after[5][0], after[0].scan_detections)
                for row in (before, after):
                    self.assertEqual(1, row[4].call_count)
                    self.assertEqual(8, row[1]._read.call_count)
                    self.assertEqual(8, row[3].predict.call_count)
                    self.assertEqual(16, row[2].flange.call_count)
                    self.assertEqual(8, row[1]._preview.call_count)
                    self.assertEqual(15., row[4].call_args.kwargs['timeout'])
                    self.assertEqual(8, row[4].call_args.kwargs['samples'])
                for old_call, new_call in zip(before[3].predict.call_args_list, after[3].predict.call_args_list):
                    self.assertEqual(old_call.kwargs, new_call.kwargs)
                    np.testing.assert_array_equal(old_call.args[0], new_call.args[0])
                report = after[1]._last_tray_scan_diagnostics
                self.assertEqual(8, report['completed_frames'])
                self.assertEqual(0, report['stationary_rejected'])

    def test_diagnostics_do_not_extend_timeout_or_reduce_samples(self):
        for diagnostics in (False, True):
            with self.subTest(diagnostics=diagnostics):
                vision, robot, found, _ = camera_scene('normal_multi')
                now = [0.]
                read = vision._read
                def captured_read():
                    now[0] += 1.
                    return read()
                def predict(*args, **kwargs):
                    now[0] += 5.
                    return found
                vision._read = Mock(side_effect=captured_read)
                vision._item_model = SimpleNamespace(names=vision._item_model.names, predict=Mock(side_effect=predict))
                with patch('lab_entry_vision.time.monotonic', side_effect=lambda: now[0]), \
                        patch('lab_entry_vision._predict', side_effect=lambda m, image, **kw: m.predict(image, **kw)), \
                        redirect_stdout(io.StringIO()):
                    with self.assertRaisesRegex(LabVisionTimeout, 'only 3/8 still frames within 15.0s'):
                        vision.observe_tray(robot, CALIBRATION, CAMERA_TEACHING, diagnostics=diagnostics)
                self.assertEqual(3, vision._read.call_count)
                self.assertEqual(3, vision._item_model.predict.call_count)
                self.assertEqual(6, robot.flange.call_count)

    def test_model_failure_identity_survives_diagnostics_proxy(self):
        error = RuntimeError('fake model failure')
        vision, robot, _, _ = camera_scene('normal_multi')
        vision._item_model = SimpleNamespace(names=vision._item_model.names, predict=Mock(side_effect=error))
        with patch('lab_entry_vision._predict', side_effect=lambda m, image, **kw: m.predict(image, **kw)), \
                redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError) as caught:
                vision.observe_tray(robot, CALIBRATION, CAMERA_TEACHING, diagnostics=True)
        self.assertIs(error, caught.exception)
        self.assertEqual(1, vision._item_model.predict.call_count)

    def test_stationary_drop_counts_observed_pose_pair_without_extra_calls(self):
        from test_lab_tray_observation import virtual_camera
        vision, robot, found, _ = virtual_camera()
        poses = [[0.] * 6, [1., 0., 0., 0., 0., 0.]] + [[0.] * 6 for _ in range(16)]
        robot.flange.side_effect = poses
        vision._tracker.angular_error = Mock(return_value=0.)
        read = vision._read
        vision._read = Mock(side_effect=read)
        vision._item_model = SimpleNamespace(names=vision._item_model.names, predict=Mock(return_value=found))
        with patch('lab_entry_vision._predict', side_effect=lambda m, image, **kw: m.predict(image, **kw)), \
                redirect_stdout(io.StringIO()):
            observation = vision.observe_tray(robot, CALIBRATION, CAMERA_TEACHING, diagnostics=True)
        self.assertTrue(observation.scan_detections)
        self.assertEqual(18, robot.flange.call_count)
        self.assertEqual(8, vision._tracker.angular_error.call_count)
        self.assertEqual(9, vision._read.call_count)
        self.assertEqual(8, vision._item_model.predict.call_count)
        report = vision._last_tray_scan_diagnostics
        self.assertEqual(1, report['stationary_rejected'])
        self.assertEqual(8, report['stationary_passed'])
        self.assertEqual(8, report['completed_frames'])

    def test_model_proxy_preserves_identity_attributes_arguments_and_failure(self):
        from lab_tray_vision import _ModelCapture, _ScanDiagnostics
        payload, image = object(), object()
        names = {0: 'candy_can'}
        model = SimpleNamespace(names=names, predict=Mock(return_value=payload))
        diagnostic = _ScanDiagnostics()
        proxy = _ModelCapture(model, diagnostic)
        self.assertIs(names, proxy.names)
        self.assertIs(payload, proxy.predict(image, device=None, imgsz=640, conf=.6))
        model.predict.assert_called_once_with(image, device=None, imgsz=640, conf=.6)
        error = RuntimeError('model backend failed')
        model.predict.side_effect = error
        with self.assertRaises(RuntimeError) as caught:
            proxy.predict(image, device=None, imgsz=640, conf=.6)
        self.assertIs(error, caught.exception)
        report = diagnostic.report(error)
        self.assertEqual(2, report['calls']['model_predict_s'])
        self.assertGreaterEqual(report['seconds']['model_predict_s'], 0.)
        self.assertEqual(str(error), report['reason'])

    def test_dimension_diagnostic_reports_actual_values_without_rejecting_nominal_face(self):
        sample = surface('candy_can', (150., 150., 20.), fraction=-.5)
        self.assertEqual(.25, TrayPolicy().dimension_tolerance)
        pose = estimate_item_pose(sample)
        diagnostic = pose.size_diagnostic
        self.assertEqual((40., 76., 20.), (pose.width, pose.length, pose.thickness))
        self.assertAlmostEqual(10., diagnostic['width_mm'], places=4)
        self.assertAlmostEqual(76., diagnostic['length_mm'], places=4)
        self.assertEqual(40., diagnostic['face_width_mm'])
        self.assertEqual(76., diagnostic['face_length_mm'])
        self.assertAlmostEqual(.75, diagnostic['ratio_error'], places=4)
        self.assertEqual(.25, diagnostic['tolerance'])
        self.assertEqual(len(sample.points), diagnostic['points'])
        self.assertGreater(diagnostic['surface_points'], 2)
        self.assertLessEqual(diagnostic['surface_points'], len(sample.points))
        self.assertGreaterEqual(diagnostic['rms_mm'], 0.)
        self.assertAlmostEqual(0., diagnostic['tilt_deg'], places=4)
        self.assertFalse(diagnostic['dimension_match'])

    def test_original_scan_source_and_camera_source_remain_exact(self):
        root = Path(__file__).resolve().parents[2]
        # 최신 완성본의 고정 Git 객체를 독립 추출한 명세와 비교한다.
        # 현재 HEAD/origin/main이나 실행 중인 파일 자체에서 기대값을 만들지 않는다.
        verify_native_sources(root)


if __name__ == '__main__':
    unittest.main()
