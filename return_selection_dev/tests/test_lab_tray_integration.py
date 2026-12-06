"""팀원용 모듈 연결 계약. 원본 본체를 실행하되 장비 입출력은 모두 Mock입니다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
import lab_entry as lab
from lab_entry_vision import LabVision, LabVisionTimeout, ItemDetection
import lab_drawer_space as space
import lab_tray_integration as api
from lab_tray_motion import TrayMotion
from lab_tray_grasp import make_grasp_plan
from lab_tray_overlap import estimate_item_pose
from lab_tray_original import overlap_execution_poses
from lab_tray_types import DIMENSIONS_MM, SurfaceSample, TrayObservation


# 모든 좌표/관절은 이 파일 안의 합성 시험 자료다. 실제 teaching에는 저장하지 않는다.
TEACHING = {'tray_corner_a': {'tcp': [0., 0., 0.]},
            'tray_corner_b': {'tcp': [300., 300., 0.]},
            'tray_pick_axis': {'tcp': [150., 150., 0., 0., 180., 0.]},
            'tray_scan': {'tcp': [150., 150., 250., 0., 180., 0.], 'joints': [0.] * 6}}


def session_fixture():
    motion = object.__new__(lab.LabMotion)
    motion.teaching = TEACHING
    motion.robot = Mock()
    motion.robot.tcp.return_value = ([150., 150., 250., 0., 180., 0.], 0)
    # 최신 본체의 손목 이동 비용 계산에도 실제 관절 자료 대신 숫자 Mock만 제공한다.
    motion.robot.camera_target_joints.side_effect = lambda *_: np.zeros(6)
    motion.wall_push, motion.place_gap_mm = False, 2.
    events = []
    for name in ('joint', 'taught', 'line', 'open_for_item', 'grip_item', 'lower_to_place',
                 'save_occupancy_image', 'save_observation', 'report_push_result', 'drawer'):
        setattr(motion, name, Mock(side_effect=lambda *a, _name=name, **kw: events.append((_name, a, kw))))
    motion.pose_reachable = Mock(return_value=True)
    floor = {'corners_base_mm': [[0., 0., 0.], [250., 0., 0.], [250., 160., 0.], [0., 160., 0.]],
             'observe_joints': [0.] * 6}
    x, y = np.meshgrid(np.arange(0., 251., 2.), np.arange(0., 161., 2.))
    ground = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    vision = Mock()
    vision.observe_drawer.return_value = space.DrawerObservation(ground, [], len(ground), 0, [])
    record = Mock(side_effect=lambda *a: events.append(('record', a, {})))
    owner = TrayMotion(motion, vision, None, {2: floor}, (2,), record)

    def surface(label, *, tilt=0., strip=False, center=(150., 150., 22.)):
        width, length, _ = DIMENSIONS_MM[label]
        xs = np.linspace(-width / 2, -width / 4 if strip else width / 2, 31)
        x, y = np.meshgrid(xs, np.linspace(-length / 2, length / 2, 41))
        points = Rotation.from_euler('y', tilt, degrees=True).apply(
            np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))) + center
        return SurfaceSample(label, np.asarray(center), points, np.array([150., 150., 500.]), np.empty((0, 3)))

    def scene(*items):
        points = np.vstack([*(s.points for s in items), ground])
        labels = np.concatenate([*(np.full(len(s.points), s.label) for s in items), np.full(len(ground), '')])
        return TrayObservation(tuple(items), points, labels, 42., 1.)

    upper = surface('candy_can', tilt=20., strip=True, center=(150., 150., 50.))
    lower = surface('ear_phone_case')
    moved = replace(lower, center=lower.center + [31., -17., 0.], points=lower.points + [31., -17., 0.])
    width, length, _ = DIMENSIONS_MM[moved.label]
    outline = ((-width / 2, -length / 2), (width / 2, -length / 2),
               (width / 2, length / 2), (-width / 2, length / 2))
    detection = ItemDetection(moved.label, tuple(moved.center), width, 27., outline, axis_period_deg=90.)
    stacked = scene(upper, lower)
    clear = replace(scene(moved), overlap_detected=False, scan_detections=[detection])
    return owner, events, stacked, clear, detection


class ModuleIntegrationTests(unittest.TestCase):
    def plain_camera(self):
        plain = object.__new__(LabVision)
        plain._lock, plain._closed = threading.RLock(), False
        plain._source = SimpleNamespace(intr=SimpleNamespace(fx=600., fy=600., cx=320., cy=240.))
        plain._tracker = SimpleNamespace(
            transform_points=lambda points, *_: np.asarray(points) @ np.diag([1., -1., -1.]) + [150., 150., 500.],
            angular_error=lambda *_: 0.)
        plain._item_model = SimpleNamespace(names=dict(enumerate(DIMENSIONS_MM)))
        plain._imgsz, plain._device = 640, 'cpu'
        plain._preview = Mock()
        image = np.zeros((480, 640, 3), np.uint8)
        depth = np.full((480, 640), 500., dtype=np.float32)
        mask = np.zeros(depth.shape, np.uint8)
        mask[194:287, 309:332] = 255
        depth[mask > 0] = 482.
        found = [{'label': 'lip_balm', 'mask': mask, 'conf': .9}]
        plain._read = lambda: (image, depth)
        robot = Mock()
        robot.flange.return_value = [150., 150., 500., 0., 180., 0.]
        robot.tcp.return_value = ([150., 150., 250., 0., 180., 0.], 0)
        return plain, robot, found

    def run_scenes(self, observations, *, callback=None, configure=None, normal_store=None):
        fixture, events, _, _, _ = session_fixture()
        if configure is not None:
            configure(fixture, events)
        vision = Mock(wraps=fixture.vision)
        sequence = iter(observations)
        def observe(*args, **kwargs):
            events.append(('rescan', (), kwargs))
            value = next(sequence)
            if isinstance(value, BaseException):
                raise value
            return value
        vision.observe_tray.side_effect = observe
        callback = callback if callback is not None else Mock(return_value='timeout')
        owners = []
        def owner(*args, **kwargs):
            value = TrayMotion(*args, **kwargs)
            owners.append(value)
            return value
        original = lab.LabMotion.store_items_planned
        context = (patch.object(lab.LabMotion, 'store_items_planned', autospec=True, side_effect=original),
                   patch.object(api, 'borrow_vision', return_value=vision),
                   patch('lab_tray_motion.TrayMotion', side_effect=owner),
                   patch('lab_entry.time.sleep'), patch('lab_tray_flow.time.sleep'))
        from contextlib import ExitStack
        with ExitStack() as stack:
            spies = [stack.enter_context(c) for c in context]
            stack.enter_context(redirect_stdout(io.StringIO()))
            result = api.run_entry_tray(
                motion=fixture.motion, vision=fixture.vision, calibration=None,
                teaching=fixture.motion.teaching, floors=fixture.floors, level_order=(2,),
                correction=-10., record=fixture.record, wait_rearrangement=callback,
                normal_store=normal_store)
        return result, fixture, owners[0], events, vision, callback, spies[0]

    def test_borrow_shares_original_resources_and_never_closes_them(self):
        vision, robot, _ = self.plain_camera()
        vision._vision = object()  # 원본 LabVision의 카드 기하 모듈 자리도 가리지 않는다.
        vision.close = Mock()
        borrowed = api.borrow_vision(vision)
        for name in ('_source', '_tracker', '_item_model', '_lock', '_vision'):
            self.assertIs(getattr(vision, name), getattr(borrowed, name))
        original_diagnostic = object()
        vision._last_tray_scan_diagnostics = original_diagnostic
        borrowed._last_tray_scan_diagnostics = {'completed_frames': 8}
        self.assertIs(original_diagnostic, vision._last_tray_scan_diagnostics)
        self.assertFalse(vision._closed)
        sentinel = object()
        with patch.object(vision, 'scan_items', return_value=sentinel) as scan:
            self.assertIs(sentinel, borrowed.scan_items(robot, None, timeout=15., samples=8))
            scan.assert_called_once_with(robot, None, timeout=15., samples=8)
        error = RuntimeError('original camera failure')
        with patch.object(vision, 'scan_items', side_effect=error):
            with self.assertRaises(RuntimeError) as caught:
                borrowed.scan_items(robot, None)
        self.assertIs(error, caught.exception)
        borrowed.close()
        vision.close.assert_not_called()

    def test_borrowed_observation_executes_original_scan_once_and_preserves_return_objects(self):
        vision, robot, found = self.plain_camera()
        borrowed = api.borrow_vision(vision)
        results = []
        import lab_tray_scan_contract
        original = lab_tray_scan_contract.observed_scan
        def scan(*args, **kwargs):
            value = original(*args, **kwargs)
            results.append(value)
            return value
        with patch.object(lab_tray_scan_contract, 'observed_scan', side_effect=scan) as scanner, \
                patch('lab_entry_vision._predict', return_value=found) as inference, \
                patch.object(vision, '_read', wraps=vision._read) as read, \
                redirect_stdout(io.StringIO()):
            observation = borrowed.observe_tray(robot, np.eye(4), TEACHING)
        self.assertEqual((1, 8, 8), (scanner.call_count, read.call_count, inference.call_count))
        self.assertIs(results[0], observation.scan_detections)
        for actual, expected in zip(observation.scan_detections, results[0]):
            self.assertIs(actual, expected)
        self.assertFalse(observation.overlap_detected)
        self.assertEqual(15., scanner.call_args.kwargs['timeout'])
        self.assertEqual(8, scanner.call_args.kwargs['samples'])

    def test_initial_clear_calls_original_body_once_without_extra_grasp(self):
        _, _, _, clear, _ = session_fixture()
        with patch('lab_tray_original.overlap_execution_poses', side_effect=AssertionError('clear offset')):
            result, _, owner, _, _, callback, body = self.run_scenes([clear])
        self.assertTrue(result.complete)
        self.assertIs(clear.scan_detections, body.call_args.args[1])
        self.assertEqual(1, body.call_count)
        self.assertFalse(owner.session_active)
        callback.assert_not_called()

    def test_custom_normal_callback_receives_original_list_and_record_contract(self):
        _, _, _, clear, _ = session_fixture()
        received = []
        def normal(detections, record):
            received.append(detections)
            record('ear_phone_case', 'BELONGING', 'drawer:main:level:2')
        result, _, _, _, _, _, body = self.run_scenes([clear], normal_store=normal)
        self.assertEqual([clear.scan_detections], received)
        self.assertIs(clear.scan_detections, received[0])
        self.assertTrue(result.complete)
        body.assert_not_called()

    def test_upper_then_fresh_lower_uses_original_body_session_and_original_place_height(self):
        fixture, _, stacked, clear, detection = session_fixture()
        sample = next(s for s in stacked.items if s.label == 'candy_can')
        plan = make_grasp_plan(estimate_item_pose(sample), [0., 180., 0.], stacked.observed_at,
                               -10., lab.item_grasp_depth, source_xyz=sample.center)
        expected_execution = overlap_execution_poses(plan)
        with redirect_stdout(io.StringIO()):
            expected_lower, _ = lab.LabMotion.prepare_picks(fixture.motion, [detection], -10.)
        result, fixture, owner, events, vision, callback, body = self.run_scenes([stacked, clear])
        self.assertTrue(result.complete)
        self.assertEqual(('candy_can', 'ear_phone_case'), result.stored)
        self.assertEqual(2, body.call_count)
        self.assertIs(clear.scan_detections, body.call_args_list[1].args[1])
        lines = [c.args[0] for c in fixture.motion.line.call_args_list]
        for actual, expected in zip(lines[:3], expected_execution):
            np.testing.assert_allclose(actual, expected)
        self.assertTrue(any(np.allclose(p, expected_lower[0]['pick']) for p in lines))
        self.assertAlmostEqual(8., fixture.motion.lower_to_place.call_args_list[0].args[0][2])
        self.assertEqual([(2, True), (2, False)], [(c.args[0], c.args[1]) for c in fixture.motion.drawer.call_args_list])
        close = next(i for i, e in enumerate(events) if e[0] == 'drawer' and not e[1][1])
        self.assertTrue(all(i > close for i, e in enumerate(events) if e[0] == 'record'))
        self.assertEqual(2, vision.observe_tray.call_count)
        callback.assert_not_called()
        self.assertFalse(owner.in_hand)

    def test_callback_partial_hold_returns_stored_and_deferred_without_attendance_side_effect(self):
        _, _, stacked, clear, _ = session_fixture()
        uncertain = replace(clear, overlap_detected=None, issues=('모의 관측 보류',))
        callback = Mock(return_value='timeout')
        result, fixture, _, _, _, _, _ = self.run_scenes([stacked, uncertain], callback=callback)
        self.assertFalse(result.complete)
        self.assertEqual(('candy_can',), result.stored)
        self.assertEqual(('ear_phone_case',), result.deferred)
        callback.assert_called_once()
        self.assertEqual(120., callback.call_args.kwargs['timeout'])
        self.assertEqual(1, fixture.record.call_count)
        # 정상 반환은 근태 처리를 계속할 수 있다는 계약이다. 모듈은 DB/근태를 직접 쓰지 않는다.

    def test_technical_four_timeouts_never_requests_rearrangement(self):
        errors = [LabVisionTimeout('only 3/8 still frames within 15.0s') for _ in range(4)]
        result, _, _, _, vision, callback, body = self.run_scenes(errors)
        self.assertFalse(result.complete)
        self.assertIn('기술', result.reason)
        self.assertEqual(4, vision.observe_tray.call_count)
        callback.assert_not_called()
        body.assert_not_called()

    def test_confirmed_callback_only_requests_a_fresh_scan(self):
        _, _, _, clear, _ = session_fixture()
        uncertain = replace(clear, overlap_detected=None, issues=('모의 관측 보류',))
        callback = Mock(return_value='confirmed')
        result, _, _, _, vision, _, body = self.run_scenes([uncertain, clear], callback=callback)
        self.assertTrue(result.complete)
        self.assertEqual(2, vision.observe_tray.call_count)
        callback.assert_called_once()
        self.assertEqual(1, body.call_count)
        self.assertIs(clear.scan_detections, body.call_args.args[1])

    def test_record_callback_failure_is_not_a_successful_return(self):
        _, _, _, clear, _ = session_fixture()
        error = RuntimeError('record database failure')
        def configure(owner, events):
            owner.record.side_effect = error
        with self.assertRaises(RuntimeError) as caught:
            self.run_scenes([clear], configure=configure)
        self.assertIs(error, caught.exception)

    def test_real_gripper_exception_is_not_turned_into_hold_or_auto_close(self):
        _, _, stacked, _, _ = session_fixture()
        error = RuntimeError('real RG2 failure')
        captured = []
        def configure(owner, events):
            captured.append((owner, events))
            owner.motion.grip_item.side_effect = error
        with self.assertRaises(RuntimeError) as caught:
            self.run_scenes([stacked], configure=configure)
        self.assertIs(error, caught.exception)
        owner, events = captured[0]
        owner.record.assert_not_called()
        owner.motion.robot.gripper.assert_not_called()
        self.assertFalse(any(e[0] == 'drawer' and not e[1][1] for e in events))


if __name__ == '__main__':
    unittest.main()
