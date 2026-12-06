"""초기 동작 전 점검의 순서와 기존 설정 재사용. 장비/센서/DB는 Mock만 사용한다."""
from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'scripts/card_tracker'), str(Path(__file__).parent)]
import lab_entry as lab
import lab_entry_vision  # sys.modules 교체 시험 밖에서 OpenCV 확장을 한 번만 로드한다.
from lab_stage_observation.entry import live_preflight, resolve_existing_settings
from test_lab_stage_main_entry import runtime as synthetic_runtime


class StartupTests(unittest.TestCase):
    def test_native_opening_resolution_does_not_invent_physical_settings(self):
        original = {'gripper_occlusion': {'opening_mm': None,
            'opening_source': 'lab_entry.RG2_IDLE_OPENING / 10', 'mounting_verified': False},
            'candidates': [{'rotation_base_xyz_deg': None, 'translation_base_mm': None}]}
        resolved = resolve_existing_settings(original)
        self.assertEqual(lab.RG2_IDLE_OPENING / 10., resolved['gripper_occlusion']['opening_mm'])
        self.assertIsNone(original['gripper_occlusion']['opening_mm'])
        self.assertFalse(resolved['gripper_occlusion']['mounting_verified'])
        self.assertIsNone(resolved['candidates'][0]['rotation_base_xyz_deg'])

    def test_optional_sensor_hooks_are_signature_checked_without_being_called(self):
        callback = Mock()
        owner = replace(synthetic_runtime(), sensor_observer_factory=callback, live_preflight=callback)
        owner.validate()
        callback.assert_not_called()
        for key in ('sensor_observer_factory', 'live_preflight'):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                replace(owner, **{key: lambda: None}).validate()

    def test_sensor_observer_is_borrowed_and_inactive_preflight_does_nothing(self):
        observer = object()
        owner = replace(synthetic_runtime(), sensor_observer_factory=lambda context: observer)
        context = {'vision': Mock(), 'robot': Mock(), 'teaching': {}, 'calibration': object(),
                   'motion': SimpleNamespace(tray_in_hand=False, tray_execution_error=None)}
        def factory(config, **kwargs):
            return lambda supplied: kwargs['backend_factory'](supplied, object())
        with patch('lab_stage_observation.factory.active_session_factory', side_effect=factory):
            backend = owner.session(context)
        self.assertIs(observer, backend.sensor_observer)
        self.assertIs(context['vision'], backend.vision)
        context['vision'].close.assert_not_called()
        context['robot'].close.assert_not_called()
        self.assertIsNone(live_preflight(SimpleNamespace(), vision=context['vision'], robot=context['robot'],
                                        calibration=object(), teaching={}))
        context['robot'].require_standby.assert_not_called()

    def test_live_sensor_failure_precedes_operator_gripper_and_waiting_movement(self):
        events = []
        robot, vision = Mock(), Mock()
        robot.tcp.return_value = ([0.] * 6, 0)
        robot.flange.return_value = [0.] * 6
        robot.close.side_effect = lambda: events.append('robot.close')
        vision.close.side_effect = lambda: events.append('vision.close')
        error = RuntimeError('synthetic SDK metadata not supported')
        callback = Mock(side_effect=error)
        runtime = replace(synthetic_runtime(), live_preflight=callback)
        args = SimpleNamespace(active_stage_observation=True, stage_observation_runtime=runtime,
            teaching=Path('not-read'), poses=Path('not-read'), calibration=Path('not-read'),
            card_drop_top=True, drawer_plan=True, space_file=Path('not-read'), card_weights=None,
            item_weights=None, accept_any_card=False, no_preview=True, prefix='synthetic',
            card_view_dx=0., card_view_tilt=0., model_layout=False, drawer_io='controller')
        calibration, teaching = object(), {}
        prepare = Mock(side_effect=AssertionError('gripper/movement must not start'))
        modules = {
            'track_card': SimpleNamespace(angular_error=lambda *a: 0., load_calibration=lambda *a: calibration),
            'track_card_v4': SimpleNamespace(stop_if_needed=lambda *a: events.append('stop')),
            'track_card_v5': SimpleNamespace(HandoverRobot=lambda *a: robot,
                load_views=lambda *a: {'waiting': [], 'card_view': []}, prepare_handover=prepare)}
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, modules))
            stack.enter_context(patch.object(lab, 'DIALOG', None))
            stack.enter_context(patch.object(lab, 'load_teaching', return_value=teaching))
            stack.enter_context(patch('lab_drawer_space.load_space', return_value={}))
            stack.enter_context(patch('lab_entry_vision.LabVision', return_value=vision))
            stack.enter_context(patch.object(lab, 'face_settings', return_value={}))
            stack.enter_context(patch.object(lab, 'new_dialog'))
            operator = stack.enter_context(patch.object(lab, 'operator'))
            with self.assertRaises(RuntimeError) as caught:
                lab.run(args)
        self.assertIs(error, caught.exception)
        prepare.assert_not_called()
        operator.assert_not_called()
        robot.gripper.assert_not_called()
        robot.require_path_start.assert_not_called()
        self.assertEqual(['stop', 'vision.close', 'robot.close'], events)
        context = callback.call_args.args[0]
        self.assertIs(robot, context['robot'])
        self.assertIs(vision, context['vision'])
        self.assertIs(calibration, context['calibration'])
        self.assertIs(teaching, context['teaching'])
        self.assertIsNone(context['motion'])  # 원래 motion은 기존 준비 동작 뒤에 생성된다.


if __name__ == '__main__':
    unittest.main()
