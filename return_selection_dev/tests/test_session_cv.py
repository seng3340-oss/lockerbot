"""동일 실행부에서 수납·반환이 고정 좌표 대신 매번 CV를 사용하는지 검사한다."""
import json
import io
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import hashlib
import unittest
from unittest.mock import patch
from types import SimpleNamespace

from test_session_trial import Driver, fixture
from lockerbot_return_selection.session_cv import CVTrialSession, CVProvider
from lockerbot_return_selection.session_trial import atomic_json
from session_robot_test import default_config, main as cli_main, parse_pendant_pose


class CVSessionTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)
        self.config = fixture()
        self.config.update(mode='cv', finger_axis_tool_deg=0., car_key_tcp_above_bottom_mm=6., points=dict(park=[300, 0, 250, 0, 180, 0],
            transit=[300, -100, 250, 0, 180, 0], drawer_view=[300, -200, 250, 0, 180, 0]))
        self.driver = Driver(self.config)
        self.now = 0
        self.sleeps = []
        self.output = redirect_stdout(io.StringIO())
        self.output.__enter__()
        self.addCleanup(self.output.__exit__, None, None, None)

    def confirm(self, kind, details):
        return True

    def sleep(self, value):
        self.sleeps.append(value)
        self.now += value

    def state(self):
        return json.loads((self.folder/'session_state.json').read_text())['stage']

    def test_cv_store_return_with_no_item_points_in_configuration(self):
        atomic_json(self.folder/'session_state.json', dict(session_id='fixture', stage='prepared', cv_workspace_sha256='fixture'))
        calls = []
        driver = self.driver
        class Provider:
            def readiness(self): return 'fixture'
            def ask(self, kind, surface, label, **options):
                options['check_state']()
                calls.append((kind, surface))
                target = [420, 100, 30, 0, 180, 0] if surface == 'tray' else [300, -200, 70, 0, 180, 0]
                return dict(surface=surface, target_mm_zyz_deg=target, observed_tcp=driver.actual[:], tcp_above_item_bottom_m=.006,
                            held_width_m=.04, held_length_m=.083)
        def trial():
            return CVTrialSession(self.folder, self.config, self.driver, self.confirm, cv=Provider(),
                                  sleep=self.sleep, clock=lambda:self.now)
        trial().execute('store')
        self.assertEqual('stored', self.state())
        trial().execute('return')
        self.assertEqual('returned', self.state())
        self.assertNotIn('tray', self.config['points'])
        self.assertNotIn('drawer', self.config['points'])
        self.assertEqual(40, sum(self.sleeps))
        self.assertIn(('pick', 'tray'), calls)
        self.assertIn(('pick', 'drawer'), calls)
        self.assertIn(('place', 'tray'), calls)
        self.assertIn(('place', 'drawer'), calls)
        records = [json.loads(line) for line in (self.folder/'events.jsonl').read_text().splitlines()]
        self.assertEqual(10, sum(row['event']=='CV_TARGET' for row in records))

    def test_cv_failure_never_falls_back_to_taught_item_coordinates(self):
        atomic_json(self.folder/'session_state.json', dict(session_id='fixture', stage='prepared', cv_workspace_sha256='fixture'))
        class Provider:
            def readiness(self): return 'fixture'
            def ask(self, *args, **kwargs): raise ValueError('현재 CV에 물품이 없습니다.')
        trial = CVTrialSession(self.folder, self.config, self.driver, self.confirm, cv=Provider(),
                               sleep=self.sleep, clock=lambda:self.now)
        with self.assertRaises(ValueError): trial.execute('store')
        self.assertNotIn('close', self.driver.calls)
        self.assertEqual('unknown', self.state())
        self.assertEqual(1, len(self.driver.stops))

    def test_camera_workspace_changes_block_before_first_command(self):
        atomic_json(self.folder/'session_state.json', dict(session_id='fixture', stage='prepared', cv_workspace_sha256='old'))
        provider = type('Provider', (), {'readiness': lambda self:'new'})()
        trial = CVTrialSession(self.folder, self.config, self.driver, self.confirm, cv=provider,
                               sleep=self.sleep, clock=lambda:self.now)
        with self.assertRaises(ValueError): trial.execute('store')
        self.assertEqual([], self.driver.calls)

    def test_failed_controller_path_check_sends_no_actuator_command(self):
        atomic_json(self.folder/'session_state.json',dict(session_id='fixture',stage='prepared',cv_workspace_sha256='fixture'))
        def reject(commands):raise ValueError('제어기 IK 실패')
        self.driver.controller_checks.commands=reject
        provider=SimpleNamespace(readiness=lambda:'fixture')
        trial=CVTrialSession(self.folder,self.config,self.driver,self.confirm,cv=provider)
        with self.assertRaises(ValueError):trial.execute('store')
        self.assertEqual([],self.driver.calls)
        self.assertEqual('prepared',self.state())


class CVFileProtocolTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)
        matrix = [[float(i == j) for j in range(4)] for i in range(4)]
        atomic_json(self.folder/'geometry.json', dict(calibration_confirmed=True, T_flange_color_optical=matrix))
        digest = hashlib.sha256(json.dumps(matrix, sort_keys=True).encode()).hexdigest()
        surface = dict(serial='fixture', transform_id=digest, opening_command_mm=155)
        atomic_json(self.folder/'cv_surfaces.json', dict(tray=surface, drawer=surface))
        reference = [[0, 0, 0], [100, 0, 0], [0, 100, 0]]
        atomic_json(self.folder/'camera_checks.json', dict(serial='fixture', transform_id=digest,
            points=[dict(reference_base_mm=p, camera_base_m=[v/1000 for v in p]) for p in reference]))
        self.now = 1000.

    def provider(self, *, stale=False):
        def respond(seconds):
            self.now += seconds
            request = json.loads((self.folder/'cv_request.json').read_text())
            atomic_json(self.folder/'cv_response.json', dict(request_id=request['request_id'],
                kind='pick', surface='tray', label='car_key', camera_stamp=999. if stale else self.now,
                created_at_unix=self.now, target_mm_zyz_deg=[300, 100, 20, 0, 180, 0],
                observed_tcp=[300, 0, 250, 0, 180, 0]))
        return CVProvider(self.folder, self.folder/'geometry.json', clock=lambda:self.now, sleep=respond)

    def test_current_request_waits_for_new_camera_response(self):
        atomic_json(self.folder/'cv_response.json', dict(request_id='old', error='이전 응답'))
        answer = self.provider().ask('pick', 'tray', 'car_key', finger_axis_tool_deg=0.,pick_tcp_above_bottom_mm=6.)
        request = json.loads((self.folder/'cv_request.json').read_text())
        self.assertEqual(request['request_id'], answer['request_id'])
        self.assertGreater(answer['camera_stamp'], request['requested_at'])

    def test_old_frame_is_never_used_even_with_matching_request_id(self):
        with self.assertRaises(ValueError): self.provider(stale=True).ask('pick', 'tray', 'car_key', finger_axis_tool_deg=0.,pick_tcp_above_bottom_mm=6.)

    def test_old_160mm_drawer_surface_blocks_before_request(self):
        p = self.folder/'cv_surfaces.json'
        surfaces = json.loads(p.read_text())
        surfaces['drawer']['opening_command_mm'] = 160
        atomic_json(p, surfaces)
        with self.assertRaises(ValueError): self.provider().readiness()
        self.assertFalse((self.folder/'cv_request.json').exists())

    def test_incomplete_camera_check_blocks_request(self):
        (self.folder/'camera_check_pending').write_text('pending')
        with self.assertRaises(ValueError): self.provider().ask('pick', 'tray', 'car_key', finger_axis_tool_deg=0.,pick_tcp_above_bottom_mm=6.)
        self.assertFalse((self.folder/'cv_request.json').exists())


class PendantTeachingTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = Path(temporary.name)
        atomic_json(self.folder/'session_state.json', dict(session_id='fixture', stage='setup'))
        atomic_json(self.folder/'session_config.json', default_config())

    def run_teach(self, answer):
        with patch('session_robot_test.sys.argv', ['session_robot_test.py', 'teach', 'park', '--run-dir', str(self.folder)]), \
                patch('session_robot_test.sys.stdin', SimpleNamespace(isatty=lambda: True)), \
                patch('builtins.input', return_value=answer), \
                patch('session_robot_test.robot', side_effect=AssertionError('교시 입력은 ROS를 만들면 안 됩니다.')), \
                redirect_stdout(io.StringIO()):
            return cli_main()

    def test_pendant_values_are_recorded_without_connecting_or_moving(self):
        self.assertEqual(0, self.run_teach('300 -100 250 0 180 0'))
        data = json.loads((self.folder/'session_config.json').read_text())
        self.assertEqual([300., -100., 250., 0., 180., 0.], data['points']['park'])
        self.assertEqual('operator_pendant_BASE_grip', data['point_sources']['park'])
        self.assertFalse(data['execution_enabled'])

    def test_incomplete_or_nonfinite_pose_does_not_change_config(self):
        for answer in ('300 100 200', '300 100 nan 0 180 0'):
            with self.subTest(answer=answer), self.assertRaises(ValueError): self.run_teach(answer)
        self.assertIsNone(json.loads((self.folder/'session_config.json').read_text())['points']['park'])

    def test_teaching_is_locked_after_preparation(self):
        atomic_json(self.folder/'session_state.json', dict(session_id='fixture', stage='prepared'))
        with self.assertRaises(ValueError): self.run_teach('300 -100 250 0 180 0')

    def test_profile_import_keeps_execution_disabled_and_creates_new_setup(self):
        profile = self.folder/'profile.json'
        points = dict(park=[300, 0, 250, 0, 180, 0], transit=[300, -100, 300, 0, 180, 0],
                      drawer_view=[300, -200, 250, 0, 180, 0])
        atomic_json(profile, dict(points=points, execution_enabled=True, profile_confirmed=True,
                                  workspace_mm=[[-1000]*3, [1000]*3]))
        target = self.folder/'imported'
        with patch('session_robot_test.sys.argv', ['session_robot_test.py', 'init', '--run-dir', str(target), '--profile', str(profile)]), redirect_stdout(io.StringIO()):
            self.assertEqual(0, cli_main())
        config = json.loads((target/'session_config.json').read_text())
        state = json.loads((target/'session_state.json').read_text())
        self.assertEqual(points, config['points'])
        self.assertFalse(config['execution_enabled'])
        self.assertFalse(config['profile_confirmed'])
        self.assertIsNone(config['workspace_mm'])
        self.assertEqual('setup', state['stage'])

    def test_invalid_profile_does_not_create_a_partial_trial(self):
        profile = self.folder/'invalid.json'
        atomic_json(profile, dict(points=dict(park=None)))
        target = self.folder/'invalid-import'
        with patch('session_robot_test.sys.argv', ['session_robot_test.py', 'init', '--run-dir', str(target), '--profile', str(profile)]), self.assertRaises(ValueError):
            cli_main()
        self.assertFalse(target.exists())
