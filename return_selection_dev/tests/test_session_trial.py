"""장비 없는 단계 전환·수동 서랍·중단 복구·실제 피드백 계약 시험."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

from _support import DEV_ROOT
from session_robot_test import build_policy, build_settings, default_config, validate_config, ReadOnlyGripper
from lockerbot_return_selection.session_trial import TrialSession, atomic_json, commands_for, teaching_for


def fixture():
    config = default_config()
    config.update(mode='fixed', execution_enabled=True, profile_confirmed=True, clearance_mm=80.,
                  workspace_mm=[[-1000, -1000, 0], [1000, 1000, 600]])
    config['points'] = dict(park=[300, 0, 250, 0, 180, 0], transit=[300, -100, 250, 0, 180, 0],
                            tray=[400, 100, 30, 0, 180, 0], drawer=[300, -200, 70, 0, 180, 0])
    return config


class Driver:
    def __init__(self, config):
        self.settings = build_settings(config)
        self.policy, self.teaching = build_policy(config), teaching_for(config)
        self.clock = lambda: 1.
        self.actual = config['points']['park'][:]
        self.calls, self.stops = [], []
        self.holding = False
        self.fail_holding = False
        self.transport = SimpleNamespace(call=self.stop)
        self.controller_checks = SimpleNamespace(commands=lambda commands: {'fixture':True})

    def stop(self, *args):
        self.stops.append(args)
        return SimpleNamespace(success=True)

    def _ready(self, deadline):
        pass

    def require_ready(self, **kw):
        self.settings.require_ready(self.teaching, self.policy, **kw)

    def _call(self, key, fields, deadline):
        assert key == 'get_current_pose'
        return SimpleNamespace(pos=self.actual)

    def _grip(self, deadline):
        return False, self.holding

    def _sample(self, since, deadline):
        return SimpleNamespace(width_mm=40. if self.holding else 80., busy=False, grip_detected=self.holding)

    def _gripper(self, close, deadline):
        self.calls.append('close' if close else 'open')
        self.holding = close

    def _move(self, command, deadline):
        if command.requires_grip and self.fail_holding:
            raise RuntimeError('가짜 파지 유실')
        if command.requires_grip and not self.holding:
            raise RuntimeError('파지 확인 없음')
        self.calls.append(command.pose.name)
        from lockerbot_return_selection.doosan_driver import doosan_posx
        self.actual = list(doosan_posx(command.pose))


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        self.config = fixture()
        atomic_json(self.folder / 'session_state.json', dict(session_id='fixture', stage='prepared'))
        self.driver = Driver(self.config)
        self.replies, self.questions, self.sleeps = {}, [], []
        self.now = 0
        self.output = redirect_stdout(io.StringIO())
        self.output.__enter__()
        self.addCleanup(self.output.__exit__, None, None, None)

    def confirm(self, kind, details):
        self.questions.append(kind)
        return self.replies.get(kind, True)

    def sleep(self, value):
        self.sleeps.append(value)
        self.now += value

    def trial(self):
        return TrialSession(self.folder, self.config, self.driver, self.confirm,
                            sleep=self.sleep, clock=lambda: self.now)

    def state(self):
        return json.loads((self.folder / 'session_state.json').read_text())['stage']

    def test_store_return_finish_persists_across_new_process_objects(self):
        self.trial().execute('store')
        self.assertEqual('stored', self.state())
        self.assertEqual(20, sum(self.sleeps))
        self.assertEqual(['open', 'tray_above', 'tray', 'close', 'tray_above', 'transit',
                          'drawer_above', 'drawer', 'open', 'drawer_above', 'transit', 'park'], self.driver.calls)
        self.trial().execute('return')
        self.assertEqual('returned', self.state())
        self.assertEqual(40, sum(self.sleeps))
        before = self.driver.calls[:]
        self.trial().finish()
        self.assertEqual('complete', self.state())
        self.assertEqual(before, self.driver.calls)

    def test_return_before_store_sends_no_commands(self):
        with self.assertRaises(ValueError): self.trial().execute('return')
        self.assertEqual([], self.driver.calls)

    def test_completed_stage_is_not_executed_twice(self):
        self.trial().execute('store')
        before = self.driver.calls[:]
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual(before, self.driver.calls)

    def test_unfinished_stage_blocks_after_restart(self):
        atomic_json(self.folder / 'session_state.json', dict(session_id='fixture', stage='in_progress_store'))
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual([], self.driver.calls)

    def test_opening_needs_human_completion_after_ten_seconds(self):
        self.replies['DRAWER_OPEN_DONE'] = False
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual(10, sum(self.sleeps))
        self.assertEqual([], self.driver.calls)
        self.assertEqual([], self.driver.stops)
        self.assertEqual('unknown', self.state())

    def test_lost_grip_stops_without_release_or_manual_closing(self):
        self.driver.fail_holding = True
        with self.assertRaises(RuntimeError): self.trial().execute('store')
        self.assertEqual('unknown', self.state())
        self.assertEqual('close', self.driver.calls[-1])
        self.assertEqual(1, len(self.driver.stops))
        self.assertNotIn('DRAWER_CLOSED_DONE', self.questions)

    def test_destination_is_not_assumed_from_gripper_release(self):
        self.replies['ITEM_AT_DESTINATION'] = False
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual('unknown', self.state())
        self.assertNotIn('DRAWER_CLOSED_DONE', self.questions)

    def test_path_rejection_does_not_change_prepared_state(self):
        self.replies['REVIEW_SESSION_PATH'] = False
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual('prepared', self.state())
        self.assertEqual([], self.driver.calls)

    def test_starting_away_from_park_blocks_before_drawer_wait(self):
        self.driver.actual[0] += 50
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual([], self.sleeps)
        self.assertEqual([], self.driver.calls)

    def test_clearance_waypoint_outside_workspace_is_rejected(self):
        self.config['clearance_mm'] = 260
        self.config['workspace_mm'][1][2] = 300
        self.driver.policy = build_policy(self.config)
        with self.assertRaises(ValueError): self.trial().execute('store')
        self.assertEqual([], self.driver.calls)

    def test_missing_point_and_disabled_settings_are_not_ready(self):
        for key in self.config['points']:
            config = fixture()
            config['points'][key] = None
            with self.subTest(key=key), self.assertRaises(ValueError): validate_config(config)
        with self.assertRaises(ValueError): validate_config(default_config())

    def test_return_path_reverses_pick_and_place(self):
        commands = commands_for(self.config, 'return')
        self.assertEqual('drawer', commands[2].pose.name)
        self.assertEqual('tray', commands[7].pose.name)
        self.assertTrue(all(c.requires_grip for c in commands[4:8]))


class ReadOnlyFeedbackTests(unittest.TestCase):
    def reader(self, bits=2):
        reader = ReadOnlyGripper(default_config())
        registers = [0] * 18
        registers[10], registers[9], registers[17] = bits, 399, 401
        self.request = None
        def read(**fields):
            self.request = fields
            return SimpleNamespace(isError=lambda: False, dev_id=65, function_code=3, registers=registers)
        comm = SimpleNamespace(timeout_connect=1)
        reader.client = SimpleNamespace(read_holding_registers=read, comm_params=comm,
                                        transaction=SimpleNamespace(comm_params=comm), socket=None)
        return reader

    def test_measured_width_and_packed_grip_bits(self):
        sample = self.reader().read(0, 1)
        self.assertEqual(dict(address=258, count=18, device_id=65), self.request)
        self.assertEqual(40.1, sample.width_mm)
        self.assertTrue(sample.grip_detected)
        self.assertFalse(sample.busy)

    def test_non_grip_status_bits_are_rejected(self):
        with self.assertRaises(ValueError): self.reader(bits=6).read(0, 1)
