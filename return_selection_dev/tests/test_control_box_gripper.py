"""1차의 DO 출력 경로를 가짜 장치/독립 DDS에서 검증한다. 실제 출력 없음."""
from dataclasses import replace
import importlib.util
import json
from types import SimpleNamespace
import unittest

from _support import DEV_ROOT
import test_item_transfer as item_fixtures
import test_doosan_driver as driver_fixtures
import test_ros_driver_transport as ros_fixtures
from test_existing_gripper import ExistingServiceDevice, onrobot_settings
from lockerbot_return_selection.doosan_driver import load_driver_settings
from lockerbot_return_selection.ros_driver_transport import connect_doosan_backend
from lockerbot_return_selection.selection import Code, SelectionError


def digital_settings(settings, **changes):
    values = dict(command_source='control_box_do', open_do=2, close_do=1,
                  pulse_seconds=.5, digital_profile_confirmed=True,
                  digital_close_command='200')
    values.update(changes)
    return onrobot_settings(settings, **values)


class FakeDigitalDevice(ExistingServiceDevice):
    def __init__(self, settings, clock):
        super().__init__(settings, clock)
        self.outputs = {settings.open_do: 0, settings.close_do: 0}
        self.on_error = False
        self.off_error = False
        self.stuck_output = False
        self.output_read_error = False
        self.state_error_on_pulse = False
        self.writes = []

    def call(self, key, fields, timeout):
        if key not in ('get_ctrl_box_digital_output', 'set_ctrl_box_digital_output'):
            return super().call(key, fields, timeout)
        self.calls.append((key, dict(fields), timeout))
        self.clock.sleep(.001)
        port = fields['index']
        if key == 'get_ctrl_box_digital_output':
            if self.output_read_error:raise TimeoutError('fake output read lost')
            return SimpleNamespace(success=True, value=self.outputs[port])
        value = fields['value']
        self.writes.append((port, value))
        if value == 1:
            self.outputs[port] = 1
            self.busy = True
            if self.state_error_on_pulse:self.state = 6
            if self.on_error:raise TimeoutError('ON applied but acknowledgement lost')
        else:
            if self.off_error:raise TimeoutError('OFF acknowledgement lost')
            self.outputs[port] = 1 if self.stuck_output else 0
            self.busy = False
            self.grip = port == self.settings.close_do and not self.grip_never_detected
            self.width = 28. if self.grip else self.settings.open_width_mm
        return SimpleNamespace(success=True)


class DigitalGripperFlowTests(unittest.TestCase):
    def setUp(self):
        self.f = item_fixtures.ItemTransferTests()
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        f = self.f
        self.settings = digital_settings(f.driver.settings)
        f.transport = FakeDigitalDevice(self.settings, f.fixture.clock)
        f.driver = f.fixture.make(settings=self.settings, transport=f.transport)
        f.executor = f.make()

    def test_return_uses_confirmed_do2_open_do1_close_and_measured_feedback(self):
        result = self.f.run_step()
        self.assertTrue(result.status.success, result.status.message)
        self.assertEqual([(2,1),(2,0),(1,1),(1,0),(2,1),(2,0)], self.f.transport.writes)
        self.assertFalse(any(key == 'gripper_command' for key, _, _ in self.f.transport.calls))
        self.assertEqual(6, self.f.transport.moves)
        self.assertEqual('ON_TRAY', self.f.db.list_items('u1')[0]['status'])

    def test_width_different_from_preset_is_rejected_before_any_driver_call(self):
        self.f.context = replace(self.f.context, close_command='201')
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual([], self.f.transport.calls)

    def test_unconfirmed_profile_or_force_blocks_all_calls(self):
        for changes in ({'digital_profile_confirmed': False}, {'force_limit_confirmed': False}):
            self.f.driver.settings = replace(self.settings, **changes)
            self.assertFalse(self.f.run_step().status.success)
            self.assertEqual([], self.f.transport.calls)

    def test_missing_grip_after_pulse_never_lifts_or_releases_again(self):
        self.f.transport.grip_never_detected = True
        self.f.step = replace(self.f.step, timeout_seconds=1.8)
        result = self.f.run_step()
        self.assertFalse(result.status.success)
        self.assertEqual([(2,1),(2,0),(1,1),(1,0)], self.f.transport.writes)
        self.assertEqual(2, self.f.transport.moves)
        self.assertEqual([], self.f.confirmations)

    def test_lost_on_ack_attempts_same_port_off_once_and_never_replays(self):
        self.f.transport.on_error = True
        result = self.f.run_step()
        self.assertEqual(Code.TIMEOUT, result.status.code)
        self.assertEqual([(2,1),(2,0)], self.f.transport.writes)
        self.assertEqual({1:0,2:0}, self.f.transport.outputs)
        before = list(self.f.transport.calls)
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual(before, self.f.transport.calls)

    def test_lost_off_ack_latches_without_retry_or_opposite_port(self):
        self.f.transport.off_error = True
        self.assertFalse(self.f.run_step().status.success)
        self.assertTrue(self.f.driver._digital_output_fault)
        self.assertEqual([(2,1),(2,0)], self.f.transport.writes)
        with self.assertRaises(SelectionError):self.f.driver.require_ready(gripper=True)

    def test_stuck_high_readback_latches_after_off(self):
        self.f.transport.stuck_output = True
        self.assertFalse(self.f.run_step().status.success)
        self.assertTrue(self.f.driver._digital_output_fault)
        self.assertEqual([(2,1),(2,0)], self.f.transport.writes)

    def test_existing_high_output_is_not_toggled_or_cleared(self):
        self.f.transport.outputs[1] = 1
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual([], self.f.transport.writes)
        self.assertEqual(0, self.f.transport.moves)

    def test_unknown_output_state_never_sends_pulse_or_fallback(self):
        self.f.transport.output_read_error = True
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual([], self.f.transport.writes)
        self.assertFalse(any(key=='gripper_command' for key, _, _ in self.f.transport.calls))

    def test_short_timeout_does_not_start_pulse(self):
        self.f.step = replace(self.f.step, timeout_seconds=.1)
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual([], self.f.transport.writes)

    def test_robot_fault_during_pulse_still_sends_same_port_off(self):
        self.f.transport.state_error_on_pulse = True
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual([(2,1),(2,0)], self.f.transport.writes)
        self.assertEqual(0, self.f.transport.moves)

    def test_reversed_confirmed_ports_only_changes_requested_outputs(self):
        settings = digital_settings(self.settings, open_do=1, close_do=2)
        self.f.transport = FakeDigitalDevice(settings, self.f.fixture.clock)
        self.f.driver = self.f.fixture.make(settings=settings, transport=self.f.transport)
        self.f.executor = self.f.make()
        self.assertTrue(self.f.run_step().status.success)
        self.assertEqual([(1,1),(1,0),(2,1),(2,0),(1,1),(1,0)], self.f.transport.writes)


class DigitalGripperTransportTests(unittest.TestCase):
    def setUp(self):
        self.f = driver_fixtures.DoosanDriverTests()
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        self.settings = digital_settings(self.f.settings)
        self.node = ros_fixtures.FakeNode(self.f.transport, self.settings)

    def connect(self, **changes):
        options = dict(validate_path=self.f.validator, allow_real_robot=True,
            service_types=ros_fixtures.fake_types(), callback_group=object(), status_type=SimpleNamespace)
        options.update(changes)
        backend = connect_doosan_backend(self.node, self.f.teaching, self.f.policy, self.settings, **options)
        self.addCleanup(backend.transport.close)
        return backend

    def test_only_do_output_clients_and_real_status_feedback_are_created(self):
        backend = self.connect()
        self.assertEqual(8, len(self.node.clients))
        self.assertNotIn('gripper_command', backend.transport.clients)
        self.assertIn('set_ctrl_box_digital_output', backend.transport.clients)
        self.assertIn('get_ctrl_box_digital_output', backend.transport.clients)
        self.assertEqual(self.settings.status_topic, self.node.subscription[0])
        self.assertEqual([], self.node.requests)

    def test_default_gate_and_unconfirmed_profile_create_no_clients(self):
        for changes in ({'allow_real_robot': False},):
            with self.assertRaises(SelectionError):self.connect(**changes)
        self.settings = replace(self.settings, digital_profile_confirmed=False)
        with self.assertRaises(SelectionError):self.connect()
        self.assertEqual([], self.node.clients)

    def test_missing_output_service_type_blocks_construction(self):
        types = ros_fixtures.fake_types()
        del types['set_ctrl_box_digital_output']
        with self.assertRaises(ValueError):self.connect(service_types=types)
        self.assertEqual([], self.node.clients)

    def test_actual_config_records_confirmed_wiring_without_enabling_hardware(self):
        settings = load_driver_settings(DEV_ROOT/'doosan_driver.json')
        self.assertEqual('control_box_do', settings.command_source)
        self.assertEqual((2,1,.5), (settings.open_do, settings.close_do, settings.pulse_seconds))
        self.assertFalse(settings.enabled)
        self.assertFalse(settings.gripper_enabled)
        self.assertFalse(settings.digital_profile_confirmed)
        # A locally entered command must not enable an unconfirmed profile.
        self.assertFalse(settings.force_limit_confirmed)

    def test_bad_ports_pulse_or_profile_are_rejected(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        for changes in ({'open_do':0},{'open_do':1,'close_do':1},{'pulse_seconds':0},
                        {'pulse_seconds':True},{'digital_profile_confirmed':1},{'digital_close_command':'-1'}):
            data = json.loads((DEV_ROOT/'doosan_driver.json').read_text())
            data['gripper'].update(changes)
            with TemporaryDirectory() as directory:
                p = Path(directory)/'bad.json';p.write_text(json.dumps(data))
                with self.assertRaises(ValueError):load_driver_settings(p)


HAS_ROS = all(importlib.util.find_spec(name) is not None for name in ('rclpy','onrobot_rg_msgs','dsr_msgs2','lockerbot_interfaces'))


@unittest.skipUnless(HAS_ROS, 'Docker에서 실제 ROS 타입과 독립 DDS로 검증')
class DigitalGripperDdsTests(unittest.TestCase):
    def setUp(self):
        from test_robot_executor_node import NativeRobotExecutorTests
        self.n = NativeRobotExecutorTests()
        self.n.setUp(digital=True)
        self.addCleanup(self.n.doCleanups)

    def test_action_uses_native_do_requests_with_on_one_off_zero_and_records(self):
        n=self.n
        response=n.send()
        self.assertTrue(response.result.status.success, response.result.status.message)
        self.assertEqual([(2,1),(2,0),(1,1),(1,0),(2,1),(2,0)], n.fixture.transport.writes)
        self.assertFalse(any(key=='gripper_command' for key,_,_ in n.fixture.transport.calls))
        self.assertEqual('ON_TRAY', n.fixture.db.list_items('u1')[0]['status'])

    def test_lost_on_ack_cleans_output_without_lift_or_replay(self):
        n=self.n;n.dropped_key="set_ctrl_box_digital_output"
        self.assertFalse(n.send().result.status.success)
        self.assertEqual([(2,1),(2,0)], n.fixture.transport.writes)
        self.assertEqual(0, n.fixture.transport.moves)
        self.assertFalse(n.send().result.status.success)
        self.assertEqual([(2,1),(2,0)], n.fixture.transport.writes)

    def test_pulse_ack_without_grip_is_not_delivery(self):
        n=self.n;n.fixture.transport.grip_never_detected=True
        goal=n.goal();goal.timeout.sec,goal.timeout.nanosec=1,0
        self.assertFalse(n.send(goal).result.status.success)
        self.assertEqual(2, n.fixture.transport.moves)
        self.assertEqual([(2,1),(2,0),(1,1),(1,0)], n.fixture.transport.writes)
