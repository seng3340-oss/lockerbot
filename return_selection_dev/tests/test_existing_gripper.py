"""Existing ROS service wiring, with in-memory devices only; no hardware launch."""
from dataclasses import replace
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from _support import DEV_ROOT, REFERENCE
import test_item_transfer as item_fixtures
import test_doosan_driver as driver_fixtures
import test_ros_driver_transport as ros_fixtures
from lockerbot_return_selection.doosan_driver import OnRobotSample, load_driver_settings
from lockerbot_return_selection.ros_driver_transport import connect_doosan_backend
from lockerbot_return_selection.selection import Code, SelectionError


def onrobot_settings(settings, **changes):
    values = dict(feedback_source='onrobot', open_width_mm=110., width_tolerance_mm=.5,
                  joint_name=None, open_joint_rad=None, joint_tolerance_rad=None,
                  busy_index=None, grip_index=None)
    values.update(changes)
    return replace(settings, **values)


class ExistingServiceDevice(driver_fixtures.FakeDriverServices):
    def __init__(self, settings, clock):
        super().__init__(settings, clock)
        self.width = settings.open_width_mm
        self.bits = 0

    def call(self, key, fields, timeout):
        result = super().call(key, fields, timeout)
        if key == 'gripper_command' and result.success:
            self.width = int(fields['command']) / 10 if fields['command'].isdecimal() else 0.
            if self.width == self.settings.open_width_mm:
                self.grip = False
        return result

    def gripper_status(self, since, timeout):
        self.clock.sleep(.001)
        received = since - 1 if self.stale else self.clock()
        return OnRobotSample(self.width, self.width, 0., self.bits | int(self.busy) | (int(self.grip) << 1), received)


class ExistingGripperFlowTests(unittest.TestCase):
    def setUp(self):
        self.f = item_fixtures.ItemTransferTests()
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        f = self.f
        self.settings = onrobot_settings(f.driver.settings)
        f.transport = ExistingServiceDevice(self.settings, f.fixture.clock)
        f.driver = f.fixture.make(settings=self.settings, transport=f.transport)
        f.executor = f.make()

    def commands(self):
        return [fields['command'] for key, fields, _ in self.f.transport.calls if key == 'gripper_command']

    def test_pick_and_place_uses_existing_width_service_and_status_without_digital_pins(self):
        report = self.f.run_step()
        self.assertTrue(report.status.success, report.status.message)
        self.assertEqual(['1100', '200', '1100'], self.commands())
        self.assertEqual(6, self.f.transport.moves)
        self.assertFalse(any('digital_input' in key for key, _, _ in self.f.transport.calls))
        self.assertEqual('ON_TRAY', self.f.db.list_items('u1')[0]['status'])

    def test_service_success_without_grip_does_not_lift_or_release(self):
        self.f.transport.grip_never_detected = True
        self.f.step = replace(self.f.step, timeout_seconds=.3)
        report = self.f.run_step()
        self.assertFalse(report.status.success)
        self.assertEqual(['1100', '200'], self.commands())
        self.assertEqual(2, self.f.transport.moves)
        self.assertEqual([], self.f.confirmations)

    def test_lost_command_ack_is_sent_once_and_not_released_or_replayed(self):
        self.f.transport.raise_key = 'gripper_command'
        self.assertFalse(self.f.run_step().status.success)
        before = list(self.f.transport.calls)
        self.assertEqual(['1100'], self.commands())
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual(before, self.f.transport.calls)

    def test_stale_or_safety_feedback_blocks_all_motion(self):
        for stale, bits in ((True, 0), (False, 8)):
            self.f.transport.stale, self.f.transport.bits = stale, bits
            self.assertFalse(self.f.run_step().status.success)
            self.assertEqual([], self.f.transport.mutations())

    def test_grip_lost_during_carry_stops_without_release(self):
        self.f.transport.lose_grip_on_pull = True
        self.assertFalse(self.f.run_step().status.success)
        self.assertEqual(['1100', '200'], self.commands())
        self.assertEqual('move_stop', self.f.transport.mutations()[-1][0])

    def test_default_uses_existing_driver_but_remains_disabled(self):
        settings = load_driver_settings(DEV_ROOT / 'doosan_driver.json')
        self.assertEqual('onrobot', settings.feedback_source)
        self.assertEqual('/onrobot/sendCommand', settings.gripper_service)
        self.assertEqual('/onrobot/status', settings.status_topic)
        self.assertFalse(settings.enabled)
        self.assertFalse(settings.gripper_enabled)
        # Width may be taught locally; the independent execution gates stay off.
        self.assertFalse(settings.force_limit_confirmed)

    def test_missing_open_width_or_unconfirmed_force_blocks_before_services(self):
        for changes in ({'open_width_mm': None}, {'force_limit_confirmed': False}):
            self.f.driver.settings = replace(self.settings, **changes)
            self.assertFalse(self.f.run_step().status.success)
            self.assertEqual([], self.f.transport.calls)


class ExistingGripperTransportTests(unittest.TestCase):
    def setUp(self):
        self.helper = driver_fixtures.DoosanDriverTests()
        self.helper.setUp()
        self.addCleanup(self.helper.doCleanups)
        self.settings = onrobot_settings(self.helper.settings)
        self.node = ros_fixtures.FakeNode(self.helper.transport, self.settings)

    def connect(self, **changes):
        args = dict(validate_path=self.helper.validator, allow_real_robot=True,
                    service_types=ros_fixtures.fake_types(), callback_group=object(), status_type=SimpleNamespace)
        args.update(changes)
        backend = connect_doosan_backend(self.node, self.helper.teaching, self.helper.policy, self.settings, **args)
        self.addCleanup(backend.transport.close)
        return backend

    def test_creates_only_arm_and_existing_gripper_service_and_real_status_subscription(self):
        backend = self.connect()
        self.assertEqual(7, len(self.node.clients))
        self.assertNotIn('get_tool_digital_input', backend.transport.clients)
        self.assertNotIn('get_ctrl_box_digital_input', backend.transport.clients)
        self.assertEqual('/onrobot/status', self.node.subscription[0])
        self.assertEqual([], self.node.requests)

    def test_feedback_decodes_packed_grip_bit_and_signed_offset(self):
        backend = self.connect()
        since = time.monotonic()
        self.node.subscription[1](SimpleNamespace(gfof=65526, ggwd=310, gwdf=330, gsta=2))
        sample = backend.transport.gripper_status(since, .1)
        self.assertTrue(sample.grip_detected)
        self.assertFalse(sample.busy)
        self.assertEqual(-1., sample.fingertip_offset_mm)
        self.assertEqual(33., sample.width_mm)
        with self.assertRaises(TimeoutError):
            backend.transport.gripper_status(time.monotonic(), .001)

    def test_unsafe_or_malformed_feedback_latches_error_even_if_next_sample_is_normal(self):
        for bits in (8, 64, 128):
            backend = self.connect()
            callback = self.node.subscription[1]
            callback(SimpleNamespace(gfof=0, ggwd=100, gwdf=100, gsta=bits))
            callback(SimpleNamespace(gfof=0, ggwd=100, gwdf=100, gsta=0))
            with self.assertRaises(RuntimeError):
                backend.transport.gripper_status(0., .01)

    def test_missing_open_width_prevents_client_creation(self):
        self.settings = replace(self.settings, open_width_mm=None)
        with self.assertRaises(SelectionError):
            self.connect()
        self.assertEqual([], self.node.clients)


HAS_ROS = all(importlib.util.find_spec(name) is not None for name in ('rclpy', 'onrobot_rg_msgs', 'pymodbus'))


@unittest.skipUnless(HAS_ROS, 'Docker ROS/PyModbus 환경에서 원본 드라이버 검증')
class ExistingVendorDriverTests(unittest.TestCase):
    def setUp(self):
        source = REFERENCE / 'ws_dsr/src/onrobot-ros2/onrobot_rg_control'
        self.path_patch = patch.object(sys, 'path', [str(source)] + sys.path)
        self.path_patch.start()
        self.addCleanup(self.path_patch.stop)
        from onrobot_rg_control.OnRobotRGControllerServer import OnRobotRGNode
        from onrobot_rg_control.onrobot_rg_communication.comModbusTcp import communication
        self.server_type = OnRobotRGNode
        self.communication_type = communication
        self.base = SimpleNamespace(max_width=1100, max_force=400,
            get_logger=lambda: SimpleNamespace(info=lambda *a: None),
            widthToJointValue=lambda width: width, jointValueToWidth=lambda angle: angle)
        self.writes = []
        self.bits = 2
        self.fail_write = False
        test = self
        class Client:
            connected = True
            def connect(self):return True
            def close(self):self.connected = False
            def read_holding_registers(self, address, *, count, device_id):
                assert (address, count, device_id) == (258, 18, 65)
                regs = [0] * 18
                regs[0], regs[9], regs[10], regs[17] = 65526, 300, test.bits, 320
                # Reserved register 269 is zero even when bit 1 in 268 detects a grip.
                return SimpleNamespace(isError=lambda: False, dev_id=65, function_code=3, registers=regs)
            def write_registers(self, address, values, *, device_id):
                test.writes.append((address, values, device_id))
                if test.fail_write:raise TimeoutError('lost acknowledgement')
                return SimpleNamespace(isError=lambda: False, dev_id=65, function_code=16, address=0, count=3)
        self.client = Client()
        self.factory_patch = patch('onrobot_rg_control.onrobot_rg_communication.comModbusTcp.ModbusTcpClient', return_value=self.client)
        self.factory = self.factory_patch.start()
        self.addCleanup(self.factory_patch.stop)
        self.driver = communication(self.base)
        self.driver.connectToDevice('127.0.0.1', 502, 65)  # Replaced with fake factory above; no socket.

    def test_original_transport_uses_installed_3162_api_and_packed_status(self):
        import pymodbus
        self.assertEqual('3.16.2', pymodbus.__version__)
        self.assertEqual(0, self.factory.call_args.kwargs['retries'])
        status = self.driver.getStatus()
        self.assertTrue(status['grip'])
        self.assertFalse(status['busy'])
        self.assertEqual(-1., status['offset'])
        self.assertEqual(32., status['width'])
        self.bits = 8
        status = self.driver.getStatus()
        self.assertTrue(status['s1_t'])
        self.assertFalse(status['busy'])
        self.driver.sendCommand(10., .02, 16)
        self.assertEqual([(0, [100, 200, 16], 65)], self.writes)

    def test_lost_write_ack_latches_without_reconnect_or_resend(self):
        self.fail_write = True
        with self.assertRaises(TimeoutError):self.driver.sendCommand(10., .02, 16)
        with self.assertRaises(ConnectionError):self.driver.sendCommand(10., .02, 16)
        self.assertEqual(1, len(self.writes))
        self.assertEqual(1, self.factory.call_count)

    def server(self):
        # Exercise the original callback without Node init or hardware startup.
        s = SimpleNamespace(_command_lock=threading.RLock(), _status_faulted=False,
            max_width=1100, max_force=400, command=SimpleNamespace(rgfr=400, rgwd=0, rctr=0),
            gripper=self.driver, widthToJointValue=self.base.widthToJointValue)
        s.genCommand = lambda command: self.server_type.genCommand(s, command)
        return s

    def test_original_service_rejects_invalid_busy_safety_and_lost_ack(self):
        s = self.server()
        for command, bits in (('-1', 0), ('restart', 0), ('1101', 0), ('200', 1), ('200', 8)):
            self.bits = bits
            response = self.server_type.sendCommandCallback(s, SimpleNamespace(command=command), SimpleNamespace())
            self.assertFalse(response.success)
        self.assertEqual([], self.writes)
        self.bits = 0
        response = self.server_type.sendCommandCallback(s, SimpleNamespace(command='200'), SimpleNamespace())
        self.assertTrue(response.success)
        self.assertEqual([400, 200, 16], self.writes[-1][1])
        self.fail_write = True
        response = self.server_type.sendCommandCallback(s, SimpleNamespace(command='200'), SimpleNamespace())
        self.assertFalse(response.success)

    def test_original_status_publisher_carries_real_registers_and_stops_after_failure(self):
        from onrobot_rg_msgs.msg import OnRobotRGInput
        published, joints = [], []
        s = self.server()
        s.control, s.joint_names, s.mimic_ratios = 'modbus', ['finger_joint'], [1]
        s.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time(sec=1)))
        s.joint_states_pub = SimpleNamespace(publish=joints.append)
        s.status_pub = SimpleNamespace(publish=published.append)
        s.get_logger = lambda: SimpleNamespace(error=lambda *a: None)
        self.server_type.getStatus(s)
        self.assertEqual(1, len(published))
        self.assertIsInstance(published[0], OnRobotRGInput)
        self.assertEqual((65526, 300, 2, 320), (published[0].gfof, published[0].ggwd, published[0].gsta, published[0].gwdf))
        self.assertEqual(1, joints[0].header.stamp.sec)
        self.client.connected = False
        self.server_type.getStatus(s)
        self.server_type.getStatus(s)
        self.assertEqual(1, len(published))
        self.assertTrue(s._status_faulted)


@unittest.skipUnless(HAS_ROS, 'Docker ROS 환경에서 DDS 연결 검증')
class ExistingGripperDdsTests(unittest.TestCase):
    def setUp(self):
        from test_robot_executor_node import NativeRobotExecutorTests
        self.n = NativeRobotExecutorTests()
        self.n.setUp(onrobot=True)
        self.addCleanup(self.n.doCleanups)

    def test_return_runs_action_service_status_and_db_with_existing_service_type(self):
        n = self.n
        response = n.send()
        self.assertTrue(response.result.status.success, response.result.status.message)
        self.assertEqual('SUCCESS', response.result.item_result.outcome)
        self.assertEqual('ON_TRAY', n.fixture.db.list_items('u1')[0]['status'])
        commands = [fields['command'] for key, fields, _ in n.fixture.transport.calls if key == 'gripper_command']
        self.assertEqual(['1100', '200', '1100'], commands)
        self.assertFalse(any('digital_input' in key for key, _, _ in n.fixture.transport.calls))

    def test_service_ack_without_actual_grip_times_out_without_lifting(self):
        n = self.n
        n.fixture.transport.grip_never_detected = True
        goal = n.goal()
        goal.timeout.sec, goal.timeout.nanosec = 1, 0
        response = n.send(goal)
        self.assertFalse(response.result.status.success)
        self.assertEqual(2, n.fixture.transport.moves)
        commands = [fields['command'] for key, fields, _ in n.fixture.transport.calls if key == 'gripper_command']
        self.assertEqual(['1100', '200'], commands)

    def test_missing_status_blocks_before_any_motion(self):
        n = self.n
        n.joint_timer.cancel()
        self.assertFalse(n.send().result.status.success)
        self.assertEqual([], n.fixture.transport.mutations())

    def test_safety_status_blocks_before_any_motion(self):
        n = self.n
        n.status_bits_override = 8
        self.assertFalse(n.send().result.status.success)
        self.assertEqual([], n.fixture.transport.mutations())
