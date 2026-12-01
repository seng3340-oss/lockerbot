"""Docker-only native pymodbus against a loopback fake RG2, never real hardware."""
from dataclasses import replace
import importlib.util
import json
from pathlib import Path
import socketserver
import struct
import threading
import time
import unittest

from _support import DEV_ROOT
from lockerbot_return_selection.modbus_gripper import (
    RG2ModbusGripper, RG2ModbusSettings, load_modbus_settings,
)
from lockerbot_return_selection.selection import Code, SelectionError
import test_item_transfer as transfer_fixtures
import test_ros_driver_transport as ros_fixtures
from lockerbot_return_selection.ros_driver_transport import connect_doosan_backend


class FakeRG2:
    def __init__(self):
        self.width = 1000
        self.offset = 0
        self.grip = False
        self.bits = 0
        self.busy_reads = 0
        self.has_object = True
        self.target = 1000
        self.writes = []
        self.reads = 0
        self.drop_ack = False
        self.error_response = False
        self.truncated = False
        self.wrong_unit = False
        self.stuck_busy = False
        self.lock = threading.Lock()
        state = self
        class Handler(socketserver.BaseRequestHandler):
            def exact(self, count):
                data = b''
                while len(data) < count:
                    part = self.request.recv(count - len(data))
                    if not part:
                        return None
                    data += part
                return data
            def handle(self):
                self.request.settimeout(2.)
                try:
                    while True:
                        header = self.exact(7)
                        if header is None:
                            return
                        tid, protocol, length, unit = struct.unpack('>HHHB', header)
                        payload = self.exact(length - 1)
                        if payload is None:
                            return
                        assert protocol == 0 and unit in (65, 66, 67)
                        function = payload[0]
                        with state.lock:
                            if state.error_response:
                                reply = bytes([function | 0x80, 4])
                            elif function == 3:
                                address, count = struct.unpack('>HH', payload[1:])
                                assert (address, count) == (258, 18)
                                state.reads += 1
                                busy = state.stuck_busy or state.busy_reads > 0
                                if state.busy_reads > 0:
                                    state.busy_reads -= 1
                                if not busy:
                                    state.grip = state.target < 1000 and state.has_object
                                    state.width = max(state.target, 280) if state.grip else state.target
                                registers = [0] * 18
                                registers[0] = state.offset & 0xffff
                                registers[9] = state.width
                                registers[10] = state.bits | int(busy) | (int(state.grip) << 1)
                                registers[17] = state.width
                                if state.truncated:
                                    registers.pop()
                                reply = bytes([3, len(registers) * 2]) + struct.pack('>' + 'H' * len(registers), *registers)
                            elif function == 16:
                                address, count, byte_count = struct.unpack('>HHB', payload[1:6])
                                values = list(struct.unpack('>' + 'H' * count, payload[6:]))
                                assert (address, count, byte_count) == (0, 3, 6)
                                assert 0 < values[0] <= 400 and 0 <= values[1] <= 1100 and values[2] == 16
                                state.writes.append(values)
                                state.target = values[1]
                                state.busy_reads = 2
                                if state.drop_ack:
                                    continue  # Command applied, response deliberately lost.
                                reply = struct.pack('>BHH', 16, address, count)
                            else:
                                raise AssertionError(function)
                            response_unit = unit + 1 if state.wrong_unit else unit
                        self.request.sendall(struct.pack('>HHHB', tid, 0, len(reply) + 1, response_unit) + reply)
                except (OSError, ConnectionError):
                    return
        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True
        self.server = Server(('127.0.0.1', 0), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': .01}, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.)

    @property
    def settings(self):
        return RG2ModbusSettings(True, '127.0.0.1', self.server.server_address[1], 65, True,
            20., 10., 8., 100., .5, self.offset / 10, True, .1, .002)


HAS_MODBUS = importlib.util.find_spec('pymodbus') is not None


class ModbusOfflineTests(unittest.TestCase):
    def test_disabled_config_prevents_import_or_client_creation(self):
        calls = []
        gripper = RG2ModbusGripper(load_modbus_settings(DEV_ROOT / 'modbus_gripper.json'),
                                  client_factory=lambda *a, **k: calls.append(1))
        with self.assertRaises(SelectionError):
            gripper.connect(allow_real_gripper=True)
        self.assertEqual([], calls)
        self.assertFalse(gripper.settings.enabled)


@unittest.skipUnless(HAS_MODBUS, 'pymodbus는 Docker 개발 이미지에만 설치')
class NativeModbusTests(unittest.TestCase):
    def setUp(self):
        self.fake = FakeRG2()
        self.addCleanup(self.fake.close)
        self.gripper = RG2ModbusGripper(self.fake.settings)
        self.addCleanup(self.gripper.close)

    def connect(self):
        return self.gripper.connect(allow_real_gripper=True)

    def test_explicit_connection_gate_precedes_client_factory(self):
        with self.assertRaises(SelectionError):
            self.gripper.connect()
        self.assertIsNone(self.gripper._client)
        self.assertEqual([], self.fake.writes)

    def test_pinned_client_has_no_request_retries(self):
        self.connect()
        self.assertEqual(0, self.gripper._client.transaction.retries)
        self.assertEqual([], self.fake.writes)

    def test_grip_and_release_verify_registers_and_fresh_status(self):
        self.connect()
        held = self.gripper.grip(20., timeout=1.)
        self.assertTrue(held.grip_detected)
        self.assertFalse(held.busy)
        self.assertEqual(28., held.width_mm)  # Workpiece stops closing before target width.
        opened = self.gripper.release(timeout=1.)
        self.assertFalse(opened.grip_detected)
        self.assertEqual(100., opened.width_mm)
        self.assertEqual([[100, 200, 16], [80, 1000, 16]], self.fake.writes)

    def test_packed_busy_and_grip_are_decoded_from_one_register(self):
        self.connect()
        self.fake.busy_reads = 2
        self.fake.grip = True
        state = self.gripper.read_status(.2)
        self.assertTrue(state.busy)
        self.assertTrue(state.grip_detected)
        self.assertEqual(3, state.status_bits)

    def test_signed_offset_is_checked_against_confirmed_value(self):
        self.fake.offset = -12
        self.gripper.settings = self.fake.settings
        self.connect()
        self.assertEqual(-1.2, self.gripper.read_status(.2).fingertip_offset_mm)
        self.fake.offset = 4
        with self.assertRaises(SelectionError):
            self.gripper.grip(20., timeout=.2)
        self.assertEqual([], self.fake.writes)

    def test_safety_flags_block_before_writing_without_power_reset(self):
        for bit in range(2, 7):
            fake = FakeRG2()
            gripper = RG2ModbusGripper(fake.settings)
            try:
                fake.bits = 1 << bit
                with self.assertRaises(SelectionError):
                    gripper.connect(allow_real_gripper=True)
                self.assertEqual([], fake.writes)
            finally:
                gripper.close()
                fake.close()

    def test_invalid_width_force_or_resolution_never_writes(self):
        self.connect()
        for width, force in ((111., 10.), (-1., 10.), (20., 21.), (20., 0.),
                             (20.01, 10.), (20., float('nan')), (True, 10.)):
            with self.subTest(width=width, force=force), self.assertRaises(SelectionError):
                self.gripper.grip(width, force_n=force, timeout=.1)
        self.assertEqual([], self.fake.writes)

    def test_already_held_or_busy_blocks_new_grip(self):
        self.connect()
        self.gripper.grip(20., timeout=1.)
        before = list(self.fake.writes)
        with self.assertRaises(SelectionError):
            self.gripper.grip(10., timeout=.2)
        self.assertEqual(before, self.fake.writes)
        self.fake.stuck_busy = True
        with self.assertRaises(SelectionError):
            self.gripper.release(timeout=.2)
        self.assertEqual(before, self.fake.writes)

    def test_ack_without_grip_confirmation_times_out_and_latches(self):
        self.connect()
        self.fake.has_object = False
        with self.assertRaises(TimeoutError):
            self.gripper.grip(20., timeout=.08)
        with self.assertRaises(SelectionError):
            self.gripper.release(timeout=.2)
        self.assertEqual(1, len(self.fake.writes))

    def test_lost_write_ack_is_never_retried_or_reconnected(self):
        self.connect()
        self.fake.drop_ack = True
        with self.assertRaises(Exception):
            self.gripper.grip(20., timeout=.2)
        self.assertEqual(1, len(self.fake.writes))
        with self.assertRaises(SelectionError):
            self.gripper.grip(20., timeout=.2)
        with self.assertRaises(SelectionError):
            self.gripper.connect(allow_real_gripper=True)
        self.assertEqual(1, len(self.fake.writes))

    def test_error_wrong_unit_and_short_read_fail_closed(self):
        for field in ('error_response', 'wrong_unit', 'truncated'):
            fake = FakeRG2()
            gripper = RG2ModbusGripper(fake.settings)
            try:
                setattr(fake, field, True)
                with self.assertRaises(Exception):
                    gripper.connect(allow_real_gripper=True)
                self.assertEqual([], fake.writes)
            finally:
                gripper.close()
                fake.close()

    def test_close_never_opens_or_resets_device(self):
        self.connect()
        self.gripper.grip(20., timeout=1.)
        before = list(self.fake.writes)
        self.gripper.close()
        self.assertEqual(before, self.fake.writes)
        self.assertTrue(self.fake.grip)

    def test_robot_state_check_failure_after_write_does_not_release(self):
        self.connect()
        calls = []
        def check():
            calls.append(1)
            if len(calls) > 1:
                raise RuntimeError('fake robot left STANDBY')
        with self.assertRaises(RuntimeError):
            self.gripper.grip(20., timeout=1., check_state=check)
        self.assertEqual(1, len(self.fake.writes))
        with self.assertRaises(SelectionError):
            self.gripper.release(timeout=.2)

    def test_concurrent_gripper_request_is_rejected(self):
        self.connect()
        self.gripper._lock.acquire()
        try:
            with self.assertRaises(SelectionError) as raised:
                self.gripper.grip(20., timeout=.2)
            self.assertEqual(Code.BUSY, raised.exception.code)
            self.assertEqual([], self.fake.writes)
        finally:
            self.gripper._lock.release()

    def test_release_requires_verified_open_width(self):
        self.connect()
        with self.assertRaises(SelectionError):
            self.gripper.release(width_mm=50., timeout=.2)
        self.assertEqual([], self.fake.writes)

    def test_configuration_requires_physical_confirmation(self):
        for settings in (replace(self.fake.settings, unit_id=63),
                         replace(self.fake.settings, mounting_confirmed=False),
                         replace(self.fake.settings, fingertip_offset_confirmed=False),
                         replace(self.fake.settings, force_limit_n=41.),
                         replace(self.fake.settings, host=None)):
            with self.assertRaises(SelectionError):
                RG2ModbusGripper(settings).connect(allow_real_gripper=True)


@unittest.skipUnless(HAS_MODBUS, 'Modbus 통합은 Docker에서 검증')
class ModbusTransferTests(unittest.TestCase):
    def setUp(self):
        self.fixture = transfer_fixtures.ItemTransferTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.fake = FakeRG2()
        self.addCleanup(self.fake.close)
        self.gripper = RG2ModbusGripper(self.fake.settings).connect(allow_real_gripper=True)
        self.addCleanup(self.gripper.close)
        self.fixture.driver.gripper_controller = self.gripper
        # Direct Modbus feedback needs no invented robot IO pin or joint angle.
        self.fixture.driver.settings = replace(self.fixture.driver.settings,
            busy_index=None, grip_index=None, joint_name=None, open_joint_rad=None)

    def test_item_return_uses_modbus_for_gripper_and_records_destination(self):
        f = self.fixture
        report = f.run_step()
        self.assertTrue(report.status.success, report.status.message)
        self.assertEqual('SUCCESS', report.item_result.outcome)
        self.assertEqual('ON_TRAY', f.db.list_items('u1')[0]['status'])
        self.assertEqual(6, f.transport.moves)
        self.assertEqual([[80, 1000, 16], [100, 200, 16], [80, 1000, 16]], self.fake.writes)
        self.assertFalse(any(key in ('gripper_command', 'get_tool_digital_input') for key, _, _ in f.transport.calls))

    def test_missing_grip_blocks_lift_and_unknown_is_persisted(self):
        f = self.fixture
        self.fake.has_object = False
        f.step = replace(f.step, timeout_seconds=.08)
        report = f.run_step()
        self.assertFalse(report.status.success)
        self.assertEqual('UNKNOWN', report.item_result.outcome)
        self.assertEqual(2, f.transport.moves)
        before = list(self.fake.writes)
        self.assertTrue(f.run_step().replayed)
        self.assertEqual(before, self.fake.writes)

    def test_lost_modbus_ack_is_not_repeated_after_executor_restart(self):
        f = self.fixture
        self.fake.drop_ack = True
        report = f.run_step()
        self.assertEqual('UNKNOWN', report.item_result.outcome)
        before = list(self.fake.writes)
        f.restart()
        self.assertTrue(f.run_step().replayed)
        self.assertEqual(before, self.fake.writes)
        self.assertEqual(1, len(before))

    def test_modbus_mode_does_not_create_ros_gripper_client_or_subscription(self):
        f = self.fixture
        node = ros_fixtures.FakeNode(f.transport, f.driver.settings)
        backend = connect_doosan_backend(node, f.driver.teaching, f.driver.policy, f.driver.settings,
            allow_real_robot=True, validate_path=f.path, gripper_controller=self.gripper,
            service_types=ros_fixtures.fake_types(), callback_group=object())
        self.addCleanup(backend.transport.close)
        self.assertEqual(8, len(node.clients))
        self.assertIsNone(node.subscription)
        self.assertNotIn('gripper_command', backend.transport.clients)


HAS_ROS = all(importlib.util.find_spec(name) is not None
              for name in ('rclpy', 'lockerbot_interfaces', 'dsr_msgs2', 'onrobot_rg_msgs'))


@unittest.skipUnless(HAS_MODBUS and HAS_ROS, 'Docker ROS+Modbus 통합 타입 미설치')
class ModbusActionTests(unittest.TestCase):
    def setUp(self):
        from test_robot_executor_node import NativeRobotExecutorTests
        self.native = NativeRobotExecutorTests()
        self.native.setUp()
        self.addCleanup(self.native.doCleanups)
        self.fake = FakeRG2()
        self.addCleanup(self.fake.close)
        self.gripper = RG2ModbusGripper(self.fake.settings).connect(allow_real_gripper=True)
        self.addCleanup(self.gripper.close)
        self.native.fixture.driver.gripper_controller = self.gripper

    def test_action_request_uses_ros_arm_and_modbus_gripper_then_records(self):
        response = self.native.send()
        self.assertTrue(response.result.status.success, response.result.status.message)
        self.assertEqual('SUCCESS', response.result.item_result.outcome)
        self.assertEqual('ON_TRAY', self.native.fixture.db.list_items('u1')[0]['status'])
        self.assertEqual(6, self.native.fixture.transport.moves)
        self.assertEqual(0, self.native.fixture.transport.commands)
        self.assertEqual(3, len(self.fake.writes))

    def test_lost_modbus_ack_returns_unknown_without_duplicate_write(self):
        self.fake.drop_ack = True
        response = self.native.send()
        self.assertFalse(response.result.status.success)
        self.assertEqual('UNKNOWN', response.result.item_result.outcome)
        self.assertEqual(1, len(self.fake.writes))
        replay = self.native.send()
        self.assertEqual(response.result.item_result, replay.result.item_result)
        self.assertEqual(1, len(self.fake.writes))
