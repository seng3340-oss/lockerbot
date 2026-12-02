#!/usr/bin/env python3
"""Existing OnRobot ROS driver transport for PyModbus 3.16.2.

Only the driver's explicit startup connects. A failed/uncertain request latches
an error; commands are never automatically resent, reconnected or released.
"""
import math
import threading
from pymodbus.client import ModbusTcpClient
from onrobot_rg_control.onrobot_rg_communication.comBase import OnRobotCommunicationBase

# A fully opened RG2 reports slightly more than its nominal stroke (observed 1106 = 110.6 mm vs
# max_width 1100). Accept up to 2.0 mm over the nominal width; anything beyond is still treated as
# a corrupt read. Commands are still clamped to max_width by OnRobotRGControllerServer.
WIDTH_TOLERANCE_UNITS = 20  # 0.1 mm units


class communication(OnRobotCommunicationBase):
    def __init__(self, base):
        self.base = base
        self.client = None
        self.lock = threading.Lock()
        self.logger = base.get_logger()
        self._faulted = False

    def connectToDevice(self, ip, port: int, changer_addr=65):
        with self.lock:
            if self.client is not None or self._faulted:
                raise RuntimeError('Check device state before reconnecting')
            self.changer_addr = changer_addr
            self.client = ModbusTcpClient(host=ip, port=port, timeout=1, retries=0)
            if not self.client.connect():
                self._faulted = True
                self.client.close()
                raise ConnectionError('OnRobot connection failed')
            self.logger.info('OnRobot connected')

    def disconnectFromDevice(self):
        with self.lock:
            self._faulted = True
            if self.client is not None:
                self.client.close()

    def _request(self, method, device_id=None, **fields):
        if self._faulted or self.client is None or not self.client.connected:
            raise ConnectionError('OnRobot session unavailable; automatic reconnect disabled')
        try:
            target = self.changer_addr if device_id is None else device_id
            result = getattr(self.client, method)(device_id=target, **fields)
            if result is None or result.isError() or result.dev_id != target:
                raise OSError('Invalid OnRobot Modbus response')
            return result
        except Exception:
            self._faulted = True
            self.client.close()
            raise

    def sendCommand(self, force: float, joint_angle: float, command_type: int):
        width = self.base.jointValueToWidth(joint_angle) * 10000
        force_units = force * 10
        if (not math.isfinite(width) or not math.isfinite(force_units)
                or not 0 <= width <= self.base.max_width + 1e-6
                or not 0 <= force_units <= self.base.max_force
                or command_type not in (1, 8, 16)):
            raise ValueError('Invalid OnRobot force, width or control')
        # Round conversion noise rather than truncating a requested integer width.
        message = [round(force_units), round(width), command_type]
        with self.lock:
            response = self._request('write_registers', address=0, values=message)
            if (response.function_code, response.address, response.count) != (16, 0, 3):
                self._faulted = True
                self.client.close()
                raise OSError('OnRobot command acknowledgement mismatch')

    def restartPowerCycle(self):
        # Explicit operator service only; never called as error recovery.
        with self.lock:
            return self._request('write_register', device_id=63, address=0, value=2)

    def getStatus(self):
        with self.lock:
            response = self._request('read_holding_registers', address=258, count=18)
            registers = response.registers
            if (response.function_code != 3 or len(registers) != 18
                    or any(type(v) is not int or not 0 <= v <= 65535 for v in registers)
                    or registers[9] > self.base.max_width + WIDTH_TOLERANCE_UNITS
                    or registers[17] > self.base.max_width + WIDTH_TOLERANCE_UNITS
                    or registers[10] > 255):
                self._faulted = True
                self.client.close()
                raise OSError('Invalid OnRobot status registers')
        bits = registers[10]  # 268 is ONE packed bit field; 269..274 are reserved.
        offset = registers[0] - 65536 if registers[0] >= 32768 else registers[0]
        self.busy = bool(bits & 1)
        self.joint_angle = self.base.widthToJointValue(registers[9] / 10000)
        return {
            'offset': offset / 10,
            'depth': registers[5] / 10,
            'relative_depth': registers[6] / 10,
            'relative_width': registers[9] / 10,
            'joint_angle': self.joint_angle,
            'busy': bool(bits & 1), 'grip': bool(bits & 2),
            's1_p': bool(bits & 4), 's1_t': bool(bits & 8),
            's2_p': bool(bits & 16), 's2_t': bool(bits & 32),
            'safety': bool(bits & 64), 'status_bits': bits,
            'offset_units': registers[0], 'raw_width_units': registers[9],
            'width_units': registers[17], 'width': registers[17] / 10,
        }
