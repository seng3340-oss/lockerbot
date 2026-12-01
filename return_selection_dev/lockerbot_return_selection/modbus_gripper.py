"""OnRobot RG2 V2 Compute Box Modbus/TCP. Imports never connect or import pymodbus.

Protocol: bundled OnRobot manual, section 6.2, pp. 51-52 and 56-57.
Use PyModbus 3.16.2 already installed in the teammate Docker image, not the host.
"""
from dataclasses import dataclass
from decimal import Decimal
import ipaddress
import json
import math
from pathlib import Path
import threading
import time

from .demo_config import _unique_pairs, _invalid_number
from .selection import Code, SelectionError


def _number(value, name, lower, upper):
    if type(value) not in (int, float) or not math.isfinite(value) or not lower <= value <= upper:
        raise SelectionError(Code.INVALID_REQUEST, f"{name}: {lower}~{upper} 범위의 유한한 숫자가 필요합니다.")
    return float(value)


def _tenths(value, name, upper):
    _number(value, name, 0, upper)
    scaled = Decimal(str(value)) * 10
    if scaled != scaled.to_integral_value():
        raise SelectionError(Code.INVALID_REQUEST, f"{name}: 0.1 단위로 입력하세요.")
    return int(scaled)


@dataclass(frozen=True)
class RG2ModbusSettings:
    enabled: bool = False
    host: str | None = None
    port: int = 502
    unit_id: int | None = None
    mounting_confirmed: bool = False
    force_limit_n: float | None = None
    grip_force_n: float | None = None
    release_force_n: float | None = None
    open_width_mm: float | None = None
    width_tolerance_mm: float | None = None
    fingertip_offset_mm: float | None = None
    fingertip_offset_confirmed: bool = False
    io_timeout_seconds: float = .5
    poll_seconds: float = .05

    def require_ready(self):
        if self.enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "RG2 Modbus 실행은 기본 비활성 상태입니다.")
        try:
            ipaddress.ip_address(self.host)
        except (ValueError, TypeError) as exc:
            raise SelectionError(Code.STATE_UNKNOWN, "확인한 Compute Box IP가 필요합니다.") from exc
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise SelectionError(Code.INVALID_REQUEST, "유효한 TCP 포트가 필요합니다.")
        if self.mounting_confirmed is not True or type(self.unit_id) is not int or self.unit_id not in (65, 66, 67):
            raise SelectionError(Code.STATE_UNKNOWN, "RG2 장착 방식과 unit ID(65/66/67) 확인이 필요합니다.")
        limit = _number(self.force_limit_n, "force_limit_n", .1, 40)
        for name in ("grip_force_n", "release_force_n"):
            value = getattr(self, name)
            _number(value, name, .1, limit)
            _tenths(value, name, 40)
        _tenths(self.open_width_mm, "open_width_mm", 110)
        if self.open_width_mm <= 0:
            raise SelectionError(Code.INVALID_REQUEST, "개방 폭은 양수여야 합니다.")
        _number(self.width_tolerance_mm, "width_tolerance_mm", .01, 5)
        _number(self.io_timeout_seconds, "io_timeout_seconds", .01, 5)
        _number(self.poll_seconds, "poll_seconds", .001, 1)
        if self.fingertip_offset_confirmed is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "실측 fingertip offset 확인이 필요합니다.")
        offset = _number(self.fingertip_offset_mm, "fingertip_offset_mm", -110, 110)
        if Decimal(str(offset)) * 10 != (Decimal(str(offset)) * 10).to_integral_value():
            raise SelectionError(Code.INVALID_REQUEST, "fingertip offset은 0.1mm 단위여야 합니다.")


def load_modbus_settings(path):
    data = json.loads(Path(path).read_text(), object_pairs_hook=_unique_pairs, parse_constant=_invalid_number)
    if (type(data) is not dict or type(data.get("schema_version")) is not int
            or data.pop("schema_version", None) != 1):
        raise ValueError("RG2 Modbus schema_version은 1이어야 합니다.")
    expected = set(RG2ModbusSettings.__dataclass_fields__)
    if set(data) != expected:
        raise ValueError("RG2 Modbus 설정 필드가 누락되었거나 알 수 없는 필드가 있습니다.")
    for key in ("enabled", "mounting_confirmed", "fingertip_offset_confirmed"):
        if type(data[key]) is not bool:
            raise ValueError(f"{key}는 bool이어야 합니다.")
    return RG2ModbusSettings(**data)


@dataclass(frozen=True)
class RG2State:
    width_mm: float                 # Register 275; includes configured fingertip offset.
    raw_width_mm: float             # Register 267; aluminium finger geometry.
    fingertip_offset_mm: float      # Register 258; signed int16.
    busy: bool
    grip_detected: bool
    status_bits: int
    received_at: float              # Local monotonic receipt, never a fabricated joint angle.


class RG2ModbusGripper:
    def __init__(self, settings, *, client_factory=None, clock=time.monotonic, sleep=time.sleep):
        self.settings, self.clock, self.sleep = settings, clock, sleep
        self._client_factory = client_factory
        self._client = None
        self._lock = threading.Lock()
        self._faulted = False
        self._closed = False

    def require_ready(self):
        self.settings.require_ready()
        if self._faulted or self._closed:
            raise SelectionError(Code.STATE_UNKNOWN, "Modbus 통신·동작 결과 확인이 필요합니다. 자동 재연결하지 않습니다.")
        if self._client is None or not self._client.connected:
            raise SelectionError(Code.STATE_UNKNOWN, "명시적으로 연결한 Modbus 세션이 필요합니다.")

    def connect(self, *, allow_real_gripper=False):
        # This gate precedes importing/constructing a real network client.
        self.settings.require_ready()
        if allow_real_gripper is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "실제 Modbus 연결은 기본 비활성 상태입니다.")
        with self._lock:
            if self._client is not None or self._faulted or self._closed:
                raise SelectionError(Code.STATE_UNKNOWN, "동일 객체로 재접속하지 않습니다. 이전 동작 상태부터 확인하세요.")
            factory = self._client_factory
            if factory is None:
                from pymodbus import __version__
                if __version__ != "3.16.2":
                    raise RuntimeError("Docker의 pymodbus==3.16.2 환경을 사용하세요.")
                from pymodbus.client import ModbusTcpClient
                factory = ModbusTcpClient
            self._client = factory(self.settings.host, port=self.settings.port,
                                   timeout=self.settings.io_timeout_seconds, retries=0)
            try:
                if not self._client.connect():
                    raise ConnectionError("Compute Box 연결을 확인하지 못했습니다.")
                self._read(self.clock() + self.settings.io_timeout_seconds)
            except Exception:
                self._fault()
                raise
        return self

    def _fault(self):
        self._faulted = True
        if self._client is not None:
            self._client.close()

    def close(self):
        # Disconnect only. NEVER opens the fingers, resets power, or moves a robot.
        with self._lock:
            self._closed = True
            if self._client is not None:
                self._client.close()

    def _remaining(self, deadline):
        value = deadline - self.clock()
        if value <= 0:
            raise TimeoutError("RG2 완료 확인 제한 시간 초과")
        return value

    def _call(self, method, deadline, **fields):
        self.require_ready()
        timeout = min(self.settings.io_timeout_seconds, self._remaining(deadline))
        # Pinned sync PyModbus recv() reads timeout_connect; bound every IO to
        # the remaining operation budget. No library-level request retry.
        self._client.comm_params.timeout_connect = timeout
        self._client.transaction.comm_params.timeout_connect = timeout
        if self._client.socket is not None:
            self._client.socket.settimeout(timeout)
        response = getattr(self._client, method)(device_id=self.settings.unit_id, **fields)
        self._remaining(deadline)
        if response is None or response.isError():
            raise OSError("Modbus 응답 없음 또는 장치 예외 응답")
        if response.dev_id != self.settings.unit_id:
            raise OSError("Modbus 응답 unit ID가 요청과 다릅니다.")
        return response

    def _read(self, deadline):
        response = self._call("read_holding_registers", deadline, address=258, count=18)
        registers = response.registers
        if response.function_code != 3 or len(registers) != 18 or any(
                type(value) is not int or not 0 <= value <= 65535 for value in registers):
            raise OSError("잘못된 RG2 상태 레지스터 응답")
        bits = registers[10]  # ONE packed bit field at 268, not 268..274 separate booleans.
        if bits & ~0x03:
            raise SelectionError(Code.STATE_UNKNOWN, "RG2 안전 스위치·안전 회로 또는 알 수 없는 상태 비트가 활성화되었습니다.")
        offset = registers[0] - 65536 if registers[0] >= 32768 else registers[0]
        if offset != int(Decimal(str(self.settings.fingertip_offset_mm)) * 10):
            raise SelectionError(Code.STATE_UNKNOWN, "실제 fingertip offset이 확인된 설정과 다릅니다.")
        if registers[9] > 1100 or registers[17] > 1100:
            raise SelectionError(Code.STATE_UNKNOWN, "RG2 폭 피드백이 장치 범위를 벗어났습니다.")
        return RG2State(registers[17] / 10, registers[9] / 10, offset / 10,
                        bool(bits & 1), bool(bits & 2), bits, self.clock())

    def read_status(self, timeout):
        _number(timeout, "timeout", .001, 3600)
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, "다른 RG2 요청을 처리 중입니다.")
        try:
            return self._read(self.clock() + timeout)
        except Exception:
            self._fault()
            raise
        finally:
            self._lock.release()

    def grip(self, width_mm, *, timeout, force_n=None, check_state=None):
        return self._move(width_mm, self.settings.grip_force_n if force_n is None else force_n,
                          True, timeout, check_state)

    def release(self, *, timeout, width_mm=None, force_n=None, check_state=None):
        return self._move(self.settings.open_width_mm if width_mm is None else width_mm,
                          self.settings.release_force_n if force_n is None else force_n,
                          False, timeout, check_state)

    def _move(self, width_mm, force_n, gripping, timeout, check_state):
        self.require_ready()
        width = _tenths(width_mm, "width_mm", 110)
        force = _tenths(force_n, "force_n", self.settings.force_limit_n)
        if force <= 0:
            raise SelectionError(Code.INVALID_REQUEST, "파지력은 양수여야 합니다.")
        if not gripping and abs(width_mm - self.settings.open_width_mm) > self.settings.width_tolerance_mm:
            raise SelectionError(Code.INVALID_REQUEST, "해제는 확인한 개방 폭에서만 허용합니다.")
        _number(timeout, "timeout", .001, 3600)
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, "다른 RG2 요청을 처리 중입니다.")
        attempted = False
        try:
            deadline = self.clock() + timeout
            initial = self._read(deadline)
            if initial.busy:
                raise SelectionError(Code.BUSY, "RG2가 이미 동작 중입니다.")
            if gripping and initial.grip_detected:
                raise SelectionError(Code.STATE_UNKNOWN, "기존 파지 물품을 확인하기 전 새 집기를 차단합니다.")
            if callable(check_state):
                check_state()
            attempted = True
            response = self._call("write_registers", deadline, address=0, values=[force, width, 16])
            if response.function_code != 16 or response.address != 0 or response.count != 3:
                raise OSError("RG2 명령 쓰기 확인 응답이 다릅니다.")
            while True:
                if callable(check_state):
                    check_state()
                state = self._read(deadline)
                if not state.busy:
                    if gripping and state.grip_detected:
                        return state
                    if not gripping and not state.grip_detected and abs(state.width_mm - width_mm) <= self.settings.width_tolerance_mm:
                        return state
                self.sleep(min(self.settings.poll_seconds, self._remaining(deadline)))
        except Exception:
            # A lost write acknowledgement may mean the device DID move.
            # Never resend, reconnect, release, or power-cycle automatically.
            if attempted:
                self._fault()
            raise
        finally:
            self._lock.release()
