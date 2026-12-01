#!/usr/bin/env python3
"""pymodbus 3.10+ 호환 계층 — 기존 OnRobot 드라이버(slave= 호출)를 수정 없이 실행한다.

배경
  coop1에서 설치한 onrobot_rg_control 은 ``client.write_registers(..., slave=65)`` 처럼
  pymodbus 3.6~3.9 의 ``slave=`` 인자를 사용한다(setup.py: pymodbus>=3.6,<3.10).
  실험실 컨테이너(soeun0127/ros2-robot-dev:jazzy-rs)에는 pymodbus 3.16.2가 있고,
  여기서는 같은 값을 ``device_id=`` 로 받으므로 그대로 호출하면 TypeError 가 난다.

동작
  ModbusClientMixin 의 공개 메서드 중 ``device_id`` 를 받는데 ``slave`` 는 받지 않는 것에
  래퍼를 씌워 ``slave=``/``unit=`` 를 ``device_id=`` 로 바꿔 전달한다.
  - ROS 서비스/토픽/액션 이름과 메시지 형식에는 손대지 않는다(드라이버가 그대로 노출).
  - 워크스페이스 소스, pip 설치본, 시스템 pymodbus 는 수정하지 않는다. 프로세스 메모리에서만 적용된다.
  - pymodbus 가 ``slave=`` 를 직접 받는 구버전이면 아무것도 하지 않는다.
  - ``pymodbus`` 를 쓰지 않는 파이썬 프로세스에서는 import 하지 않는다(지연 적용).

사용
  * start_lockerbot_lab_driver.sh 가 이 파일을 컨테이너의 ``/opt/lockerbot_compat/sitecustomize.py``
    로 읽기 전용 마운트하고 PYTHONPATH 에 넣는다. ``sitecustomize`` 이름으로 import 되면 자동 적용된다.
  * ``python3 lab_modbus_compat.py --report``      적용 상태만 출력
  * ``python3 lab_modbus_compat.py --self-test``   127.0.0.1 의 가짜 Modbus 서버로 검증(장비 접속 없음)
"""

from __future__ import annotations

import functools
import importlib.abc
import importlib.machinery
import importlib.util
import inspect
import os
import socket
import sys
import threading
import time

_TARGET_MODULE = "pymodbus.client.mixin"
_LEGACY_NAMES = ("slave", "unit")
_MARK = "_lockerbot_slave_compat"
_state = {"installed": False, "patched": [], "pymodbus": None, "skipped": None}


def _wrap(function):
    """slave=/unit= 를 device_id= 로 바꿔 원래 메서드를 호출하는 래퍼."""

    @functools.wraps(function)
    def wrapper(self, *args, **kwargs):
        for legacy in _LEGACY_NAMES:
            if legacy in kwargs:
                value = kwargs.pop(legacy)
                if kwargs.get("device_id", value) != value:
                    raise TypeError(f"{legacy}= 와 device_id= 값이 서로 다릅니다.")
                kwargs["device_id"] = value
        return function(self, *args, **kwargs)

    setattr(wrapper, _MARK, True)
    return wrapper


def patch_mixin(mixin) -> list:
    """ModbusClientMixin 클래스를 제자리에서 패치하고 패치한 메서드 이름을 반환한다."""
    patched = []
    for name, function in inspect.getmembers(mixin, inspect.isfunction):
        if name.startswith("_") or getattr(function, _MARK, False):
            continue
        parameters = inspect.signature(function).parameters
        if "device_id" in parameters and not any(n in parameters for n in _LEGACY_NAMES):
            setattr(mixin, name, _wrap(function))
            patched.append(name)
    _state["patched"] = sorted(set(_state["patched"]) | set(patched))
    return patched


class _PatchingLoader(importlib.abc.Loader):
    def __init__(self, inner):
        self._inner = inner

    def create_module(self, spec):
        return self._inner.create_module(spec)

    def exec_module(self, module):
        self._inner.exec_module(module)
        mixin = getattr(module, "ModbusClientMixin", None)
        if mixin is not None:
            patch_mixin(mixin)

    def __getattr__(self, name):  # get_source 등은 원래 로더에 위임
        return getattr(self._inner, name)


class _Finder(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname != _TARGET_MODULE:
            return None
        spec = importlib.machinery.PathFinder.find_spec(fullname, path)
        if spec is not None and spec.loader is not None:
            spec.loader = _PatchingLoader(spec.loader)
        return spec


def install() -> None:
    """호환 계층을 설치한다(여러 번 불러도 안전). LOCKERBOT_MODBUS_COMPAT=0 이면 끈다."""
    if _state["installed"] or os.environ.get("LOCKERBOT_MODBUS_COMPAT", "1") == "0":
        return
    _state["installed"] = True
    mixin_module = sys.modules.get(_TARGET_MODULE)
    if mixin_module is not None:
        patch_mixin(mixin_module.ModbusClientMixin)
    else:
        sys.meta_path.insert(0, _Finder())


def _chain_next_sitecustomize() -> None:
    """sitecustomize 이름으로 가려진 원래(시스템) sitecustomize 가 있으면 이어서 실행한다."""
    here = os.path.dirname(os.path.abspath(__file__))
    others = [p for p in sys.path if p and os.path.abspath(p) != here]
    spec = importlib.machinery.PathFinder.find_spec("sitecustomize", others)
    if spec is not None and spec.loader is not None:
        try:
            spec.loader.exec_module(importlib.util.module_from_spec(spec))
        except Exception:  # noqa: BLE001 - 보조 훅 실패가 노드 기동을 막지 않게 한다
            pass


def describe() -> dict:
    """pymodbus 버전과 적용 상태를 반환한다(이 호출이 pymodbus 를 import 한다)."""
    import pymodbus
    from pymodbus.client.mixin import ModbusClientMixin

    parameters = inspect.signature(ModbusClientMixin.write_registers).parameters
    return {
        "pymodbus": pymodbus.__version__,
        "api": "device_id" if "device_id" in parameters else "slave",
        "slave_alias_active": bool(getattr(ModbusClientMixin.write_registers, _MARK, False)),
        "patched_methods": len(_state["patched"]),
    }


# --------------------------------------------------------------------------- 자체 검사


def _free_loopback_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class _FakeGripperServer:
    """127.0.0.1 에서만 듣는 가짜 OnRobot Modbus 서버(unit 65, holding register 400개)."""

    def __init__(self, unit: int, port: int):
        import asyncio

        self.unit, self.port = unit, port
        self.loop = asyncio.new_event_loop()
        self.server = None
        self.error = None
        self._ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _context(self):
        try:  # pymodbus 3.12+ (SimData/SimDevice)
            from pymodbus.simulator import DataType, SimData, SimDevice
            return SimDevice(self.unit, simdata=[
                SimData(0, count=400, values=0, datatype=DataType.REGISTERS)])
        except ImportError:  # pymodbus 3.6~3.11
            from pymodbus.datastore import (
                ModbusSequentialDataBlock, ModbusServerContext, ModbusSlaveContext,
            )
            return ModbusServerContext(slaves={self.unit: ModbusSlaveContext(
                hr=ModbusSequentialDataBlock(0, [0] * 400))}, single=False)

    async def _serve(self):
        from pymodbus.server import ModbusTcpServer

        self.server = ModbusTcpServer(self._context(), address=("127.0.0.1", self.port))
        self.loop.call_later(0.3, self._ready.set)
        await self.server.serve_forever()

    def _run(self):
        import asyncio
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._serve())
        except Exception as error:  # noqa: BLE001
            self.error = error
            self._ready.set()

    def start(self):
        self.thread.start()
        self._ready.wait(5)
        if self.error is not None:
            raise RuntimeError(f"가짜 Modbus 서버 시작 실패: {self.error}")
        time.sleep(0.2)

    def stop(self):
        import asyncio
        if self.server is not None:
            try:
                asyncio.run_coroutine_threadsafe(self.server.shutdown(), self.loop).result(5)
            except Exception:  # noqa: BLE001
                pass


class _StubBase:
    """OnRobotRGNode 대신 쓰는 RG2 테스트 객체. ROS 노드를 만들지 않는다."""

    max_force = 400
    max_width = 1100

    @staticmethod
    def get_logger():
        import logging

        return logging.getLogger("lockerbot.modbus.selftest")

    @staticmethod
    def jointValueToWidth(value):
        return float(value)

    @staticmethod
    def widthToJointValue(value):
        return float(value)


def self_test(require_overlay: bool = False) -> int:
    """슬레이브 호출이 device_id 로 변환되어 서버의 unit 65 에 도달하는지 확인한다."""
    failures = []
    import logging
    logging.getLogger("pymodbus").setLevel(logging.CRITICAL)  # 가짜 서버의 패킷 추적 출력 억제

    def check(label: str, ok: bool, detail: str = ""):
        print(f"  [{'OK' if ok else 'FAIL'}] {label}" + (f" — {detail}" if detail else ""))
        if not ok:
            failures.append(label)

    install()
    try:
        info = describe()
    except ImportError as error:
        print(f"  [FAIL] pymodbus import 실패: {error}")
        return 1
    print(f"  pymodbus {info['pymodbus']} (API={info['api']})")
    if info["api"] == "device_id":
        check("slave= 별칭 활성", info["slave_alias_active"], f"래핑 {info['patched_methods']}개 메서드")
        from pymodbus.client.mixin import ModbusClientMixin
        raw = ModbusClientMixin.write_registers.__wrapped__
        try:
            raw(None, 0, [1], slave=65)
            check("대조군: 패치 전 slave= 는 거부됨", False, "TypeError 가 나야 합니다")
        except TypeError:
            check("대조군: 패치 전 slave= 는 거부됨(= 호환 계층이 필요한 이유)", True)
    else:
        check("구버전 pymodbus: slave= 직접 지원(래핑 불필요)", True)

    unit, port = 65, _free_loopback_port()
    server = _FakeGripperServer(unit, port)
    server.start()
    try:
        from pymodbus.client import ModbusTcpClient

        client = ModbusTcpClient(host="127.0.0.1", port=port, timeout=2)
        check("가짜 서버(127.0.0.1) 연결", bool(client.connect()))

        def readback(count=3):
            # 검증용 읽기는 새 API(device_id=)로만 한다 — 변환 계층과 독립된 경로.
            kw = {"device_id": unit} if info["api"] == "device_id" else {"slave": unit}
            return list(client.read_holding_registers(address=0, count=count, **kw).registers)

        reply = client.write_registers(address=0, values=[110, 5000, 16], slave=unit)
        check("write_registers(slave=65)", not reply.isError(), str(reply))
        check("서버 unit 65 레지스터 반영", readback() == [110, 5000, 16], str(readback()))
        reply = client.read_holding_registers(address=258, count=18, slave=unit)
        check("read_holding_registers(slave=65)", not reply.isError() and len(reply.registers) == 18)
        wrong = client.write_registers(address=0, values=[9, 9, 9], slave=7)
        check("다른 unit(7)은 서버가 거부 — unit 번호가 실제로 전달됨",
              wrong.isError() and readback() == [110, 5000, 16])

        try:
            from onrobot_rg_control.onrobot_rg_communication.comModbusTcp import communication
        except ImportError as error:
            if require_overlay:
                check("overlay onrobot_rg_control 통신 클래스 import", False, str(error))
            else:
                print(f"  [건너뜀] overlay 통신 클래스 없음({error}); 순수 pymodbus 경로만 검사")
        else:
            comm = communication(_StubBase())
            comm.connectToDevice("127.0.0.1", port, 65)
            comm.sendCommand(force=40.0, joint_angle=0.05, command_type=16)
            check("overlay communication.sendCommand → unit 65",
                  readback() == [400, 500, 16], str(readback()))
            status = comm.getStatus()
            check("overlay communication.getStatus 18개 레지스터 해석", "busy" in status and "width" in status)
            comm.disconnectFromDevice()
        client.close()
    finally:
        server.stop()

    print("  호환 계층 자체 검사:", "통과" if not failures else "실패 → " + ", ".join(failures))
    return 1 if failures else 0


def main(argv=None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--report", action="store_true", help="pymodbus 버전과 적용 상태 출력")
    parser.add_argument("--self-test", action="store_true", help="127.0.0.1 가짜 서버로 slave→device_id 변환 검증")
    parser.add_argument("--require-overlay", action="store_true", help="overlay 통신 클래스를 못 불러오면 실패")
    args = parser.parse_args(argv)
    if args.self_test:
        return self_test(args.require_overlay)
    install()
    print(describe())
    return 0


if __name__ == "sitecustomize":
    install()
    _chain_next_sitecustomize()
elif __name__ == "__main__":
    sys.exit(main())
