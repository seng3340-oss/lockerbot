#!/usr/bin/env python3
"""Offline configuration checker. Does not import pymodbus or create clients."""
import json
from pathlib import Path
from lockerbot_return_selection.modbus_gripper import load_modbus_settings


def main():
    settings = load_modbus_settings(Path(__file__).resolve().with_name('modbus_gripper.json'))
    try:
        settings.require_ready()
        ready, message = True, 'Modbus 설정 검사 완료; 장비 연결은 수행하지 않았습니다.'
    except Exception as exc:
        ready, message = False, str(exc)
    print(json.dumps(dict(status='OK' if ready else 'STATE_UNKNOWN', configuration_ready=ready,
                         execution_enabled=settings.enabled, service_clients_created=0,
                         modbus_clients_created=0, gripper_motion_executed=False, message=message),
                     ensure_ascii=False, indent=2))
    return 0 if ready else 1


if __name__ == '__main__':
    raise SystemExit(main())
