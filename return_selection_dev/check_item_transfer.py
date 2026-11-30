#!/usr/bin/env python3
"""Offline configuration check only. Never imports ROS transport or moves a robot."""
import argparse
import json
from pathlib import Path

from lockerbot_return_selection.item_transfer import load_transfer_policy
from lockerbot_return_selection.robot_connection import load_connection_policy
from lockerbot_return_selection.doosan_driver import load_driver_settings
from lockerbot_return_selection.teaching import load_teaching


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=root / "item_transfer.json")
    args = parser.parse_args()
    report = {"status": "STATE_UNKNOWN", "configuration_ready": False,
              "real_robot_connected": False, "service_clients_created": 0,
              "robot_motion_executed": False}
    try:
        policy = load_transfer_policy(args.config)
        report["execution_enabled"] = policy.execution_enabled
        policy.require_ready()
        teaching = load_teaching(root / "robot_teaching.json")
        connection = load_connection_policy(root / "robot_connection.json")
        settings = load_driver_settings(root / "doosan_driver.json")
        settings.require_ready(teaching, connection, gripper=True)
        connection.workspace.validate(teaching, teaching.require(tuple(e.name for e in teaching.entries)))
        report.update(status="OK", configuration_ready=True,
                      message="설정 확인만 완료했습니다. 실제 인식·TF·경로·기록·실행 연결은 별도입니다.")
    except (ValueError, TypeError, OSError) as exc:
        report["message"] = str(exc)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["configuration_ready"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
