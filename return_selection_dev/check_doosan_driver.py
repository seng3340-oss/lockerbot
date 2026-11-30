"""Offline M0609/RG2 settings inspector; never creates a ROS client or SDK node."""

import argparse
import json
from pathlib import Path
import sys

sys.dont_write_bytecode=True
from lockerbot_return_selection.teaching import load_teaching
from lockerbot_return_selection.robot_connection import load_connection_policy
from lockerbot_return_selection.doosan_driver import load_driver_settings


def main():
    parser=argparse.ArgumentParser(description="두산/RG2 설정 검사 전용. 드라이버 연결·실행 없음")
    parser.add_argument("--teaching",default="robot_teaching.json")
    parser.add_argument("--connection",default="robot_connection.json")
    parser.add_argument("--driver",default="doosan_driver.json")
    args=parser.parse_args()
    def path(value):
        value=Path(value).expanduser()
        return value if value.is_absolute() else Path(__file__).resolve().parent/value
    issues=[];enabled=False
    try:
        teaching=load_teaching(path(args.teaching));policy=load_connection_policy(path(args.connection))
        settings=load_driver_settings(path(args.driver));enabled=settings.enabled
        issues.extend(teaching.missing())
        try:settings.require_ready(teaching,policy,gripper=settings.gripper_enabled)
        except ValueError as exc:issues.append({"field":"driver","message":str(exc)})
        if not issues:
            try:policy.workspace.validate(teaching,teaching.require(tuple(e.name for e in teaching.entries)))
            except ValueError as exc:issues.append({"field":"workspace","message":str(exc)})
    except (OSError,ValueError,TypeError) as exc:issues.append({"field":"configuration","message":str(exc)})
    print(json.dumps({"status":"STATE_UNKNOWN" if issues else "OK","driver_settings_ready":not issues,
        "driver_enabled":enabled,"issues":issues,"real_robot_connected":False,
        "service_clients_created":0,"robot_motion_executed":False},ensure_ascii=False,indent=2))
    return 1 if issues else 0


if __name__=="__main__":
    raise SystemExit(main())
