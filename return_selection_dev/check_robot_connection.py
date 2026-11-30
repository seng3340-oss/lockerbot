"""Offline connection-config inspection. No backend, ROS client or SDK is created."""

import argparse
import json
from pathlib import Path
import sys

sys.dont_write_bytecode=True
from lockerbot_return_selection.teaching import load_teaching
from lockerbot_return_selection.robot_connection import load_connection_policy


def main():
    parser=argparse.ArgumentParser(description="티칭·작업 범위·실행 활성화 설정 확인 전용. 로봇은 움직이지 않습니다.")
    parser.add_argument("--teaching",default="robot_teaching.json")
    parser.add_argument("--connection",default="robot_connection.json")
    args=parser.parse_args()
    root=Path(__file__).resolve().parent
    def resolve(value):
        path=Path(value).expanduser()
        return path if path.is_absolute() else root/path
    issues=[]
    try:
        teaching=load_teaching(resolve(args.teaching))
        policy=load_connection_policy(resolve(args.connection))
        issues.extend(teaching.missing())
        if not issues:
            poses=teaching.require(tuple(e.name for e in teaching.entries))
            try:policy.workspace.validate(teaching,poses)
            except ValueError as exc:issues.append({"field":"workspace","message":str(exc)})
        elif (not policy.workspace.confirmed or policy.workspace.minimum is None or policy.workspace.maximum is None):
            issues.append({"field":"workspace","message":"실측·확인한 작업 범위가 필요합니다."})
        if not policy.execution_enabled:
            issues.append({"field":"execution_enabled","message":"실제 연결 실행은 기본 비활성 상태입니다."})
        enabled=policy.execution_enabled
    except (OSError,ValueError,TypeError) as exc:
        issues.append({"field":"configuration","message":str(exc)})
        enabled=False
    print(json.dumps({"status":"STATE_UNKNOWN" if issues else "OK","connection_configuration_ready":not issues,
        "execution_enabled":enabled,"issues":issues,"backend_connected":False,
        "motion_allowed":False,"robot_motion_executed":False},ensure_ascii=False,indent=2))
    return 1 if issues else 0


if __name__=="__main__":
    raise SystemExit(main())
