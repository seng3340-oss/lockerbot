"""Check teaching completeness only. No database, ROS client or driver is used."""

import argparse
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from lockerbot_return_selection.teaching import load_teaching


def main():
    parser=argparse.ArgumentParser(description="티칭 설정 확인 전용. 로봇은 움직이지 않습니다.")
    parser.add_argument("--config",default="robot_teaching.json")
    args=parser.parse_args()
    try:
        path=Path(args.config).expanduser()
        path=path if path.is_absolute() else Path(__file__).resolve().parent/path
        teaching=load_teaching(path)
        issues=teaching.missing()
        report={"config_path":str(teaching.path),"status":"STATE_UNKNOWN" if issues else "OK",
                "teaching_complete":not issues,"pose_count":len(teaching.entries),
                "base_frame":teaching.base_frame,"tcp_frame":teaching.tcp_frame,
                "missing_fields":issues,"robot_motion_executed":False,"driver_connected":False}
        print(json.dumps(report,ensure_ascii=False,indent=2))
        return 1 if issues else 0
    except (OSError,ValueError) as exc:
        parser.error(str(exc))


if __name__=="__main__":
    raise SystemExit(main())
