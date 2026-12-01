#!/usr/bin/env python3
"""실측 TCP 작업 좌표를 티칭 JSON 항목으로 출력한다. 로봇 연결·파일 수정 없음."""

import argparse
import json

from lockerbot_return_selection.teaching_conversion import teaching_entry_from_dsr


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", nargs=6, type=float, required=True,
                        metavar=("X_MM", "Y_MM", "Z_MM", "A_DEG", "B_DEG", "C_DEG"))
    parser.add_argument("--space", choices=("task", "joint"), required=True,
                        help="task=작업 좌표(posx). joint 관절각은 거절합니다.")
    parser.add_argument("--mode", choices=("absolute", "relative"), required=True)
    parser.add_argument("--reference", choices=("base", "tool", "user"), required=True)
    parser.add_argument("--confirmed-taught", action="store_true",
                        help="실물에서 이 위치를 확인한 경우에만 taught=true로 출력")
    values = parser.parse_args(args)
    try:
        entry = teaching_entry_from_dsr(
            values.pose, space=values.space, mode=values.mode,
            reference=values.reference, taught=values.confirmed_taught,
        )
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(entry, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
