"""Restart entry point: replay saved results only, never instantiate an executor."""

import argparse
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
DEV_ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description="재시작 후 보존된 반환 결과의 DB 기록만 복구")
    parser.add_argument("--run-dir", required=True, help="기존 복구 폴더. 상대 경로는 이 스크립트 기준")
    args = parser.parse_args()
    try:
        from lockerbot_return_selection.reference import reference_root
        source = reference_root(DEV_ROOT) / "ws_cobot2/src/lockerbot_storage"
        expected = source / "lockerbot_storage/__init__.py"
        if not expected.is_file():
            raise ValueError(f"기존 저장 모듈 경로를 확인하세요: {expected}")
        sys.path.insert(0, str(source))
        import lockerbot_storage
        if Path(lockerbot_storage.__file__).resolve() != expected.resolve():
            raise ValueError("다른 작업 경로의 저장 모듈이 로드되었습니다.")
        from lockerbot_return_selection.recovery import RecoveryStore
        path = Path(args.run_dir).expanduser()
        path = path if path.is_absolute() else DEV_ROOT / path
        with RecoveryStore(path) as store:
            report = store.recover_records()
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report["record_success"] else 1
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
