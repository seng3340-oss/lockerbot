#!/usr/bin/env python3
"""메인 전체 흐름 데모. 가짜 환경만 생성하고 실제 드라이버는 연결하지 않는다."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True

from lockerbot_return_selection.fake_main_runtime import FakeMainRuntime
from lockerbot_return_selection.main_executor import report_dict
from lockerbot_return_selection.selection import ReturnRequest
from lockerbot_return_selection.store_planning import StoreRequest


def load_scenario(path, name):
    data = json.loads(Path(path).read_text())
    scene = data["scenarios"][name]
    config = {"user": deepcopy(data["user"]), "items": deepcopy(data["items"])}
    config.update(deepcopy(scene))
    return config


def make_request(config, session_id, task_id):
    if config["operation"] == "STORE":
        return StoreRequest(session_id, task_id, tuple(config["item_ids"]))
    return ReturnRequest(session_id, task_id, config["operation"],
                         tuple(config.get("include_item_ids", [])),
                         tuple(config.get("exclude_item_ids", [])),
                         config.get("return_access_card", False))


def run_scenario(path, name, *, replay=False, retry_records=False):
    config = load_scenario(path, name)
    with FakeMainRuntime(config) as runtime:
        request = make_request(config, runtime.session.session_id, "main-demo:" + name)
        report = runtime.main.execute_full_task(request, runtime.session,
            preferred_levels=config.get("preferred_levels", {}))
        output = dict(scenario=name, config_path=str(path), simulated=True,
                      real_robot_connected=False, real_robot_motion=False, report=report_dict(report))
        before = runtime.transport.mutation_count()
        if replay:
            runtime.reopen()
            cached = runtime.main.execute_full_task(request, runtime.session,
                preferred_levels=config.get("preferred_levels", {}))
            output["after_restart"] = report_dict(cached)
            output["replay_additional_motion_count"] = runtime.transport.mutation_count() - before
        if retry_records:
            status = runtime.main.retry_records()
            output["record_retry"] = dict(code=status.code.name, message=status.message,
                                          additional_motion_count=runtime.transport.mutation_count() - before)
        output["items"] = runtime.storage.list_items(runtime.session.user_id)
        output["history_counts"] = {item["id"]: len(runtime.storage.item_history(item["id"])) for item in config["items"]}
        output["fake_motion_command_count"] = runtime.transport.mutation_count()
        return output


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=root / "main_executor_demo.json")
    parser.add_argument("--scenario", default="go_out")
    parser.add_argument("--replay", action="store_true", help="동일 작업의 재시작 재접수 확인")
    parser.add_argument("--retry-records", action="store_true", help="보존된 DB 결과의 기록만 재시도")
    args = parser.parse_args()
    path = args.config if args.config.is_absolute() else root / args.config
    try:
        names = list(json.loads(path.read_text())["scenarios"]) if args.scenario == "all" else [args.scenario]
        results = [run_scenario(path, name, replay=args.replay, retry_records=args.retry_records) for name in names]
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(results if args.scenario == "all" else results[0], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
