"""Two-level drawer and occlusion demo; no real camera or robot is started."""

import argparse
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from demo import _options, _simulation_output, _record_retry_output, _storage_class, resolve_config_path
from lockerbot_return_selection import AuthenticatedSession, ReturnRequest, SimulatedReturnExecutor, select_from_storage, RecordFailure
from lockerbot_return_selection.demo_config import ConfigError, load_config
from lockerbot_return_selection.drawer_search import DrawerSearch
from lockerbot_return_selection.teaching import load_teaching


def run(name, config, *, recovery_dir=None, teaching=None):
    scene = config.scenarios[name]
    now = datetime.now(timezone.utc)
    _storage_class()
    execution = scene.get("mock_execution", {})
    if not execution.get("enabled", False):
        raise ConfigError("서랍 수색 시뮬레이션은 mock_execution.enabled=true로 실행하세요.")
    if execution.get("retries"):
        raise ConfigError("가림 해소 데모는 한 번의 수색·반환·원복을 검증합니다. 물품 재시도 설정은 분리해 주세요.")
    with SimulatedReturnExecutor(recovery_dir=recovery_dir) as executor:
        db = executor.storage
        for user in config.users:
            db.register_user(user["user_id"], user["name"])
        for item in config.inventory(name):
            db.register_item(item["item_id"], item["owner_id"], item["name"], item["kind"],
                             status=item["status"], location=item["location"], observed_at=now-timedelta(minutes=5))
        session_config = scene.get("session", {})
        session = AuthenticatedSession("drawer-session", scene["user_id"],
                                       now+timedelta(seconds=session_config.get("expires_in_seconds", 300)),
                                       session_config.get("verified", True))
        request = ReturnRequest(session.session_id, f"drawer-{name}", scene["task_type"],
                                tuple(scene.get("include_item_ids", [])), tuple(scene.get("exclude_item_ids", [])),
                                scene.get("return_access_card", False), scene.get("timeout_seconds", 30))
        plan = select_from_storage(db, request, session, now=now)
        executor.configure_record_failures(tuple(RecordFailure(i, v.get("before_save", 0), v.get("after_save", 0))
                                                 for i,v in execution.get("record_failures", {}).items()))
        controller = DrawerSearch(executor, session.user_id, teaching=teaching)
        before = controller.positions()
        report = controller.run(plan, scene.get("search", {}), now=now, options=_options(execution))
        final_status = report.status
        record_retries = []
        if report.execution is not None and report.execution.started:
            for retry in execution.get("record_retries", []):
                recovered = executor.retry_records(request.session_id, request.task_id, request_id=retry["request_id"])
                record_retries.append(_record_retry_output(recovered))
                if (not report.restore_required_item_ids and not report.view_restore_required_locations
                        and not controller.pending_position_records(report.execution)):
                    final_status = recovered.status
        return {"scenario":name, "config_path":str(config.path), "simulated":True,
                "overall_status":final_status.code.name, "overall_success":final_status.success,
                "message":final_status.message, "steps":report.steps,
                "positions_before":before, "positions_after":controller.positions(),
                "restore_required_item_ids":report.restore_required_item_ids,
                "position_record_pending_item_ids":controller.pending_position_records(report.execution),
                "view_restore_required_locations":report.view_restore_required_locations,
                "business_items":db.list_items(session.user_id),
                "item_history":{i["item_id"]:db.item_history(i["item_id"]) for i in db.list_items(session.user_id)},
                "execution":_simulation_output(report.execution), "record_retry_attempts":record_retries,
                "recovery":executor.recovery_summary, "physical_return_executed":False}


def main():
    parser = argparse.ArgumentParser(description="2층 서랍·가림 해소·원위치 복구 시뮬레이션")
    parser.add_argument("--config", default="two_level_config.json")
    parser.add_argument("--scenario")
    parser.add_argument("--recovery-dir")
    parser.add_argument("--teaching-config",help="티칭 좌표 필수 검사. 미완료이면 첫 서랍 동작 전에 차단")
    args = parser.parse_args()
    try:
        config = load_config(resolve_config_path(args.config), allow_search=True)
        teaching = load_teaching(resolve_config_path(args.teaching_config)) if args.teaching_config else None
        selected = args.scenario or config.default_scenario
        names = tuple(config.scenarios) if selected == "all" else (selected,)
        if args.recovery_dir and len(names) != 1:
            raise ConfigError("복구 모드는 한 시나리오씩 실행하세요.")
        results = [run(name, config, recovery_dir=resolve_config_path(args.recovery_dir) if args.recovery_dir else None,
                       teaching=teaching)
                   for name in names]
        for result in results:
            print(json.dumps(result, ensure_ascii=False, indent=2))
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
