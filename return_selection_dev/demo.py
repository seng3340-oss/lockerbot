"""Run editable JSON scenarios using an isolated DB and fake perception."""

import argparse
from dataclasses import asdict
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
DEV_ROOT = Path(__file__).resolve().parent
from lockerbot_return_selection.reference import reference_root
REFERENCE = reference_root(DEV_ROOT)

from lockerbot_return_selection import (
    AuthenticatedSession, Code, ReturnRequest, SelectionError, assess_detection,
    combine_results, detection_queries, mock_detection, select_from_storage,
    OutcomeOverride, RecordFailure, SimulationOptions, SimulatedReturnExecutor,
)
from lockerbot_return_selection.demo_config import ConfigError, load_config
from lockerbot_return_selection.locations import drawer_details


def resolve_config_path(value):
    """Relative config paths are anchored to this script, never to the shell CWD."""
    path = Path(value).expanduser()
    return (path if path.is_absolute() else DEV_ROOT / path).resolve()


def _storage_class():
    source = REFERENCE / "ws_cobot2/src/lockerbot_storage"
    expected = (source / "lockerbot_storage/__init__.py").resolve()
    if not expected.is_file():
        raise ConfigError(f"기존 저장 모듈 위치를 확인하세요: {expected}")
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))
    import lockerbot_storage

    if Path(lockerbot_storage.__file__).resolve() != expected:
        raise ConfigError("다른 작업 경로의 lockerbot_storage가 이미 로드되어 있습니다.")
    return lockerbot_storage.Storage


def _recorded_items_output(records):
    items = []
    for recorded in records:
        payload = asdict(recorded.result)
        payload["occurred_at"] = recorded.result.occurred_at.isoformat(timespec="microseconds")
        items.append({**payload, "record_status": recorded.record_status.code.name,
                      "record_success": recorded.record_status.success,
                      "record_message": recorded.record_status.message})
    return items


def _simulation_output(report):
    if report is None:
        return {"enabled": False}
    return {"enabled": True, "simulated": True, "started": report.started,
            "blocked": report.blocked, "status": report.status.code.name,
            "success": report.status.success, "message": report.status.message,
            "completed_item_ids": report.completed_item_ids,
            "unresolved_item_ids": report.unresolved_item_ids,
            "item_results": _recorded_items_output(report.item_results)}


def _record_retry_output(report):
    return {"request_id": report.request_id, "task_id": report.task_id,
            "record_status": report.record_status.code.name, "record_success": report.record_status.success,
            "workflow_status": report.status.code.name, "workflow_success": report.status.success,
            "return_executed": report.return_executed,
            "item_results": _recorded_items_output(report.item_results),
            "skipped_recorded_event_ids": report.skipped_recorded_event_ids,
            "pending_event_ids": report.pending_event_ids,
            "completed_item_ids": report.completed_item_ids,
            "unresolved_item_ids": report.unresolved_item_ids,
            "updated_attempt": _simulation_output(report.updated_attempt)}


def _state_summary(items):
    keys = ("item_id", "name", "status", "location", "updated_at",
            "last_confirmed_status", "last_confirmed_location", "last_confirmed_at")
    return [{**{key: item[key] for key in keys}, **drawer_details(item["location"])} for item in items]


def _options(config, default_location="tray:1"):
    return SimulationOptions(config.get("target_location", default_location), tuple(
        OutcomeOverride(item_id, value["outcome"], value.get("reason", ""))
        for item_id, value in config.get("outcomes", {}).items()))


def _observe(plan, mock, now, field):
    missing = set(mock.get("missing_item_ids", []))
    if not missing <= set(plan.target_item_ids):
        raise ConfigError(f"{field}.missing_item_ids: 반환 대상으로 선정되지 않은 ID가 있습니다.")
    failure = mock.get("failure_code")
    observations, checks = [], []
    for query in detection_queries(plan):
        batch = mock_detection(query, now=now,
                               missing_item_ids=tuple(i for i in query.target_item_ids if i in missing),
                               failure_code=Code[failure] if failure else None)
        check = assess_detection(query, batch, now=now)
        checks.append((query, check))
        observations.append({
            "location_id": query.location_id, "requested_item_ids": query.target_item_ids,
            "recognition_status": check.status.code.name,
            "observed_item_ids": [item.item_id for item in check.usable_observations],
            "missing_item_ids": check.missing_item_ids,
            "issues": [{"item_id": i.item_id, "code": i.code.name, "message": i.message} for i in check.issues],
        })
    return observations, checks


def run_scenario(name, *, config=None, recovery_dir=None, stop_after_return=False):
    config = config or load_config(resolve_config_path("demo_config.json"))
    if name not in config.scenarios:
        raise ConfigError(f"설정에 없는 시나리오입니다: {name}")
    scenario = config.scenarios[name]
    now = datetime.now(timezone.utc)
    session_config = scenario.get("session", {})
    try:
        expires = now + timedelta(seconds=session_config.get("expires_in_seconds", 300))
    except OverflowError as exc:
        raise ConfigError(f"scenarios.{name}.session.expires_in_seconds: 시각 범위를 벗어났습니다.") from exc
    session = AuthenticatedSession(f"demo-session:{name}", scenario["user_id"], expires,
                                   verified=session_config.get("verified", True))
    request = ReturnRequest(
        session.session_id, f"demo-task:{name}", scenario["task_type"],
        tuple(scenario.get("include_item_ids", [])), tuple(scenario.get("exclude_item_ids", [])),
        scenario.get("return_access_card", False), scenario.get("timeout_seconds", 30),
    )
    _storage_class()  # Verify the sibling reference before the context imports Storage.
    with SimulatedReturnExecutor(recovery_dir=recovery_dir) as executor:
        db = executor.storage
        for user in config.users:
            db.register_user(user["user_id"], user["name"])
        for item in config.inventory(name):
            db.register_item(item["item_id"], item["owner_id"], item["name"], item["kind"],
                             status=item["status"], location=item["location"],
                             observed_at=now - timedelta(minutes=5))
        before = {user["user_id"]: db.list_items(user["user_id"]) for user in config.users}
        before_bytes = db.db_path.read_bytes()
        plan = select_from_storage(db, request, session, now=now)
        observations, detection_results = _observe(plan, scenario.get("mock_detection", {}), now,
                                                    f"scenarios.{name}.mock_detection")
        overall = combine_results(plan, detection_results)
        assert db.db_path.read_bytes() == before_bytes
        for user_id, items in before.items():
            assert db.list_items(user_id) == items
            assert db.attendance_history(user_id) == []
            assert all(db.item_history(i["item_id"]) == [] for i in items)
        execution_config = scenario.get("mock_execution", {})
        execution = None
        if execution_config.get("enabled", False):
            executor.configure_record_failures(tuple(
                RecordFailure(item_id, value.get("before_save", 0), value.get("after_save", 0))
                for item_id, value in execution_config.get("record_failures", {}).items()))
            options = _options(execution_config)
            execution = executor.execute(plan, detection_results, now=datetime.now(timezone.utc), options=options)
        after_initial = _state_summary(db.list_items(session.user_id))
        return_counts_initial = executor.simulated_return_counts
        record_retry_attempts, last_record_retry = [], None
        if execution is not None and execution.started and not stop_after_return:
            for record_config in execution_config.get("record_retries", []):
                counts_before = executor.simulated_return_counts
                last_record_retry = executor.retry_records(request.session_id, request.task_id,
                                                          request_id=record_config["request_id"])
                record_retry_attempts.append({**_record_retry_output(last_record_retry),
                                              "return_counts_before": counts_before,
                                              "return_counts_after": executor.simulated_return_counts,
                                              "db_after": _state_summary(db.list_items(session.user_id))})
                assert executor.simulated_return_counts == counts_before
        after_record_retries = _state_summary(db.list_items(session.user_id))
        retry_attempts, last_retry = [], None
        parent_task_id = request.task_id
        if execution is not None and execution.started and not stop_after_return:
            for index, retry_config in enumerate(execution_config.get("retries", [])):
                retry_now = datetime.now(timezone.utc)
                retry_observations = []

                def observe_retry(retry_plan):
                    observed, checks = _observe(retry_plan, retry_config.get("mock_detection", {}), retry_now,
                                                f"scenarios.{name}.mock_execution.retries[{index}].mock_detection")
                    retry_observations.extend(observed)
                    return checks

                last_retry = executor.retry(
                    request.session_id, parent_task_id,
                    retry_task_id=f"{request.task_id}:retry:{retry_config['retry_id']}",
                    observe=observe_retry, now=retry_now,
                    options=_options(retry_config, execution_config.get("target_location", "tray:1")),
                )
                retry_attempts.append({
                    "task_id": last_retry.task_id, "parent_task_id": last_retry.parent_task_id,
                    "target_item_ids": last_retry.target_item_ids,
                    "skipped_completed_item_ids": last_retry.skipped_completed_item_ids,
                    "completed_item_ids": last_retry.completed_item_ids,
                    "unresolved_item_ids": last_retry.unresolved_item_ids,
                    "workflow_status": last_retry.status.code.name,
                    "workflow_success": last_retry.status.success,
                    "simulation": _simulation_output(last_retry.attempt),
                    "mock_perception": retry_observations,
                    "db_after": _state_summary(db.list_items(session.user_id)),
                })
                parent_task_id = last_retry.task_id
        final_status = (last_retry.status if last_retry is not None else
                        last_record_retry.status if last_record_retry is not None else
                        execution.status if execution is not None else overall.status)
        final_unresolved = (last_retry.unresolved_item_ids if last_retry is not None else
                            last_record_retry.unresolved_item_ids if last_record_retry is not None else
                            execution.unresolved_item_ids if execution is not None else overall.unresolved_item_ids)
        final_issues = (last_retry.issues if last_retry is not None else
                        last_record_retry.issues if last_record_retry is not None else
                        execution.issues if execution is not None else overall.issues)
        after = db.list_items(session.user_id)
        histories = {i["item_id"]: db.item_history(i["item_id"]) for i in after}
        for user_id, items in before.items():
            assert db.attendance_history(user_id) == []
            if user_id != session.user_id:
                assert db.list_items(user_id) == items
                assert all(db.item_history(i["item_id"]) == [] for i in items)
        return {
            "scenario": name, "config_path": str(config.path), "reference_path": str(REFERENCE),
            "user_id": session.user_id,
            "user_name": next(u["name"] for u in config.users if u["user_id"] == session.user_id),
            "task_type": request.task_type, "selection_status": plan.status.code.name,
            "pre_execution_status": overall.status.code.name,
            "pre_execution_success": overall.status.success,
            "pre_execution_message": overall.status.message,
            "pre_execution_unresolved_item_ids": overall.unresolved_item_ids,
            "overall_scope": ("SELECTION_PERCEPTION_SIMULATED_RETURN_AND_RETRIES"
                              if last_retry is not None or last_record_retry is not None else
                              "SELECTION_PERCEPTION_AND_SIMULATED_RETURN" if execution is not None
                              else "SELECTION_AND_PERCEPTION"),
            "overall_status": final_status.code.name,
            "overall_success": final_status.success,
            "overall_message": final_status.message,
            "recognized_item_ids": overall.recognized_item_ids,
            "unresolved_item_ids": final_unresolved,
            "overall_issues": [{"item_id": i.item_id, "code": i.code.name, "message": i.message}
                               for i in final_issues],
            "return_targets": [{"item_id": i.item_id, "name": i.name,
                                "source_location": i.location, "expected_updated_at": i.updated_at}
                               for i in plan.targets],
            "skipped": [asdict(i) for i in plan.skipped],
            "issues": [{"item_id": i.item_id, "code": i.code.name, "message": i.message}
                       for i in plan.issues],
            "mock_perception": observations,
            "simulation": _simulation_output(execution),
            "record_retry_attempts": record_retry_attempts,
            "record_retry_skipped_reason": ("보존된 반환 결과가 없어 기록 재시도를 생략했습니다."
                                            if execution_config.get("record_retries") and not record_retry_attempts
                                            and not stop_after_return else ""),
            "retry_attempts": retry_attempts,
            "retry_skipped_reason": ("최초 반환을 시작하지 않아 재시도하지 않았습니다."
                                     if execution_config.get("retries") and not retry_attempts and not stop_after_return else ""),
            "stopped_after_return": stop_after_return,
            "recovery": executor.recovery_summary,
            "completed_item_ids": (last_retry.completed_item_ids if last_retry is not None else
                                   last_record_retry.completed_item_ids if last_record_retry is not None else
                                   execution.completed_item_ids if execution is not None else ()),
            "simulated_return_executed": execution.started if execution is not None else False,
            "simulated_return_counts_after_initial_execution": return_counts_initial,
            "simulated_return_counts": executor.simulated_return_counts,
            "record_attempt_counts": executor.record_attempt_counts,
            "db_scope": "PERSISTENT_SIMULATION_ONLY" if recovery_dir is not None else "TEMPORARY_SIMULATION_ONLY",
            "db_before": _state_summary(before[session.user_id]),
            "db_after_initial_execution": after_initial,
            "db_after_record_retries": after_record_retries,
            "db_after": _state_summary(after), "item_history": histories,
            "db_unchanged": db.db_path.read_bytes() == before_bytes,
            "physical_return_executed": False,
        }


def main(argv=None):
    parser = argparse.ArgumentParser(description="JSON으로 사용자·물품·외출·퇴근 조건 테스트")
    parser.add_argument("--config", default="demo_config.json",
                        help="JSON 경로. 상대 경로는 demo.py가 있는 폴더 기준")
    parser.add_argument("--scenario", help="JSON의 시나리오 이름 또는 all. 생략하면 default_scenario")
    parser.add_argument("--list", action="store_true", help="설정 파일과 사용 가능한 시나리오 표시")
    parser.add_argument("--recovery-dir", help="DB·결과 파일을 유지할 새 복구 폴더. 상대 경로는 demo.py 기준")
    parser.add_argument("--stop-after-return", action="store_true", help="최초 반환 후 후속 재시도를 생략하고 종료")
    args = parser.parse_args(argv)
    try:
        config = load_config(resolve_config_path(args.config))
        if args.list:
            print(json.dumps({"config_path": str(config.path), "default_scenario": config.default_scenario,
                              "scenarios": {name: value.get("description", "")
                                            for name, value in config.scenarios.items()}},
                             ensure_ascii=False, indent=2))
            return
        selected = args.scenario or config.default_scenario
        names = tuple(config.scenarios) if selected == "all" else (selected,)
        if args.recovery_dir and len(names) != 1:
            parser.error("복구 폴더 실행은 한 시나리오씩 지정하세요.")
        if args.stop_after_return and not args.recovery_dir:
            parser.error("--stop-after-return은 --recovery-dir와 함께 사용하세요.")
        # Evaluate before printing so an invalid scenario does not leave a partial report.
        results = [run_scenario(name, config=config,
                                recovery_dir=resolve_config_path(args.recovery_dir) if args.recovery_dir else None,
                                stop_after_return=args.stop_after_return) for name in names]
        for result in results:
            print(json.dumps(result, ensure_ascii=False, indent=2))
    except ConfigError as exc:
        parser.error(str(exc))
    except SelectionError as exc:
        parser.error(f"{exc.code.name}: {exc}")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
