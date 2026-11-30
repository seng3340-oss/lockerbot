"""메인 흐름의 관측 결과·DB 상태·가짜 명령 수를 검증한다. 실물/ROS 연결 없음."""

from copy import deepcopy
from dataclasses import replace
from datetime import timedelta
import json
from pathlib import Path
import subprocess
import sys
import threading
import unittest
from unittest.mock import patch

from _support import DEV_ROOT
from main_executor_demo import load_scenario, make_request
from lockerbot_return_selection.fake_main_runtime import FakeMainRuntime
from lockerbot_return_selection.main_executor import MainExecutor, report_dict
from lockerbot_return_selection.selection import Code, OperationStatus, ReturnRequest
from lockerbot_return_selection.store_planning import StoreRequest


class MainExecutorTests(unittest.TestCase):
    def runtime(self, scenario="go_out", *, change=None):
        config = load_scenario(DEV_ROOT / "main_executor_demo.json", scenario)
        if change is not None:
            change(config)
        runtime = FakeMainRuntime(config)
        self.addCleanup(runtime.close)
        return runtime

    def execute(self, runtime, *, task_id="task-1"):
        request = make_request(runtime.config, runtime.session.session_id, task_id)
        return runtime.main.execute_full_task(request, runtime.session,
            preferred_levels=runtime.config.get("preferred_levels", {}))

    @staticmethod
    def operations(report):
        return [action["operation"] for action in report.actions]

    @staticmethod
    def row(runtime, item_id):
        return next(row for row in runtime.storage.list_items(runtime.session.user_id) if row["item_id"] == item_id)

    def test_default_main_is_disabled_without_db_or_motion(self):
        runtime = self.runtime()
        request = make_request(runtime.config, runtime.session.session_id, "disabled")
        report = MainExecutor(wall_clock=runtime.now).execute_go_out(request, runtime.session)
        self.assertEqual(Code.STATE_UNKNOWN, report.status.code)
        self.assertEqual(0, runtime.transport.mutation_count())

    def test_go_out_returns_requested_key_and_keeps_card(self):
        runtime = self.runtime()
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual(("key-1",), report.completed_item_ids)
        self.assertEqual("ON_TRAY", self.row(runtime, "key-1")["status"])
        self.assertEqual("STORED", self.row(runtime, "card-1")["status"])
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))
        self.assertFalse(report.open_drawer_locations)

    def test_checkout_returns_key_and_card_from_both_levels(self):
        runtime = self.runtime("check_out")
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual({"key-1", "card-1"}, set(report.completed_item_ids))
        opened = {a["location"] for a in report.actions if a["operation"] == "OPEN_DRAWER"}
        self.assertEqual({"drawer:main:level:1", "drawer:main:level:2"}, opened)
        self.assertEqual(0, len(runtime.storage.item_history("balm-1")))

    def test_storage_runs_existing_transfer_and_records_second_floor(self):
        runtime = self.runtime("store_level2")
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual("drawer:main:level:2", self.row(runtime, "ear-1")["location"])
        self.assertEqual("STORE", report.item_results[0].action)
        self.assertEqual(1, self.operations(report).count("OPEN_DRAWER"))
        self.assertLess(report.stages.index("OPENING_DRAWERS"), report.stages.index("PLANNING_STORAGE"))

    def test_side_view_finds_item_without_moving_blocker(self):
        runtime = self.runtime("side_view_45")
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        names = [a.get("named_pose", "") for a in report.actions]
        self.assertTrue(any(name.endswith("view_45") for name in names))
        self.assertFalse(any(name.endswith("view_60") for name in names))
        self.assertNotIn("TEMP_MOVE_ITEM", self.operations(report))

    def test_occlusion_checks_both_angles_then_moves_returns_and_restores(self):
        runtime = self.runtime("occluded_return")
        original = runtime.poses["balm-1"]
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        operations = self.operations(report)
        temporary = operations.index("TEMP_MOVE_ITEM")
        self.assertTrue(any(a.get("named_pose", "").endswith("view_45") for a in report.actions[:temporary]))
        self.assertTrue(any(a.get("named_pose", "").endswith("view_60") for a in report.actions[:temporary]))
        self.assertLess(temporary, operations.index("RETURN_ITEM"))
        self.assertLess(operations.index("RETURN_ITEM"), operations.index("RESTORE_ITEM"))
        self.assertLess(operations.index("RESTORE_ITEM"), operations.index("CLOSE_DRAWER"))
        self.assertEqual(original, runtime.poses["balm-1"])
        self.assertEqual([], runtime.storage.item_history("balm-1"))
        self.assertFalse(runtime.journal.pending_restorations())

    def test_requested_blocker_is_returned_from_buffer_without_restoring_it(self):
        def change(config):
            for item in config["items"]:
                if item["id"] == "balm-1":item["id"] = "top-1"
            config["blockers"] = {"key-1": ["top-1"]}
            config["include_item_ids"] = ["key-1", "top-1"]
        runtime = self.runtime("occluded_return", change=change)
        report = self.execute(runtime)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual({"key-1", "top-1"}, set(report.completed_item_ids))
        self.assertEqual(1, self.operations(report).count("TEMP_MOVE_ITEM"))
        self.assertNotIn("RESTORE_ITEM", self.operations(report))
        self.assertFalse(runtime.journal.pending_restorations())

    def test_missing_card_is_partial_failure_and_does_not_hide_key_success(self):
        runtime = self.runtime("missing_card")
        report = self.execute(runtime)
        self.assertEqual(Code.PARTIAL_FAILURE, report.status.code)
        self.assertEqual(("card-1",), report.unresolved_item_ids)
        self.assertEqual(("key-1",), report.completed_item_ids)
        self.assertEqual("STORED", self.row(runtime, "card-1")["status"])
        self.assertFalse(report.open_drawer_locations)

    def test_missing_key_closes_known_drawer_without_item_event(self):
        runtime = self.runtime(change=lambda c: c.update(faults={"missing_item_ids": ["key-1"]}))
        report = self.execute(runtime)
        self.assertEqual(Code.NOT_FOUND, report.status.code)
        self.assertEqual([], runtime.storage.item_history("key-1"))
        self.assertFalse(report.open_drawer_locations)

    def test_new_request_after_known_partial_failure_skips_successful_item(self):
        runtime = self.runtime("partial_failure")
        first = self.execute(runtime)
        self.assertEqual(Code.PARTIAL_FAILURE, first.status.code)
        self.assertEqual(("balm-1",), first.completed_item_ids)
        runtime.config["faults"] = {}
        second = self.execute(runtime, task_id="retry-task")
        self.assertTrue(second.status.success, second.issues)
        self.assertEqual(("key-1",), second.completed_item_ids)
        self.assertEqual(1, len(runtime.storage.item_history("balm-1")))
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))

    def test_grip_failure_is_unknown_and_blocks_new_tasks_without_rescanning(self):
        runtime = self.runtime("grip_failure")
        report = self.execute(runtime)
        self.assertEqual("RECOVERY_REQUIRED", report.state)
        self.assertEqual("UNKNOWN", report.item_results[0].outcome)
        self.assertNotIn("CLOSE_DRAWER", self.operations(report))
        before, scans = runtime.transport.mutation_count(), runtime.scan_count
        runtime.reopen()
        retry = self.execute(runtime, task_id="unsafe-retry")
        self.assertEqual(Code.STATE_UNKNOWN, retry.status.code)
        self.assertEqual((before, scans), (runtime.transport.mutation_count(), runtime.scan_count))

    def test_lost_move_response_does_not_cause_automatic_release_or_restore(self):
        runtime = self.runtime(change=lambda c: c.update(faults={"lost_move_item_ids": ["key-1"]}))
        report = self.execute(runtime)
        self.assertEqual("RECOVERY_REQUIRED", report.state)
        self.assertEqual("UNKNOWN", report.item_results[0].outcome)
        self.assertNotIn("RESTORE_ITEM", self.operations(report))
        self.assertNotIn("CLOSE_DRAWER", self.operations(report))

    def test_placement_confirmation_failure_never_marks_delivery_success(self):
        runtime = self.runtime(change=lambda c: c.update(faults={"placement_missing_item_ids": ["key-1"]}))
        report = self.execute(runtime)
        self.assertFalse(report.status.success)
        self.assertEqual("UNKNOWN", report.item_results[0].outcome)
        self.assertFalse(report.completed_item_ids)

    def test_db_failure_after_return_retries_only_record_across_restart(self):
        runtime = self.runtime("record_failure")
        report = self.execute(runtime)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        self.assertEqual(("key-1",), report.completed_item_ids)
        self.assertEqual(1, len(report.pending_record_event_ids))
        before, scans = runtime.transport.mutation_count(), runtime.scan_count
        runtime.reopen()
        status = runtime.main.retry_records()
        self.assertEqual(Code.STATE_UNKNOWN, status.code)  # 기록은 복구, 열린 서랍/작업 확인은 별도.
        self.assertEqual((before, scans), (runtime.transport.mutation_count(), runtime.scan_count))
        self.assertEqual("ON_TRAY", self.row(runtime, "key-1")["status"])
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))
        self.assertFalse(self.execute(runtime).pending_record_event_ids)
        self.assertFalse(self.execute(runtime, task_id="new").status.success)

    def test_db_ack_lost_after_commit_is_deduplicated_on_record_retry(self):
        runtime = self.runtime("record_ack_lost")
        self.assertEqual(Code.STORAGE_ERROR, self.execute(runtime).status.code)
        before = runtime.transport.mutation_count()
        runtime.reopen()
        runtime.main.retry_records()
        runtime.main.retry_records()
        self.assertEqual(before, runtime.transport.mutation_count())
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))

    def test_same_completed_task_is_replayed_without_scan_motion_or_db_write(self):
        runtime = self.runtime("occluded_return")
        first = self.execute(runtime)
        before = (runtime.transport.mutation_count(), runtime.scan_count, dict(runtime.record_attempts))
        runtime.reopen()
        replay = self.execute(runtime)
        self.assertTrue(replay.replayed)
        self.assertTrue(replay.status.success)
        self.assertEqual(first.item_results, replay.item_results)
        self.assertEqual(before, (runtime.transport.mutation_count(), runtime.scan_count, runtime.record_attempts))

    def test_same_task_id_with_changed_scope_is_rejected(self):
        runtime = self.runtime()
        self.assertTrue(self.execute(runtime).status.success)
        runtime.config["include_item_ids"] = ["balm-1"]
        before = runtime.transport.mutation_count()
        self.assertEqual(Code.EVENT_CONFLICT, self.execute(runtime).status.code)
        self.assertEqual(before, runtime.transport.mutation_count())

    def test_interrupted_whole_workflow_does_not_reopen_or_rereturn_after_restart(self):
        runtime = self.runtime()
        original = runtime.main._checkpoint
        def interrupted(run):
            if any(a["operation"] == "RETURN_ITEM" for a in run.actions):
                raise SystemExit("가짜 프로세스 중단")
            original(run)
        runtime.main._checkpoint = interrupted
        with self.assertRaises(SystemExit):self.execute(runtime)
        self.assertEqual("ON_TRAY", self.row(runtime, "key-1")["status"])
        before = runtime.transport.mutation_count()
        runtime.reopen()
        replay = self.execute(runtime)
        self.assertEqual(Code.STATE_UNKNOWN, replay.status.code)
        self.assertEqual(before, runtime.transport.mutation_count())
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))

    def test_workflow_checkpoint_failure_blocks_followup_motion(self):
        runtime = self.runtime()
        original = runtime.main.history.save
        def fail(key, report, **kwargs):
            if report["actions"]:
                raise OSError("가짜 메인 상태 저장 실패")
            return original(key, report, **kwargs)
        runtime.main.history.save = fail
        report = self.execute(runtime)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        self.assertEqual("RECOVERY_REQUIRED", report.state)
        before = runtime.transport.mutation_count()
        runtime.reopen()
        self.assertFalse(self.execute(runtime, task_id="new").status.success)
        self.assertEqual(before, runtime.transport.mutation_count())

    def test_restore_failure_is_not_retried_and_prevents_drawer_close(self):
        runtime = self.runtime("occluded_return", change=lambda c: c.update(
            faults={"reject_operations": {"RESTORE_ITEM": ["balm-1"]}}))
        report = self.execute(runtime)
        self.assertEqual("RECOVERY_REQUIRED", report.state)
        self.assertEqual(("balm-1",), report.restore_required_item_ids)
        self.assertEqual(1, self.operations(report).count("RESTORE_ITEM"))
        self.assertNotIn("CLOSE_DRAWER", self.operations(report))
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))

    def test_wrong_blocker_location_is_rejected_before_any_temp_move(self):
        runtime = self.runtime("occluded_return")
        original = runtime.scan
        def scan(query):
            result = original(query)
            return replace(result, candidates=tuple(replace(c, location_id="drawer:main:level:2") for c in result.candidates))
        runtime.scan = scan
        report = self.execute(runtime)
        self.assertFalse(report.status.success)
        self.assertNotIn("TEMP_MOVE_ITEM", self.operations(report))

    def test_missing_placement_slot_never_executes_return(self):
        runtime = self.runtime(change=lambda c: c.update(faults={"no_empty_locations": ["tray:1"]}))
        report = self.execute(runtime)
        self.assertEqual(Code.NOT_FOUND, report.status.code)
        self.assertNotIn("RETURN_ITEM", self.operations(report))
        self.assertFalse(report.open_drawer_locations)

    def test_store_missing_empty_slot_never_executes_store(self):
        runtime = self.runtime("store_level2", change=lambda c: c.update(
            faults={"no_empty_locations": ["drawer:main:level:2"]}))
        report = self.execute(runtime)
        self.assertFalse(report.status.success)
        self.assertNotIn("STORE_ITEM", self.operations(report))
        self.assertEqual("ON_TRAY", self.row(runtime, "ear-1")["status"])
        self.assertFalse(report.open_drawer_locations)

    def test_invalid_authentication_is_rejected_before_db_or_motion(self):
        runtime = self.runtime()
        runtime.session = replace(runtime.session, verified=False)
        with patch.object(runtime.storage, "list_items", side_effect=AssertionError("인증 전 조회 금지")):
            report = self.execute(runtime)
        self.assertEqual(Code.NOT_RECOGNIZED, report.status.code)
        self.assertEqual(0, runtime.transport.mutation_count())

    def test_expired_session_and_wrong_workflow_are_rejected(self):
        runtime = self.runtime()
        request = make_request(runtime.config, runtime.session.session_id, "task")
        status = runtime.main.execute_check_out(request, runtime.session).status
        self.assertEqual(Code.INVALID_REQUEST, status.code)
        runtime.session = replace(runtime.session, expires_at=runtime.now())
        self.assertEqual(Code.SESSION_EXPIRED, self.execute(runtime).status.code)
        self.assertEqual(0, runtime.transport.mutation_count())

    def test_missing_teaching_or_perception_blocks_before_first_command(self):
        runtime = self.runtime()
        runtime.main.perception = None
        self.assertFalse(self.execute(runtime).status.success)
        runtime.main.perception = runtime
        entries = list(runtime.driver.teaching.entries)
        entries[-1] = replace(entries[-1], position=None, taught=False)
        runtime.driver.teaching = replace(runtime.driver.teaching, entries=tuple(entries))
        self.assertFalse(self.execute(runtime, task_id="teaching").status.success)
        self.assertEqual(0, runtime.transport.mutation_count())

    def test_all_configured_poses_must_be_in_workspace_before_first_command(self):
        runtime = self.runtime()
        bounds = replace(runtime.driver.policy.workspace, maximum=(.1, .1, .1))
        runtime.driver.policy = replace(runtime.driver.policy, workspace=bounds)
        self.assertEqual(Code.POSE_INVALID, self.execute(runtime).status.code)
        self.assertEqual(0, runtime.transport.mutation_count())

    def test_parallel_whole_task_is_busy_without_second_dispatch(self):
        runtime = self.runtime()
        entered, release = threading.Event(), threading.Event()
        original = runtime.scan
        def wait_scan(query):
            entered.set()
            if not release.wait(3):raise RuntimeError("테스트 해제 시간 초과")
            return original(query)
        runtime.scan = wait_scan
        reports = []
        worker = threading.Thread(target=lambda: reports.append(self.execute(runtime)))
        worker.start()
        try:
            self.assertTrue(entered.wait(2))
            self.assertEqual(Code.BUSY, self.execute(runtime, task_id="parallel").status.code)
        finally:
            release.set()
            worker.join(5)
        self.assertFalse(worker.is_alive())
        self.assertTrue(reports[0].status.success, reports[0].issues)
        self.assertEqual(1, len(runtime.storage.item_history("key-1")))

    def test_demo_runs_from_other_directory_and_remains_fake(self):
        process = subprocess.run([sys.executable, str(DEV_ROOT / "main_executor_demo.py"),
            "--scenario", "occluded_return", "--replay"], cwd="/tmp", text=True,
            capture_output=True, timeout=15)
        self.assertEqual(0, process.returncode, process.stderr)
        output = json.loads(process.stdout)
        self.assertFalse(output["real_robot_connected"])
        self.assertFalse(output["real_robot_motion"])
        self.assertEqual(0, output["replay_additional_motion_count"])
        self.assertTrue(output["after_restart"]["replayed"])
