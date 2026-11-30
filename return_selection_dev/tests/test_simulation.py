"""Real SQLite records for simulated moves, always in an executor-owned temp DB."""

from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import _support
from lockerbot_return_selection import (
    AuthenticatedSession, Code, OutcomeOverride, ReturnRequest, SelectionError,
    SimulationOptions, SimulatedReturnExecutor, assess_detection,
    detection_queries, mock_detection, select_from_storage,
)


class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.executor = SimulatedReturnExecutor().__enter__()
        self.addCleanup(self.executor.__exit__, None, None, None)
        self.db = self.executor.storage
        self.now = datetime(2026, 11, 29, 6, tzinfo=timezone.utc)
        for user_id in ("u1", "u2", "empty"):
            self.db.register_user(user_id, user_id)
        for item_id, owner, kind, location in (
                ("badge", "u1", "ACCESS_CARD", "badge-slot:1"),
                ("key", "u1", "BELONGING", "drawer:1"),
                ("wallet", "u1", "BELONGING", "drawer:1"),
                ("foreign", "u2", "BELONGING", "drawer:2")):
            self.db.register_item(item_id, owner, item_id, kind, status="STORED",
                                  location=location, observed_at=self.now - timedelta(minutes=5))
        self.session = AuthenticatedSession("session", "u1", self.now + timedelta(minutes=5), True)

    def prepare(self, *, task_type="CHECK_OUT", missing=(), include=("key",)):
        request = ReturnRequest("session", "task", task_type, include_item_ids=include)
        plan = select_from_storage(self.db, request, self.session, now=self.now)
        checks = []
        for query in detection_queries(plan):
            batch = mock_detection(query, now=self.now,
                                   missing_item_ids=tuple(i for i in query.target_item_ids if i in missing))
            checks.append((query, assess_detection(query, batch, now=self.now)))
        return plan, checks

    def execute(self, plan, checks, *, options=SimulationOptions()):
        return self.executor.execute(plan, checks, now=self.now, options=options)

    def items(self):
        return {i["item_id"]: i for i in self.db.list_items("u1")}

    def test_normal_checkout_records_each_return_and_only_target_items_change(self):
        before, foreign = self.items(), self.db.list_items("u2")
        report = self.execute(*self.prepare())
        self.assertTrue(report.started)
        self.assertFalse(report.blocked)
        self.assertTrue(report.status.success)
        self.assertEqual(("badge", "key"), report.completed_item_ids)
        self.assertEqual((), report.unresolved_item_ids)
        after = self.items()
        for item_id in ("badge", "key"):
            self.assertEqual("ON_TRAY", after[item_id]["status"])
            self.assertEqual("tray:1", after[item_id]["location"])
            events = self.db.item_history(item_id)
            self.assertEqual(1, len(events))
            self.assertEqual("RETURN", events[0]["action"])
            self.assertEqual("SUCCESS", events[0]["outcome"])
            self.assertEqual(before[item_id]["updated_at"], events[0]["expected_updated_at"])
            self.assertTrue(events[0]["event_id"].startswith("sim-return-"))
        self.assertEqual(before["wallet"], after["wallet"])
        self.assertEqual([], self.db.item_history("wallet"))
        self.assertEqual(foreign, self.db.list_items("u2"))
        self.assertEqual([], self.db.item_history("foreign"))
        self.assertEqual([], self.db.attendance_history("u1"))

    def test_outing_returns_only_key_and_keeps_card_stored(self):
        report = self.execute(*self.prepare(task_type="GO_OUT"))
        self.assertEqual(("key",), report.completed_item_ids)
        self.assertEqual("STORED", self.items()["badge"]["status"])
        self.assertEqual([], self.db.item_history("badge"))

    def test_partial_failure_keeps_failed_card_state_but_records_both_outcomes(self):
        before = self.items()
        report = self.execute(*self.prepare(), options=SimulationOptions(outcomes=(
            OutcomeOverride("badge", "FAILED_UNCHANGED", "미이동 확인: 임시 파지 실패"),)))
        self.assertEqual(Code.PARTIAL_FAILURE, report.status.code)
        self.assertFalse(report.status.success)
        self.assertEqual(("key",), report.completed_item_ids)
        self.assertEqual(("badge",), report.unresolved_item_ids)
        self.assertEqual(before["badge"], self.items()["badge"])
        self.assertEqual("ON_TRAY", self.items()["key"]["status"])
        self.assertEqual("FAILED_UNCHANGED", self.db.item_history("badge")[0]["outcome"])
        self.assertEqual("SUCCESS", self.db.item_history("key")[0]["outcome"])
        self.assertTrue(all(r.record_status.success for r in report.item_results))
        self.assertIn("필수 출입증", report.status.message)

    def test_all_confirmed_unchanged_failures_are_recorded_without_state_changes(self):
        before = self.items()
        report = self.execute(*self.prepare(), options=SimulationOptions(outcomes=tuple(
            OutcomeOverride(i, "FAILED_UNCHANGED", "미이동 확인") for i in ("badge", "key"))))
        self.assertEqual(Code.EXECUTION_FAILED, report.status.code)
        self.assertEqual(before, self.items())
        self.assertEqual(2, sum(len(self.db.item_history(i)) for i in ("badge", "key")))

    def test_unknown_result_preserves_last_confirmation_and_stops_remaining_items(self):
        before = self.items()
        report = self.execute(*self.prepare(), options=SimulationOptions(outcomes=(
            OutcomeOverride("badge", "UNKNOWN", "임시 이동 중 위치 확인 불가"),)))
        self.assertEqual(Code.STATE_UNKNOWN, report.status.code)
        self.assertEqual(1, len(report.item_results))
        self.assertEqual(("badge", "key"), report.unresolved_item_ids)
        after = self.items()
        self.assertEqual("UNKNOWN", after["badge"]["status"])
        self.assertIsNone(after["badge"]["location"])
        self.assertEqual("STORED", after["badge"]["last_confirmed_status"])
        self.assertEqual(before["badge"]["location"], after["badge"]["last_confirmed_location"])
        self.assertEqual(before["key"], after["key"])
        self.assertEqual([], self.db.item_history("key"))

    def test_recognition_failure_blocks_all_simulation_and_records_nothing(self):
        for missing in (("badge",), ("key",)):
            with self.subTest(missing=missing):
                before = self.db.db_path.read_bytes()
                report = self.execute(*self.prepare(missing=missing))
                self.assertTrue(report.blocked)
                self.assertFalse(report.started)
                self.assertFalse(report.status.success)
                self.assertEqual((), report.item_results)
                self.assertEqual(("badge", "key"), report.unresolved_item_ids)
                self.assertEqual(before, self.db.db_path.read_bytes())

    def test_expired_observations_are_rechecked_before_simulation_starts(self):
        plan, checks = self.prepare()
        before = self.db.db_path.read_bytes()
        report = self.executor.execute(plan, checks, now=self.now + timedelta(seconds=5))
        self.assertEqual(Code.POSE_INVALID, report.status.code)
        self.assertTrue(report.blocked)
        self.assertFalse(report.started)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_selection_unknown_blocks_all_execution_despite_other_valid_observations(self):
        self.db.register_item("unknown", "u1", "위치 불명", observed_at=self.now)
        before = self.db.db_path.read_bytes()
        report = self.execute(*self.prepare(include=()))
        self.assertTrue(report.blocked)
        self.assertFalse(report.started)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_empty_outing_is_noop_and_empty_checkout_is_blocked(self):
        session = replace(self.session, user_id="empty")
        for kind, expected in (("GO_OUT", Code.OK), ("CHECK_OUT", Code.NOT_FOUND)):
            with self.subTest(kind=kind):
                request = ReturnRequest("session", "empty-task", kind)
                plan = select_from_storage(self.db, request, session, now=self.now)
                report = self.execute(plan, ())
                self.assertEqual(expected, report.status.code)
                self.assertFalse(report.started)
                self.assertEqual((), report.item_results)

    def test_replaying_same_attempt_preserves_ids_times_and_single_history_rows(self):
        plan, checks = self.prepare()
        first = self.execute(plan, checks)
        before = self.db.db_path.read_bytes()
        second = self.executor.execute(plan, checks, now=self.now + timedelta(seconds=1))
        self.assertEqual(first, second)
        self.assertEqual(before, self.db.db_path.read_bytes())
        self.assertTrue(all(len(self.db.item_history(i)) == 1 for i in ("badge", "key")))

    def test_reusing_attempt_id_with_changed_outcomes_is_rejected(self):
        plan, checks = self.prepare()
        self.execute(plan, checks)
        before = self.db.db_path.read_bytes()
        with self.assertRaises(SelectionError) as caught:
            self.execute(plan, checks, options=SimulationOptions(outcomes=(
                OutcomeOverride("key", "FAILED_UNCHANGED", "다른 결과"),)))
        self.assertEqual(Code.EVENT_CONFLICT, caught.exception.code)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_state_change_after_selection_blocks_before_any_new_attempt(self):
        plan, checks = self.prepare()
        item = self.items()["key"]
        self.db.record_item_result("u1", "key", "RETURN", outcome="SUCCESS", target_location="tray:9",
                                   event_id="concurrent-event", occurred_at=self.now - timedelta(seconds=1),
                                   expected_updated_at=item["updated_at"])
        before = self.db.db_path.read_bytes()
        report = self.execute(plan, checks)
        self.assertEqual(Code.STALE_STATE, report.status.code)
        self.assertTrue(report.blocked)
        self.assertFalse(report.started)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_record_error_keeps_earlier_success_and_does_not_repeat_simulated_move(self):
        plan, checks = self.prepare()
        original = self.db.record_item_result

        def record(**kwargs):
            if kwargs["item_id"] == "key":
                raise sqlite3.OperationalError("injected record failure")
            return original(**kwargs)

        with patch.object(self.db, "record_item_result", side_effect=record):
            report = self.execute(plan, checks)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        self.assertEqual(("badge",), report.completed_item_ids)
        self.assertEqual(("key",), report.unresolved_item_ids)
        self.assertEqual("ON_TRAY", self.items()["badge"]["status"])
        self.assertEqual("STORED", self.items()["key"]["status"])
        self.assertEqual([], self.db.item_history("key"))
        self.assertFalse(report.item_results[-1].record_status.success)
        self.assertEqual(report, self.execute(plan, checks))
        self.assertEqual([], self.db.item_history("key"))

    def test_existing_external_file_cannot_be_used_as_simulation_database(self):
        plan, checks = self.prepare()
        original_path = self.db.db_path
        with TemporaryDirectory(prefix="lockerbot-external-guard-") as directory:
            external = Path(directory) / "do-not-touch.sqlite3"
            external.write_bytes(b"external file must remain unchanged")
            self.db.db_path = external
            try:
                with self.assertRaisesRegex(SelectionError, "임시 DB 외에는"):
                    self.execute(plan, checks)
                self.assertEqual(b"external file must remain unchanged", external.read_bytes())
            finally:
                self.db.db_path = original_path

    def test_invalid_outcome_settings_are_rejected_without_writes(self):
        plan, checks = self.prepare()
        invalid = (
            SimulationOptions(target_location=""),
            SimulationOptions(outcomes=(OutcomeOverride("foreign", "SUCCESS"),)),
            SimulationOptions(outcomes=(OutcomeOverride("key", "BAD"),)),
            SimulationOptions(outcomes=(OutcomeOverride("key", "FAILED_UNCHANGED"),)),
            SimulationOptions(outcomes=(OutcomeOverride("key", "UNKNOWN", ""),)),
        )
        before = self.db.db_path.read_bytes()
        for options in invalid:
            with self.subTest(options=options), self.assertRaises(SelectionError):
                self.execute(plan, checks, options=options)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_database_is_removed_when_executor_context_exits(self):
        with SimulatedReturnExecutor() as isolated:
            path = isolated.storage.db_path
            self.assertTrue(path.is_file())
        self.assertFalse(path.parent.exists())
        with self.assertRaises(RuntimeError):
            _ = isolated.storage


if __name__ == "__main__":
    unittest.main()
