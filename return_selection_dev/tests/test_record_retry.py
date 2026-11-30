"""Recording retries resend immutable results and must never repeat a return."""

from dataclasses import asdict
from datetime import timedelta
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import test_retry as fixtures
from lockerbot_return_selection import (
    Code, OutcomeOverride, RecordFailure, SelectionError, SimulationOptions,
)


class RecordRetryTests(unittest.TestCase):
    def setUp(self):
        fixtures.RetryTests.setUp(self)

    observer = fixtures.RetryTests.observer
    items = fixtures.RetryTests.items

    def start(self, faults=(RecordFailure("key", before_save=1),), outcomes=()):
        self.executor.configure_record_failures(faults)
        return self.executor.execute(self.plan, self.observer(self.now)(self.plan), now=self.now,
                                     options=SimulationOptions(outcomes=outcomes))

    def save(self, request="save-1", task="task"):
        return self.executor.retry_records("session", task, request_id=request)

    def test_before_save_failure_recovers_with_identical_payload_and_no_return_call(self):
        initial = self.start()
        pending = initial.item_results[-1].result
        counts = self.executor.simulated_return_counts
        self.assertEqual(Code.STORAGE_ERROR, initial.status.code)
        self.assertEqual("STORED", self.items()["key"]["status"])
        with patch.object(self.executor, "execute", side_effect=AssertionError("no return execution")), \
             patch.object(self.executor, "retry", side_effect=AssertionError("no movement retry")), \
             patch("lockerbot_return_selection.simulation.uuid5", side_effect=AssertionError("no new event")):
            recovered = self.save()
        self.assertTrue(recovered.record_status.success)
        self.assertTrue(recovered.status.success)
        self.assertFalse(recovered.return_executed)
        self.assertEqual(asdict(pending), asdict(recovered.item_results[0].result))
        self.assertEqual(counts, self.executor.simulated_return_counts)
        self.assertEqual({"badge": 1, "key": 1}, counts)
        self.assertEqual(1, len(self.db.item_history("key")))
        self.assertEqual(1, len(self.db.item_history("badge")))
        self.assertEqual("ON_TRAY", self.items()["key"]["status"])
        self.assertEqual(2, self.executor.record_attempt_counts[pending.event_id])
        self.assertEqual((), recovered.pending_event_ids)

    def test_committed_but_acknowledgment_lost_is_deduplicated_before_token_check(self):
        initial = self.start(faults=(RecordFailure("key", after_save=1),))
        payload = initial.item_results[-1].result
        self.assertFalse(initial.item_results[-1].record_status.success)
        self.assertEqual("ON_TRAY", self.items()["key"]["status"])
        self.assertNotEqual(payload.expected_updated_at, self.items()["key"]["updated_at"])
        before = self.db.db_path.read_bytes()
        report = self.save()
        self.assertTrue(report.record_status.success)
        self.assertTrue(report.status.success)
        self.assertEqual(payload, report.item_results[0].result)
        self.assertEqual(before, self.db.db_path.read_bytes())
        self.assertEqual(1, len(self.db.item_history("key")))
        self.assertEqual({"badge": 1, "key": 1}, self.executor.simulated_return_counts)

    def test_failed_record_retry_keeps_payload_for_next_request_without_returning_again(self):
        initial = self.start(faults=(RecordFailure("key", before_save=2),))
        first = self.save()
        self.assertFalse(first.record_status.success)
        self.assertEqual((initial.item_results[-1].result.event_id,), first.pending_event_ids)
        self.assertEqual([], self.db.item_history("key"))
        counts = self.executor.record_attempt_counts
        self.assertEqual(first, self.save())
        self.assertEqual(counts, self.executor.record_attempt_counts)
        second = self.save("save-2")
        self.assertTrue(second.record_status.success)
        self.assertTrue(second.status.success)
        self.assertEqual(first.item_results[0].result, second.item_results[0].result)
        self.assertEqual({"badge": 1, "key": 1}, self.executor.simulated_return_counts)
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_acknowledgment_can_also_be_lost_during_record_retry(self):
        self.start(faults=(RecordFailure("key", before_save=1, after_save=1),))
        first = self.save()
        self.assertFalse(first.record_status.success)
        self.assertEqual(1, len(self.db.item_history("key")))
        second = self.save("save-2")
        self.assertTrue(second.record_status.success)
        self.assertEqual(1, len(self.db.item_history("key")))
        self.assertEqual(first.item_results[0].result, second.item_results[0].result)
        self.assertEqual({"badge": 1, "key": 1}, self.executor.simulated_return_counts)

    def test_same_request_replay_and_new_request_after_recovery_are_both_noops(self):
        self.start()
        first = self.save()
        before, counts = self.db.db_path.read_bytes(), self.executor.record_attempt_counts
        self.assertEqual(first, self.save())
        second = self.save("save-2")
        self.assertTrue(second.record_status.success)
        self.assertEqual((), second.item_results)
        self.assertEqual(2, len(second.skipped_recorded_event_ids))
        self.assertEqual(counts, self.executor.record_attempt_counts)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_reusing_record_request_id_for_other_task_conflicts(self):
        self.start()
        self.save()
        before = self.db.db_path.read_bytes()
        with self.assertRaises(SelectionError) as caught:
            self.save(task="other-task")
        self.assertEqual(Code.EVENT_CONFLICT, caught.exception.code)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_unknown_task_or_session_has_no_results_to_fabricate(self):
        self.start()
        before = self.db.db_path.read_bytes()
        for session, task in (("session", "missing"), ("other-session", "task")):
            with self.subTest(session=session), self.assertRaises(SelectionError) as caught:
                self.executor.retry_records(session, task, request_id="save-1")
            self.assertEqual(Code.NOT_FOUND, caught.exception.code)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_stale_payload_is_not_rewritten_to_force_a_save(self):
        initial = self.start()
        payload = initial.item_results[-1].result
        row = self.items()["key"]
        self.db.record_item_result("u1", "key", "STORE", outcome="SUCCESS", target_location="drawer:9",
                                   event_id="external", occurred_at=self.now + timedelta(seconds=1),
                                   expected_updated_at=row["updated_at"])
        before = self.db.db_path.read_bytes()
        report = self.save()
        self.assertEqual(Code.STALE_STATE, report.record_status.code)
        self.assertFalse(report.status.success)
        self.assertEqual(payload, report.item_results[0].result)
        self.assertEqual((payload.event_id,), report.pending_event_ids)
        self.assertEqual(before, self.db.db_path.read_bytes())
        self.assertEqual({"badge": 1, "key": 1}, self.executor.simulated_return_counts)

    def test_saved_old_event_does_not_clobber_later_external_state(self):
        self.start(faults=(RecordFailure("key", after_save=1),))
        row = self.items()["key"]
        self.db.record_item_result("u1", "key", "STORE", outcome="SUCCESS", target_location="drawer:9",
                                   event_id="external-store", occurred_at=self.now + timedelta(seconds=1),
                                   expected_updated_at=row["updated_at"])
        before = self.db.db_path.read_bytes()
        report = self.save()
        self.assertTrue(report.record_status.success)  # Original event exists.
        self.assertEqual(Code.STALE_STATE, report.status.code)
        self.assertFalse(report.status.success)
        self.assertEqual(before, self.db.db_path.read_bytes())
        self.assertEqual("drawer:9", self.items()["key"]["location"])
        self.assertEqual(2, len(self.db.item_history("key")))

    def test_record_retry_does_not_resume_items_that_were_never_attempted(self):
        self.start(faults=(RecordFailure("badge", before_save=1),))
        self.assertEqual({"badge": 1}, self.executor.simulated_return_counts)
        report = self.save()
        self.assertTrue(report.record_status.success)
        self.assertEqual(Code.STATE_UNKNOWN, report.status.code)
        self.assertEqual(("key",), report.unresolved_item_ids)
        self.assertEqual({"badge": 1}, self.executor.simulated_return_counts)
        self.assertEqual([], self.db.item_history("key"))
        self.assertEqual("STORED", self.items()["key"]["status"])

    def test_recorded_failed_return_is_not_misreported_as_success(self):
        self.start(outcomes=(OutcomeOverride("key", "FAILED_UNCHANGED", "미이동 확인"),))
        report = self.save()
        self.assertTrue(report.record_status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, report.status.code)
        self.assertFalse(report.status.success)
        self.assertEqual("FAILED_UNCHANGED", self.db.item_history("key")[0]["outcome"])
        self.assertEqual("STORED", self.items()["key"]["status"])

    def test_recorded_unknown_result_remains_unknown_without_more_returns(self):
        self.start(outcomes=(OutcomeOverride("key", "UNKNOWN", "위치 불명"),))
        report = self.save()
        self.assertTrue(report.record_status.success)
        self.assertEqual(Code.STATE_UNKNOWN, report.status.code)
        self.assertEqual("UNKNOWN", self.items()["key"]["status"])
        self.assertIsNone(self.items()["key"]["location"])
        self.assertEqual({"badge": 1, "key": 1}, self.executor.simulated_return_counts)

    def test_movement_retry_is_allowed_only_after_failed_result_is_saved(self):
        self.start(outcomes=(OutcomeOverride("key", "FAILED_UNCHANGED", "미이동 확인"),))
        self.save()
        report = self.executor.retry("session", "task", retry_task_id="move-retry", now=self.now + timedelta(seconds=1),
                                     observe=self.observer(self.now + timedelta(seconds=1)))
        self.assertTrue(report.status.success)
        self.assertEqual(("key",), report.target_item_ids)
        self.assertEqual({"badge": 1, "key": 2}, self.executor.simulated_return_counts)
        self.assertEqual(["FAILED_UNCHANGED", "SUCCESS"], [e["outcome"] for e in self.db.item_history("key")])

    def test_record_recovery_of_movement_retry_refreshes_its_cached_reply(self):
        self.start(faults=(), outcomes=(OutcomeOverride("badge", "FAILED_UNCHANGED", "최초 실패"),))
        with patch.object(self.db, "record_item_result", side_effect=sqlite3.OperationalError("retry write failed")):
            move = self.executor.retry("session", "task", retry_task_id="move-retry", now=self.now + timedelta(seconds=1),
                                       observe=self.observer(self.now + timedelta(seconds=1)))
        self.assertEqual(Code.STORAGE_ERROR, move.status.code)
        before_counts = self.executor.simulated_return_counts
        recorded = self.save(task="move-retry")
        self.assertTrue(recorded.status.success)
        observer = Mock(side_effect=AssertionError("cached movement retry must not run"))
        replay = self.executor.retry("session", "task", retry_task_id="move-retry", now=self.now + timedelta(seconds=2),
                                     observe=observer)
        self.assertTrue(replay.status.success)
        observer.assert_not_called()
        self.assertEqual(before_counts, self.executor.simulated_return_counts)
        self.assertEqual(2, len(self.db.item_history("badge")))
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_execute_replay_after_record_recovery_does_not_repeat_returns(self):
        self.start()
        self.save()
        counts = self.executor.simulated_return_counts
        report = self.executor.execute(self.plan, self.observer(self.now)(self.plan), now=self.now)
        self.assertTrue(report.status.success)
        self.assertEqual(counts, self.executor.simulated_return_counts)
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_record_retry_still_rejects_an_external_database_path(self):
        self.start()
        original = self.db.db_path
        with TemporaryDirectory(prefix="lockerbot-record-external-") as directory:
            external = Path(directory) / "external.sqlite3"
            external.write_bytes(b"keep unchanged")
            self.db.db_path = external
            try:
                with self.assertRaises(SelectionError):
                    self.save()
                self.assertEqual(b"keep unchanged", external.read_bytes())
            finally:
                self.db.db_path = original


if __name__ == "__main__":
    unittest.main()
