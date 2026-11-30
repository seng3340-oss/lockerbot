"""Retry failed moves in the same temporary DB without returning successes twice."""

from datetime import datetime, timedelta, timezone
import sqlite3
import unittest
from unittest.mock import Mock, patch

import _support
from lockerbot_return_selection import (
    AuthenticatedSession, Code, OutcomeOverride, ReturnRequest, SelectionError,
    SimulationOptions, SimulatedReturnExecutor, assess_detection, detection_queries,
    mock_detection, select_from_storage,
)


class RetryTests(unittest.TestCase):
    def setUp(self):
        self.executor = SimulatedReturnExecutor().__enter__()
        self.addCleanup(self.executor.__exit__, None, None, None)
        self.db = self.executor.storage
        self.now = datetime(2026, 11, 29, 6, tzinfo=timezone.utc)
        self.db.register_user("u1", "테스트 사용자")
        for item_id, kind, location in (("badge", "ACCESS_CARD", "badge-slot:1"),
                                         ("key", "BELONGING", "drawer:1"),
                                         ("wallet", "BELONGING", "drawer:1")):
            self.db.register_item(item_id, "u1", item_id, kind, status="STORED", location=location,
                                  observed_at=self.now - timedelta(minutes=5))
        session = AuthenticatedSession("session", "u1", self.now + timedelta(minutes=5), True)
        request = ReturnRequest("session", "task", "CHECK_OUT", include_item_ids=("key",))
        self.plan = select_from_storage(self.db, request, session, now=self.now)

    def observer(self, now, *, missing=(), seen=None):
        def observe(plan):
            if seen is not None:
                seen.extend(plan.target_item_ids)
            results = []
            for query in detection_queries(plan):
                batch = mock_detection(query, now=now,
                                       missing_item_ids=tuple(i for i in query.target_item_ids if i in missing))
                results.append((query, assess_detection(query, batch, now=now)))
            return results
        return observe

    def start(self, outcomes=None):
        outcomes = (OutcomeOverride("badge", "FAILED_UNCHANGED", "최초 파지 실패·미이동 확인"),) if outcomes is None else outcomes
        return self.executor.execute(self.plan, self.observer(self.now)(self.plan), now=self.now,
                                     options=SimulationOptions(outcomes=outcomes))

    def retry(self, *, parent="task", task="retry-1", second=1, options=SimulationOptions(), observe=None):
        now = self.now + timedelta(seconds=second)
        return self.executor.retry("session", parent, retry_task_id=task, now=now,
                                   options=options, observe=observe or self.observer(now))

    def items(self):
        return {i["item_id"]: i for i in self.db.list_items("u1")}

    def test_successful_retry_only_moves_failed_card_and_preserves_key_history(self):
        initial = self.start()
        key_before, key_history = self.items()["key"], self.db.item_history("key")
        seen = []
        report = self.retry(observe=self.observer(self.now + timedelta(seconds=1), seen=seen))
        self.assertEqual(["badge"], seen)
        self.assertEqual(("badge",), report.target_item_ids)
        self.assertEqual(("key",), report.skipped_completed_item_ids)
        self.assertEqual(("badge", "key"), report.completed_item_ids)
        self.assertEqual((), report.unresolved_item_ids)
        self.assertTrue(report.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, initial.status.code)  # Original result is preserved.
        self.assertEqual(key_before, self.items()["key"])
        self.assertEqual(key_history, self.db.item_history("key"))
        events = self.db.item_history("badge")
        self.assertEqual(["FAILED_UNCHANGED", "SUCCESS"], [i["outcome"] for i in events])
        self.assertNotEqual(events[0]["event_id"], events[1]["event_id"])
        self.assertLess(events[0]["occurred_at"], events[1]["occurred_at"])
        self.assertEqual(events[0]["expected_updated_at"], events[1]["expected_updated_at"])
        self.assertEqual("ON_TRAY", self.items()["badge"]["status"])
        self.assertEqual([], self.db.item_history("wallet"))
        self.assertEqual([], self.db.attendance_history("u1"))

    def test_failed_retry_adds_failure_event_without_repeating_previous_success(self):
        self.start()
        options = SimulationOptions(outcomes=(OutcomeOverride("badge", "FAILED_UNCHANGED", "재시도도 미이동 확인"),))
        report = self.retry(options=options)
        self.assertEqual(Code.EXECUTION_FAILED, report.attempt.status.code)
        self.assertEqual(Code.PARTIAL_FAILURE, report.status.code)
        self.assertEqual(("key",), report.completed_item_ids)
        self.assertEqual(("badge",), report.unresolved_item_ids)
        self.assertEqual(["FAILED_UNCHANGED", "FAILED_UNCHANGED"],
                         [e["outcome"] for e in self.db.item_history("badge")])
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_multiple_retry_rounds_track_latest_failure_then_success(self):
        self.start()
        failed = self.retry(options=SimulationOptions(outcomes=(
            OutcomeOverride("badge", "FAILED_UNCHANGED", "재실패"),)))
        done = self.retry(parent=failed.task_id, task="retry-2", second=2)
        self.assertTrue(done.status.success)
        self.assertEqual(["FAILED_UNCHANGED", "FAILED_UNCHANGED", "SUCCESS"],
                         [e["outcome"] for e in self.db.item_history("badge")])
        self.assertEqual(3, len({e["event_id"] for e in self.db.item_history("badge")}))
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_replaying_retry_id_does_not_observe_move_or_write_again(self):
        self.start()
        first = self.retry()
        before = self.db.db_path.read_bytes()
        observer = Mock(side_effect=AssertionError("must not observe on replay"))
        repeated = self.retry(second=2, observe=observer)
        self.assertEqual(first, repeated)
        observer.assert_not_called()
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_changed_retry_command_or_parent_conflicts_without_writes(self):
        self.start()
        self.retry()
        before = self.db.db_path.read_bytes()
        for kwargs in ({"options": SimulationOptions(target_location="tray:9")}, {"parent": "other"}):
            with self.subTest(kwargs=kwargs), self.assertRaises(SelectionError) as caught:
                self.retry(**kwargs)
            self.assertEqual(Code.EVENT_CONFLICT, caught.exception.code)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_retry_after_initial_success_is_noop(self):
        self.start(outcomes=())
        before = self.db.db_path.read_bytes()
        observer = Mock(side_effect=AssertionError("no failed targets"))
        report = self.retry(observe=observer)
        self.assertTrue(report.status.success)
        self.assertFalse(report.attempt.started)
        self.assertEqual((), report.target_item_ids)
        self.assertEqual(("badge", "key"), report.skipped_completed_item_ids)
        observer.assert_not_called()
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_retry_after_retry_success_also_skips_all_successes(self):
        self.start()
        first = self.retry()
        before = self.db.db_path.read_bytes()
        report = self.retry(parent=first.task_id, task="retry-2", second=2)
        self.assertTrue(report.status.success)
        self.assertFalse(report.attempt.started)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_failed_key_can_be_retried_without_returning_successful_card_again(self):
        self.start(outcomes=(OutcomeOverride("key", "FAILED_UNCHANGED", "차키 실패"),))
        report = self.retry()
        self.assertEqual(("key",), report.target_item_ids)
        self.assertEqual(("badge",), report.skipped_completed_item_ids)
        self.assertTrue(report.status.success)
        self.assertEqual(1, len(self.db.item_history("badge")))
        self.assertEqual(2, len(self.db.item_history("key")))

    def test_both_failed_items_can_be_retried(self):
        self.start(outcomes=tuple(OutcomeOverride(i, "FAILED_UNCHANGED", "미이동 확인") for i in ("badge", "key")))
        report = self.retry()
        self.assertEqual(("badge", "key"), report.target_item_ids)
        self.assertEqual((), report.skipped_completed_item_ids)
        self.assertTrue(report.status.success)
        self.assertTrue(all(len(self.db.item_history(i)) == 2 for i in ("badge", "key")))

    def test_unknown_outcome_and_unattempted_items_are_not_automatically_retried(self):
        self.start(outcomes=(OutcomeOverride("badge", "UNKNOWN", "위치 불명"),))
        before = self.db.db_path.read_bytes()
        observer = Mock()
        report = self.retry(observe=observer)
        self.assertEqual(Code.STATE_UNKNOWN, report.status.code)
        self.assertTrue(report.attempt.blocked)
        observer.assert_not_called()
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_storage_error_is_not_retried_as_a_physical_failure(self):
        original = self.db.record_item_result

        def record(**kwargs):
            if kwargs["item_id"] == "key":
                raise sqlite3.OperationalError("record failure")
            return original(**kwargs)

        with patch.object(self.db, "record_item_result", side_effect=record):
            self.start(outcomes=())
        before = self.db.db_path.read_bytes()
        observer = Mock()
        report = self.retry(observe=observer)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        observer.assert_not_called()
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_failed_item_state_change_blocks_retry_before_new_observation(self):
        self.start()
        row = self.items()["badge"]
        self.db.record_item_result("u1", "badge", "RETURN", outcome="SUCCESS", target_location="tray:9",
                                   event_id="external", occurred_at=self.now + timedelta(seconds=1),
                                   expected_updated_at=row["updated_at"])
        before = self.db.db_path.read_bytes()
        observer = Mock()
        report = self.retry(second=2, observe=observer)
        self.assertEqual(Code.STALE_STATE, report.status.code)
        observer.assert_not_called()
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_new_unchanged_failure_history_is_detected_even_when_state_token_matches(self):
        self.start()
        row = self.items()["badge"]
        self.db.record_item_result("u1", "badge", "RETURN", outcome="FAILED_UNCHANGED", target_location="tray:1",
                                   event_id="external-failure", occurred_at=self.now + timedelta(seconds=1),
                                   expected_updated_at=row["updated_at"], reason="추가 확인 실패")
        before = self.db.db_path.read_bytes()
        report = self.retry(second=2)
        self.assertEqual(Code.STALE_STATE, report.status.code)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_changed_successful_item_is_not_silently_returned_again(self):
        self.start()
        row = self.items()["key"]
        self.db.record_item_result("u1", "key", "STORE", outcome="SUCCESS", target_location="drawer:9",
                                   event_id="external-store", occurred_at=self.now + timedelta(seconds=1),
                                   expected_updated_at=row["updated_at"])
        before = self.db.db_path.read_bytes()
        report = self.retry(second=2)
        self.assertEqual(Code.STALE_STATE, report.status.code)
        self.assertTrue(report.attempt.blocked)
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_missing_parent_wrong_session_and_reused_task_ids_are_rejected(self):
        self.start()
        for session, parent, retry, code in (
            ("session", "missing", "retry-1", Code.NOT_FOUND),
            ("other-session", "task", "retry-1", Code.NOT_FOUND),
            ("session", "task", "task", Code.EVENT_CONFLICT),
        ):
            with self.subTest(session=session, parent=parent), self.assertRaises(SelectionError) as caught:
                self.executor.retry(session, parent, retry_task_id=retry, now=self.now + timedelta(seconds=1),
                                     observe=self.observer(self.now + timedelta(seconds=1)))
            self.assertEqual(code, caught.exception.code)

    def test_retry_options_cannot_include_already_successful_items(self):
        self.start()
        before = self.db.db_path.read_bytes()
        with self.assertRaises(SelectionError):
            self.retry(options=SimulationOptions(outcomes=(OutcomeOverride("key", "SUCCESS"),)))
        self.assertEqual(before, self.db.db_path.read_bytes())

    def test_retry_time_must_follow_previous_attempt_time(self):
        self.start()
        with self.assertRaises(SelectionError) as caught:
            self.retry(second=0)
        self.assertEqual(Code.STALE_STATE, caught.exception.code)
        self.assertTrue(self.retry().status.success)

    def test_fresh_detection_failure_records_nothing_and_next_retry_can_recover(self):
        self.start()
        before = self.db.db_path.read_bytes()
        blocked = self.retry(observe=self.observer(self.now + timedelta(seconds=1), missing=("badge",)))
        self.assertEqual(Code.NOT_FOUND, blocked.attempt.status.code)
        self.assertEqual(Code.PARTIAL_FAILURE, blocked.status.code)
        self.assertEqual(before, self.db.db_path.read_bytes())
        done = self.retry(parent=blocked.task_id, task="retry-2", second=2)
        self.assertTrue(done.status.success)
        self.assertEqual(2, len(self.db.item_history("badge")))
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_initial_detection_block_is_not_a_recorded_return_attempt(self):
        checks = self.observer(self.now, missing=("badge",))(self.plan)
        report = self.executor.execute(self.plan, checks, now=self.now)
        self.assertTrue(report.blocked)
        with self.assertRaises(SelectionError) as caught:
            self.retry()
        self.assertEqual(Code.NOT_FOUND, caught.exception.code)

    def test_old_observation_cannot_be_reused_for_new_retry_goal(self):
        self.start()
        before = self.db.db_path.read_bytes()
        with self.assertRaises(SelectionError) as caught:
            self.retry(observe=self.observer(self.now))
        self.assertEqual(Code.STALE_STATE, caught.exception.code)
        self.assertEqual(before, self.db.db_path.read_bytes())


if __name__ == "__main__":
    unittest.main()
