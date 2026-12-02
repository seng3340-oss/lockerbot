from dataclasses import replace
from datetime import timedelta
import sqlite3
from unittest.mock import Mock
import unittest

from _support import StorageCase
from lockerbot_storage import Storage
from lockerbot_return_selection import (
    Code, ItemSnapshot, SelectionError, detection_queries, select_from_storage,
    select_return_targets,
)


class SelectionTests(StorageCase):
    def assert_error(self, code, operation):
        with self.assertRaises(SelectionError) as caught:
            operation()
        self.assertEqual(code, caught.exception.code)

    def test_go_out_defaults_to_all_belongings_and_keeps_card(self):
        self.add("key-1")
        self.add("wallet-1")
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        plan = self.plan()
        self.assertEqual(("key-1", "wallet-1"), plan.target_item_ids)
        self.assertEqual(["badge-1"], [s.item_id for s in plan.skipped])
        self.assertTrue(plan.status.success)

    def test_go_out_never_returns_card_even_if_the_interpreter_sets_the_flag(self):
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        self.assertEqual((), self.plan(return_access_card=True).target_item_ids)

    def test_checkout_requires_card_even_when_flag_is_false(self):
        self.add()
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        self.assertEqual(("badge-1", "key-1"), self.plan(task_type="CHECK_OUT").target_item_ids)

    def test_checkout_only_card_never_needs_belonging_query(self):
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        plan = self.plan(task_type="CHECK_OUT")
        queries = detection_queries(plan)
        self.assertTrue(plan.status.success)
        self.assertEqual(["badge-slot:1"], [q.location_id for q in queries])

    def test_no_items_go_out_is_valid_and_has_no_detection_query(self):
        plan = self.plan()
        self.assertTrue(plan.status.success)
        self.assertEqual((), plan.target_item_ids)
        self.assertEqual((), detection_queries(plan))

    def test_no_items_checkout_reports_missing_required_card(self):
        plan = self.plan(task_type="CHECK_OUT")
        self.assertEqual(Code.NOT_FOUND, plan.status.code)
        self.assertEqual((), plan.blocked_item_ids)  # No invented card ID.
        self.assertEqual(1, len(plan.issues))

    def test_go_out_ignores_card_flag_without_requiring_a_registered_card(self):
        self.assertTrue(self.plan(return_access_card=True).status.success)

    def test_checkout_partial_plan_retains_belongings_when_card_missing(self):
        self.add()
        plan = self.plan(task_type="CHECK_OUT")
        self.assertEqual(("key-1",), plan.target_item_ids)
        self.assertEqual(Code.PARTIAL_FAILURE, plan.status.code)

    def test_include_and_exclude_selection(self):
        self.add("key-1")
        self.add("wallet-1")
        self.assertEqual(("wallet-1",), self.plan(include_item_ids=("wallet-1",)).target_item_ids)
        self.assertEqual(("key-1",), self.plan(exclude_item_ids=("wallet-1",)).target_item_ids)
        self.assertEqual((), self.plan(exclude_item_ids=("key-1", "wallet-1")).target_item_ids)

    def test_checkout_inclusion_never_removes_required_card(self):
        self.add("key-1")
        self.add("wallet-1")
        self.add("badge-1", kind="ACCESS_CARD")
        self.assertEqual(("badge-1", "wallet-1"), self.plan(
            task_type="CHECK_OUT", include_item_ids=("wallet-1",)).target_item_ids)

    def test_duplicate_overlap_and_card_array_requests_are_rejected(self):
        self.add()
        self.add("badge-1", kind="ACCESS_CARD")
        cases = (
            {"include_item_ids": ("key-1", "key-1")},
            {"exclude_item_ids": ("key-1", "key-1")},
            {"include_item_ids": ("key-1",), "exclude_item_ids": ("key-1",)},
            {"include_item_ids": ("badge-1",)},
            {"task_type": "CHECK_OUT", "exclude_item_ids": ("badge-1",)},
        )
        for case in cases:
            with self.subTest(case=case):
                self.assert_error(Code.INVALID_REQUEST, lambda: self.plan(**case))

    def test_foreign_and_nonexistent_ids_are_not_selectable(self):
        self.add("foreign-key", owner="u2")
        for item_id in ("foreign-key", "missing"):
            with self.subTest(item_id=item_id):
                self.assert_error(Code.NOT_FOUND, lambda: self.plan(include_item_ids=(item_id,)))

    def test_unknown_is_not_empty_or_a_current_location(self):
        self.add(status="UNKNOWN")
        plan = self.plan()
        self.assertEqual(Code.STATE_UNKNOWN, plan.status.code)
        self.assertEqual(("key-1",), plan.blocked_item_ids)
        self.assertEqual((), detection_queries(plan))

    def test_last_confirmed_location_does_not_recover_unknown(self):
        self.add()
        before = self.db.list_items("u1")[0]
        self.db.record_item_result("u1", "key-1", "RETURN", outcome="UNKNOWN",
                                   target_location="tray:1", event_id="uncertain",
                                   occurred_at=self.now - timedelta(seconds=1),
                                   expected_updated_at=before["updated_at"], reason="현재 위치 불명")
        self.assertEqual("drawer:1", self.db.list_items("u1")[0]["last_confirmed_location"])
        plan = self.plan()
        self.assertEqual(Code.STATE_UNKNOWN, plan.status.code)
        self.assertEqual((), detection_queries(plan))

    def test_explicitly_excluded_unknown_does_not_block_other_items(self):
        self.add("unknown", status="UNKNOWN")
        self.add("key-1")
        plan = self.plan(exclude_item_ids=("unknown",))
        self.assertTrue(plan.status.success)
        self.assertEqual(("key-1",), plan.target_item_ids)

    def test_known_targets_are_retained_when_another_item_is_unknown(self):
        self.add("unknown", status="UNKNOWN")
        self.add("key-1")
        self.assertEqual(Code.PARTIAL_FAILURE, self.plan().status.code)
        self.assertEqual(("key-1",), self.plan().target_item_ids)

    def test_nonstored_belongings_are_not_returned_again(self):
        self.add("on-tray", status="ON_TRAY", location="tray:1")
        self.add("with-user", status="WITH_USER", location="user:u1")
        plan = self.plan()
        self.assertTrue(plan.status.success)
        self.assertEqual((), plan.targets)
        self.assertEqual(2, len(plan.skipped))

    def test_required_nonstored_card_requires_review(self):
        for status in ("ON_TRAY", "WITH_USER", "UNKNOWN"):
            with self.subTest(status=status):
                card = ItemSnapshot("badge", "u1", "출입증", "ACCESS_CARD", status,
                                    None if status == "UNKNOWN" else "tray:1", "snapshot-token")
                plan = select_return_targets(replace(self.request, task_type="CHECK_OUT"),
                                             self.session, (card,), now=self.now)
                self.assertEqual(Code.STATE_UNKNOWN, plan.status.code)
                self.assertEqual(("badge",), plan.blocked_item_ids)

    def test_multiple_registered_cards_are_not_arbitrarily_discarded(self):
        self.add("badge-1", kind="ACCESS_CARD")
        self.add("badge-2", kind="ACCESS_CARD")
        self.assertEqual(("badge-1", "badge-2"), self.plan(task_type="CHECK_OUT").target_item_ids)

    def test_invalid_authentication_is_rejected_before_db_read(self):
        storage = Mock()
        cases = (
            (replace(self.session, verified=False), Code.NOT_RECOGNIZED),
            (replace(self.session, expires_at=self.now), Code.SESSION_EXPIRED),
            (replace(self.session, session_id="another-session"), Code.IDENTITY_MISMATCH),
        )
        for session, code in cases:
            with self.subTest(code=code):
                self.assert_error(code, lambda: select_from_storage(
                    storage, self.request, session, now=self.now))
        storage.list_items.assert_not_called()

    def test_invalid_requests_and_naive_time_are_rejected(self):
        for changes in ({"task_type": "CHECK_IN"}, {"task_id": ""},
                        {"timeout_seconds": 0}, {"timeout_seconds": float("nan")},
                        {"timeout_seconds": float("inf")}, {"timeout_seconds": True},
                        {"return_access_card": 1}, {"include_item_ids": "key-1"},
                        {"include_item_ids": ("",)}):
            with self.subTest(changes=changes):
                self.assert_error(Code.INVALID_REQUEST, lambda: self.plan(**changes))
        self.assert_error(Code.INVALID_REQUEST, lambda: select_from_storage(
            self.db, self.request, self.session, now=self.now.replace(tzinfo=None)))

    def test_registered_empty_user_differs_from_unknown_user(self):
        self.assertTrue(self.plan().status.success)
        self.assert_error(Code.NOT_FOUND, lambda: select_from_storage(
            self.db, self.request, replace(self.session, user_id="missing"), now=self.now))

    def test_storage_errors_never_become_empty_inventory_or_create_db(self):
        path = self.db_path.parent / "does-not-exist.sqlite3"
        self.assert_error(Code.STORAGE_ERROR, lambda: select_from_storage(
            Storage(path), self.request, self.session, now=self.now))
        self.assertFalse(path.exists())
        with sqlite3.connect(self.db_path) as connection:
            connection.execute("PRAGMA user_version=99")
        self.assert_error(Code.STORAGE_ERROR, self.plan)

    def test_storage_adapter_always_reads_full_snapshot(self):
        storage = Mock()
        storage.list_items.return_value = []
        select_from_storage(storage, self.request, self.session, now=self.now)
        storage.list_items.assert_called_once_with("u1", stored_only=False)

    def test_foreign_or_duplicate_snapshot_is_rejected(self):
        self.add()
        item = ItemSnapshot.from_record(self.db.list_items("u1")[0])
        for items, code in (((replace(item, owner_id="u2"),), Code.OWNERSHIP_ERROR),
                            ((item, item), Code.INVALID_REQUEST)):
            self.assert_error(code, lambda: select_return_targets(
                self.request, self.session, items, now=self.now))

    def test_selection_preserves_db_bytes_histories_and_snapshot_token(self):
        self.add()
        before_bytes = self.db_path.read_bytes()
        before = self.db.list_items("u1")
        plan = self.plan()
        self.assertEqual(before[0]["updated_at"], plan.targets[0].updated_at)
        self.assertEqual(before, self.db.list_items("u1"))
        self.assertEqual([], self.db.attendance_history("u1"))
        self.assertEqual([], self.db.item_history("key-1"))
        self.assertEqual(before_bytes, self.db_path.read_bytes())


if __name__ == "__main__":
    unittest.main()
