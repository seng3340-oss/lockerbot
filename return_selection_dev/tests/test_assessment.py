"""Whole selection/perception verdicts must not conceal missing required items."""

from dataclasses import replace
import unittest

from _support import StorageCase
from lockerbot_return_selection import (
    Code, OperationStatus, SelectionError, assess_detection, combine_results,
    detection_queries, mock_detection, select_from_storage,
)


class OverallAssessmentTests(StorageCase):
    def setUp(self):
        super().setUp()
        self.add("key-1")

    def results(self, plan, *, missing=(), failure=None):
        pairs = []
        for query in detection_queries(plan):
            batch = mock_detection(query, now=self.now,
                                   missing_item_ids=tuple(i for i in query.target_item_ids if i in missing),
                                   failure_code=failure)
            pairs.append((query, assess_detection(query, batch, now=self.now)))
        return pairs

    def checkout(self):
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        return self.plan(task_type="CHECK_OUT")

    def test_normal_outing_passes_and_preserves_database(self):
        before = self.db_path.read_bytes()
        plan = self.plan()
        overall = combine_results(plan, self.results(plan))
        self.assertTrue(overall.status.success)
        self.assertEqual(Code.OK, overall.status.code)
        self.assertEqual(("key-1",), overall.recognized_item_ids)
        self.assertEqual((), overall.unresolved_item_ids)
        self.assertEqual((), overall.issues)
        self.assertEqual(before, self.db_path.read_bytes())

    def test_normal_checkout_requires_and_recognizes_card(self):
        plan = self.checkout()
        self.assertFalse(plan.request.return_access_card)
        overall = combine_results(plan, self.results(plan))
        self.assertTrue(overall.status.success)
        self.assertEqual(("badge-1", "key-1"), overall.recognized_item_ids)

    def test_missing_only_key_fails_despite_successful_selection(self):
        plan = self.plan()
        self.assertTrue(plan.status.success)
        overall = combine_results(plan, self.results(plan, missing=("key-1",)))
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.NOT_FOUND, overall.status.code)
        self.assertEqual(("key-1",), overall.unresolved_item_ids)
        self.assertEqual((), overall.recognized_item_ids)

    def test_missing_required_card_never_becomes_checkout_success(self):
        plan = self.checkout()
        overall = combine_results(plan, self.results(plan, missing=("badge-1",)))
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, overall.status.code)
        self.assertEqual(("key-1",), overall.recognized_item_ids)
        self.assertEqual(("badge-1",), overall.unresolved_item_ids)
        self.assertIn("필수 출입증", overall.status.message)

    def test_no_requested_items_found_returns_not_found(self):
        plan = self.checkout()
        overall = combine_results(plan, self.results(plan, missing=plan.target_item_ids))
        self.assertEqual(Code.NOT_FOUND, overall.status.code)
        self.assertEqual(("badge-1", "key-1"), overall.unresolved_item_ids)

    def test_timeout_is_not_upgraded_to_ok_or_empty_inventory(self):
        plan = self.plan()
        overall = combine_results(plan, self.results(plan, failure=Code.TIMEOUT))
        self.assertEqual(Code.TIMEOUT, overall.status.code)
        self.assertFalse(overall.status.success)
        self.assertEqual(("key-1",), overall.unresolved_item_ids)

    def test_unknown_inventory_still_blocks_when_all_known_targets_are_found(self):
        self.add("unknown", status="UNKNOWN")
        plan = self.plan()
        overall = combine_results(plan, self.results(plan))
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, overall.status.code)
        self.assertEqual(("unknown",), overall.unresolved_item_ids)
        self.assertEqual(("key-1",), overall.recognized_item_ids)

    def test_unregistered_required_card_is_not_hidden_by_empty_unresolved_ids(self):
        plan = self.plan(task_type="CHECK_OUT")
        overall = combine_results(plan, self.results(plan))
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, overall.status.code)
        self.assertEqual((), overall.unresolved_item_ids)  # Missing registration has no known ID.
        self.assertTrue(any(i.code == Code.NOT_FOUND and not i.item_id for i in overall.issues))

    def test_empty_outing_is_valid_but_empty_checkout_is_not(self):
        session = replace(self.session, user_id="u2")
        for task_type, expected in (("GO_OUT", Code.OK), ("CHECK_OUT", Code.NOT_FOUND)):
            with self.subTest(task_type=task_type):
                plan = select_from_storage(self.db, replace(self.request, task_type=task_type),
                                           session, now=self.now)
                self.assertEqual(expected, combine_results(plan, ()).status.code)

    def test_only_unknown_inventory_is_not_an_empty_success(self):
        self.add("unknown", status="UNKNOWN")
        plan = self.plan(include_item_ids=("unknown",))
        overall = combine_results(plan, ())
        self.assertEqual(Code.STATE_UNKNOWN, overall.status.code)
        self.assertEqual(("unknown",), overall.unresolved_item_ids)

    def test_missing_all_perception_results_is_not_vacuous_success(self):
        overall = combine_results(self.plan(), ())
        self.assertEqual(Code.STATE_UNKNOWN, overall.status.code)
        self.assertEqual(("key-1",), overall.unresolved_item_ids)

    def test_missing_card_location_response_blocks_checkout(self):
        plan = self.checkout()
        results = [(q, c) for q, c in self.results(plan) if q.location_id != "badge-slot:1"]
        overall = combine_results(plan, results)
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, overall.status.code)
        self.assertEqual(("badge-1",), overall.unresolved_item_ids)

    def test_invalid_pose_remains_unresolved_even_when_item_id_was_found(self):
        plan = self.plan()
        query = detection_queries(plan)[0]
        batch = mock_detection(query, now=self.now)
        batch = replace(batch, items=(replace(batch.items[0], pose_valid=False),))
        check = assess_detection(query, batch, now=self.now)
        self.assertEqual((), check.missing_item_ids)
        overall = combine_results(plan, [(query, check)])
        self.assertEqual(Code.POSE_INVALID, overall.status.code)
        self.assertEqual(("key-1",), overall.unresolved_item_ids)

    def test_upstream_global_failure_is_preserved_even_when_all_ids_were_found(self):
        plan = self.plan()
        query, check = self.results(plan)[0]
        check = replace(check, status=OperationStatus(Code.PARTIAL_FAILURE, "카메라 결과 추가 확인 필요"))
        overall = combine_results(plan, [(query, check)])
        self.assertFalse(overall.status.success)
        self.assertEqual(Code.PARTIAL_FAILURE, overall.status.code)
        self.assertEqual(("key-1",), overall.recognized_item_ids)
        self.assertEqual((), overall.unresolved_item_ids)

    def test_duplicate_or_different_task_results_cannot_be_combined(self):
        plan = self.plan()
        query, check = self.results(plan)[0]
        for results in ([(query, check), (query, check)],
                        [(replace(query, task_id="other-task"), check)]):
            with self.subTest(results=results), self.assertRaises(SelectionError):
                combine_results(plan, results)

    def test_contradictory_success_or_other_item_id_is_rejected(self):
        plan = self.plan()
        query, check = self.results(plan)[0]
        invalid = (replace(check, usable_observations=()),
                   replace(check, missing_item_ids=("key-1",)),
                   replace(check, usable_observations=(replace(check.usable_observations[0], item_id="other"),)))
        for value in invalid:
            with self.subTest(value=value), self.assertRaises(SelectionError):
                combine_results(plan, [(query, value)])


if __name__ == "__main__":
    unittest.main()
