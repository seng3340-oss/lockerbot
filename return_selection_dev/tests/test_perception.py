from dataclasses import replace
from datetime import timedelta
import unittest

from _support import StorageCase
from lockerbot_return_selection import (
    Code, DetectionBatch, OperationStatus, SelectionError, assess_detection,
    detection_queries, mock_detection,
)


class PerceptionTests(StorageCase):
    def setUp(self):
        super().setUp()
        self.add("key-1")
        self.add("key-2")  # Same class label, different individual IDs.
        self.query = detection_queries(self.plan())[0]
        self.batch = mock_detection(self.query, now=self.now)

    def check(self, batch=None, **changes):
        return assess_detection(self.query, batch or self.batch, now=changes.get("now", self.now))

    def test_queries_group_by_location_and_preserve_request_identity(self):
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")
        queries = detection_queries(self.plan(task_type="CHECK_OUT"))
        self.assertEqual(["badge-slot:1", "drawer:1"], [q.location_id for q in queries])
        self.assertEqual(("key-1", "key-2"), queries[1].target_item_ids)
        self.assertEqual("task-1", queries[1].task_id)
        self.assertEqual("session-1", queries[1].session_id)
        self.assertTrue(all(q.mode == "FIND_ITEMS" for q in queries))

    def test_distinct_items_with_same_label_remain_distinct(self):
        check = self.check()
        self.assertTrue(check.status.success)
        self.assertEqual(["key-1", "key-2"], [i.item_id for i in check.usable_observations])
        self.assertEqual(1, len({i.label for i in check.usable_observations}))

    def test_missing_item_preserves_found_observations(self):
        check = self.check(mock_detection(self.query, now=self.now, missing_item_ids=("key-2",)))
        self.assertEqual(Code.PARTIAL_FAILURE, check.status.code)
        self.assertEqual(("key-2",), check.missing_item_ids)
        self.assertEqual(["key-1"], [i.item_id for i in check.usable_observations])

    def test_empty_find_result_is_not_success_or_empty_inventory(self):
        check = self.check(mock_detection(self.query, now=self.now,
                                          missing_item_ids=self.query.target_item_ids))
        self.assertEqual(Code.NOT_FOUND, check.status.code)
        self.assertEqual(self.query.target_item_ids, check.missing_item_ids)

    def test_timeout_is_preserved_and_never_used_as_no_items(self):
        check = self.check(mock_detection(self.query, now=self.now, failure_code=Code.TIMEOUT))
        self.assertEqual(Code.TIMEOUT, check.status.code)
        self.assertEqual(self.query.target_item_ids, check.missing_item_ids)
        self.assertEqual((), check.usable_observations)

    def test_expired_observation_is_unusable(self):
        check = self.check(now=self.now + timedelta(seconds=5))
        self.assertEqual(Code.POSE_INVALID, check.status.code)
        self.assertEqual((), check.usable_observations)

    def test_invalid_pose_occlusion_and_bad_numbers_block_only_affected_item(self):
        item = self.batch.items[0]
        bad_items = (
            replace(item, pose_valid=False), replace(item, occluded=True),
            replace(item, confidence=2.0), replace(item, confidence=float("nan")),
            replace(item, grasp_pose=replace(item.grasp_pose, frame_id="")),
            replace(item, grasp_pose=replace(item.grasp_pose, position=(float("inf"), 0, 0))),
            replace(item, grasp_pose=replace(item.grasp_pose, orientation=(0, 0, 0, 0))),
            replace(item, grasp_pose=replace(item.grasp_pose, observed_at=self.now + timedelta(seconds=1))),
        )
        for bad in bad_items:
            with self.subTest(bad=bad):
                check = self.check(replace(self.batch, items=(bad, self.batch.items[1])))
                self.assertEqual(Code.PARTIAL_FAILURE, check.status.code)
                self.assertEqual(["key-2"], [i.item_id for i in check.usable_observations])
                self.assertEqual("key-1", check.issues[0].item_id)

    def test_label_without_item_id_is_not_guessed(self):
        item = replace(self.batch.items[0], item_id="", label="key-1")
        batch = DetectionBatch(OperationStatus(Code.PARTIAL_FAILURE, "연결되지 않은 관측"),
                               (item, self.batch.items[1]), ("key-1",))
        check = self.check(batch)
        self.assertEqual(("key-1",), check.missing_item_ids)
        self.assertEqual(["key-2"], [i.item_id for i in check.usable_observations])

    def test_foreign_conflicting_and_duplicate_observations_are_rejected(self):
        item = self.batch.items[0]
        batches = (
            replace(self.batch, items=(replace(item, item_id="foreign"), self.batch.items[1])),
            replace(self.batch, items=(item, replace(item, detection_id="another-detection"))),
            replace(self.batch, items=(item, item)),
            replace(self.batch, missing_item_ids=("foreign",)),
            replace(self.batch, missing_item_ids=("key-1",)),
            replace(self.batch, items=(), missing_item_ids=self.query.target_item_ids),
        )
        for batch in batches:
            with self.subTest(batch=batch), self.assertRaises(SelectionError):
                self.check(batch)

    def test_empty_find_query_is_rejected(self):
        empty = replace(self.query, target_item_ids=())
        with self.assertRaises(SelectionError):
            mock_detection(empty, now=self.now)
        with self.assertRaises(SelectionError):
            assess_detection(empty, self.batch, now=self.now)

    def test_partial_upstream_failure_is_not_upgraded_to_success(self):
        batch = replace(self.batch, status=OperationStatus(Code.PARTIAL_FAILURE, "추가 확인 필요"))
        self.assertEqual(Code.PARTIAL_FAILURE, self.check(batch).status.code)

    def test_partial_result_can_report_associated_but_invalid_poses(self):
        invalid = replace(self.batch.items[0], pose_valid=False)
        batch = replace(self.batch, items=(invalid, self.batch.items[1]),
                        status=OperationStatus(Code.PARTIAL_FAILURE, "일부 자세 불명"))
        self.assertEqual(Code.PARTIAL_FAILURE, self.check(batch).status.code)

    def test_mock_queries_and_checks_do_not_write_any_results(self):
        before = self.db_path.read_bytes()
        self.check()
        self.assertEqual(before, self.db_path.read_bytes())
        self.assertEqual([], self.db.attendance_history("u1"))
        self.assertTrue(all(not self.db.item_history(i) for i in ("key-1", "key-2")))


if __name__ == "__main__":
    unittest.main()
