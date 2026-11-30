from dataclasses import replace
import importlib.util
import unittest

from _support import StorageCase
from lockerbot_return_selection import (
    Code, SelectionError, assess_detection, detection_queries, mock_detection,
)
from lockerbot_return_selection import ros_adapter

HAS_ROS_TYPES = importlib.util.find_spec("lockerbot_interfaces") is not None
if HAS_ROS_TYPES:
    from lockerbot_interfaces.action import DetectItems, ExecuteTask
    from lockerbot_interfaces.msg import ItemState, OperationStatus
    from lockerbot_interfaces.srv import GetItems
    from rclpy.serialization import deserialize_message, serialize_message


@unittest.skipUnless(HAS_ROS_TYPES, "ROS 타입 미설치: 일반 로직 테스트에는 ROS가 필요하지 않습니다.")
class RosAdapterTests(StorageCase):
    def setUp(self):
        super().setUp()
        self.add()
        self.add("badge-1", kind="ACCESS_CARD", location="badge-slot:1")

    def goal(self):
        goal = ExecuteTask.Goal()
        goal.session_id, goal.task_id, goal.task_type = "session-1", "task-1", "CHECK_OUT"
        goal.timeout.sec, goal.timeout.nanosec = 12, 345678000
        return goal

    def response(self):
        response = GetItems.Response()
        response.status.success, response.status.code = True, OperationStatus.OK
        response.status.message = "조회 완료"
        for row in self.db.list_items("u1"):
            item = ItemState()
            for field in row:
                setattr(item, field, row[field] if row[field] is not None else "")
            response.items.append(item)
        return response

    def test_all_status_numbers_match_existing_ros_contract(self):
        for code in Code:
            self.assertEqual(int(code), getattr(OperationStatus, code.name))

    def test_goal_request_mapping_preserves_conditions_and_duration(self):
        goal = self.goal()
        goal.include_item_ids = ["key-1"]
        goal.return_access_card = False
        request = ros_adapter.request_from_goal(goal)
        self.assertEqual(("key-1",), request.include_item_ids)
        self.assertAlmostEqual(12.345678, request.timeout_seconds)
        self.assertFalse(request.return_access_card)
        goal.timeout.sec = goal.timeout.nanosec = 0
        with self.assertRaises(SelectionError):
            ros_adapter.request_from_goal(goal)

    def test_get_items_query_requests_unknown_states_too(self):
        request = ros_adapter.get_items_request(self.session.user_id)
        self.assertIsInstance(request, GetItems.Request)
        self.assertEqual("u1", request.user_id)
        self.assertFalse(request.stored_only)

    def test_real_itemstate_response_matches_direct_db_selection(self):
        response = self.response()
        plan = ros_adapter.select_from_get_items_response(
            self.goal(), self.session, response, now=self.now)
        direct = self.plan(task_type="CHECK_OUT", timeout_seconds=12.345678)
        self.assertEqual(direct.targets, plan.targets)
        self.assertEqual(self.db.list_items("u1")[0]["updated_at"], plan.targets[0].updated_at)
        self.assertEqual(self.session.user_id, plan.user_id)

    def test_ros_null_unknown_location_and_last_confirmation_are_preserved(self):
        self.add("unknown", status="UNKNOWN")
        plan = ros_adapter.select_from_get_items_response(
            self.goal(), self.session, self.response(), now=self.now)
        self.assertEqual(("unknown",), plan.blocked_item_ids)
        self.assertEqual(Code.PARTIAL_FAILURE, plan.status.code)

    def test_get_items_error_does_not_become_empty_inventory(self):
        response = GetItems.Response()
        response.status.code = OperationStatus.NOT_FOUND
        response.status.message = "사용자 없음"
        with self.assertRaises(SelectionError) as caught:
            ros_adapter.select_from_get_items_response(self.goal(), self.session, response, now=self.now)
        self.assertEqual(Code.NOT_FOUND, caught.exception.code)
        response.status.success = True
        with self.assertRaises(SelectionError) as caught:
            ros_adapter.select_from_get_items_response(self.goal(), self.session, response, now=self.now)
        self.assertEqual(Code.INVALID_REQUEST, caught.exception.code)

    def test_find_items_goal_and_mock_result_survive_real_cdr_serialization(self):
        query = detection_queries(self.plan())[0]
        goal = ros_adapter.detect_goal(query)
        restored_goal = deserialize_message(serialize_message(goal), DetectItems.Goal)
        self.assertEqual("FIND_ITEMS", restored_goal.mode)
        self.assertEqual(["key-1"], list(restored_goal.target_item_ids))
        self.assertEqual("drawer:1", restored_goal.location_id)
        batch = mock_detection(query, now=self.now)
        result = ros_adapter.mock_result_message(batch)
        restored = deserialize_message(serialize_message(result), DetectItems.Result)
        observed = ros_adapter.detection_from_result(restored)
        self.assertEqual(self.now, observed.items[0].grasp_pose.observed_at)
        self.assertEqual(batch.items[0].valid_until, observed.items[0].valid_until)
        self.assertEqual(batch.items[0].grasp_pose.position, observed.items[0].grasp_pose.position)
        self.assertTrue(assess_detection(query, observed, now=self.now).status.success)

    def test_mock_timeout_survives_ros_conversion(self):
        query = detection_queries(self.plan())[0]
        result = ros_adapter.mock_result_message(mock_detection(query, now=self.now, failure_code=Code.TIMEOUT))
        batch = ros_adapter.detection_from_result(result)
        self.assertEqual(Code.TIMEOUT, assess_detection(query, batch, now=self.now).status.code)

    def test_selection_feedback_never_claims_physical_completion(self):
        feedback = ros_adapter.selection_feedback(self.plan())
        self.assertEqual("RETURN_TARGETS_SELECTED", feedback.stage)
        self.assertEqual(0, feedback.completed_items)
        self.assertEqual(-1.0, feedback.progress)
        self.assertEqual(1, feedback.total_items)
        self.assertIsInstance(feedback, ExecuteTask.Feedback)

    def test_simulated_item_results_match_existing_type_and_preserve_event_payload(self):
        from lockerbot_interfaces.msg import ItemResult
        from lockerbot_return_selection import SimulatedItemResult

        for outcome in ("SUCCESS", "FAILED_UNCHANGED", "UNKNOWN"):
            with self.subTest(outcome=outcome):
                payload = SimulatedItemResult(
                    "sim-return-test", "u1", "key-1", "RETURN", outcome, "tray:1",
                    self.now, "verbatim-snapshot-token", "" if outcome == "SUCCESS" else "임시 실패 사유",
                )
                message = ros_adapter.mock_item_result_message(payload)
                restored = deserialize_message(serialize_message(message), ItemResult)
                self.assertEqual(payload.event_id, restored.event_id)
                self.assertEqual(payload.item_id, restored.item_id)
                self.assertEqual(payload.action, restored.action)
                self.assertEqual(payload.outcome, restored.outcome)
                self.assertEqual(payload.expected_updated_at, restored.expected_updated_at)
                self.assertEqual(payload.reason, restored.reason)
                self.assertEqual(self.now.microsecond * 1000, restored.occurred_at.nanosec)


if __name__ == "__main__":
    unittest.main()
