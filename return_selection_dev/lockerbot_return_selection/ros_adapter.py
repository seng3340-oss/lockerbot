"""Adapters for the existing generated ROS types; no node/server is started.

ROS imports are lazy so SQLite tests and the demo work without ROS installed.
Use this from a future task manager after validating its live session registry.
"""

from datetime import datetime, timedelta, timezone

from .perception import DetectionBatch, Observation, Pose
from .selection import (
    Code, ItemSnapshot, OperationStatus, ReturnRequest, SelectionError,
    require_text, select_return_targets, validate_context,
)


def _duration_seconds(value):
    if value.sec < 0 or not 0 <= value.nanosec < 1_000_000_000:
        raise SelectionError(Code.INVALID_REQUEST, "잘못된 ROS Duration입니다.")
    seconds = value.sec + value.nanosec / 1_000_000_000
    if seconds <= 0:
        raise SelectionError(Code.INVALID_REQUEST, "timeout은 양수여야 합니다.")
    return seconds


def request_from_goal(goal):
    return ReturnRequest(goal.session_id, goal.task_id, goal.task_type,
                         tuple(goal.include_item_ids), tuple(goal.exclude_item_ids),
                         goal.return_access_card, _duration_seconds(goal.timeout))


def _status_from_message(message):
    try:
        code = Code(message.code)
    except ValueError as exc:
        raise SelectionError(Code.INVALID_REQUEST, "알 수 없는 ROS 상태 코드입니다.") from exc
    if bool(message.success) != (code == Code.OK) or (code != Code.OK and not message.message.strip()):
        raise SelectionError(Code.INVALID_REQUEST, "ROS 상태의 success/code/message가 모순됩니다.")
    return OperationStatus(code, message.message)


def get_items_request(user_id):
    from lockerbot_interfaces.srv import GetItems

    require_text(user_id, "user_id")
    request = GetItems.Request()
    request.user_id = user_id
    request.stored_only = False
    return request


def select_from_get_items_response(goal, session, response, *, now):
    request = request_from_goal(goal)
    validate_context(request, session, now)
    status = _status_from_message(response.status)
    if not status.success:
        raise SelectionError(status.code, status.message)
    items = tuple(ItemSnapshot(
        item.item_id, item.owner_id, item.name, item.kind, item.status,
        item.location or None, item.updated_at,
        item.last_confirmed_status or None, item.last_confirmed_location or None,
        item.last_confirmed_at or None,
    ) for item in response.items)
    return select_return_targets(request, session, items, now=now)


def _set_status(message, status):
    message.success = status.success
    message.code = int(status.code)
    message.message = status.message


def _datetime_from_time(value):
    if value.sec < 0 or not 0 <= value.nanosec < 1_000_000_000:
        raise SelectionError(Code.INVALID_REQUEST, "잘못된 ROS Time입니다.")
    try:
        return datetime(1970, 1, 1, tzinfo=timezone.utc) + timedelta(
            seconds=value.sec, microseconds=value.nanosec // 1000)
    except OverflowError as exc:
        raise SelectionError(Code.INVALID_REQUEST, "ROS Time 범위를 벗어났습니다.") from exc


def _set_time(message, value):
    delta = value.astimezone(timezone.utc) - datetime(1970, 1, 1, tzinfo=timezone.utc)
    total_us = (delta.days * 86400 + delta.seconds) * 1_000_000 + delta.microseconds
    message.sec, remainder = divmod(total_us, 1_000_000)
    message.nanosec = remainder * 1000


def detect_goal(query):
    from lockerbot_interfaces.action import DetectItems

    if query.mode != "FIND_ITEMS" or not query.target_item_ids:
        raise SelectionError(Code.INVALID_REQUEST, "FIND_ITEMS의 대상 ID가 필요합니다.")
    goal = DetectItems.Goal()
    goal.session_id, goal.task_id = query.session_id, query.task_id
    goal.mode, goal.location_id = query.mode, query.location_id
    goal.target_item_ids = list(query.target_item_ids)
    total_ns = round(query.timeout_seconds * 1_000_000_000)
    goal.timeout.sec, goal.timeout.nanosec = divmod(total_ns, 1_000_000_000)
    _duration_seconds(goal.timeout)
    return goal


def detection_from_result(result):
    status = _status_from_message(result.status)
    items = []
    for item in result.items:
        pose = item.grasp_pose
        p, q = pose.pose.position, pose.pose.orientation
        items.append(Observation(
            item.detection_id, item.item_id, item.label, item.confidence,
            Pose(pose.header.frame_id, _datetime_from_time(pose.header.stamp),
                 (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)),
            item.pose_valid, _datetime_from_time(item.valid_until), item.occluded,
        ))
    return DetectionBatch(status, tuple(items), tuple(result.missing_item_ids))


def mock_result_message(batch):
    """Encode fake observations as DetectItems.Result for local adapter tests.

    No action server or publisher exposes these synthetic coordinates to a robot.
    """
    from lockerbot_interfaces.action import DetectItems
    from lockerbot_interfaces.msg import DetectedItem

    result = DetectItems.Result()
    _set_status(result.status, batch.status)
    result.missing_item_ids = list(batch.missing_item_ids)
    for source in batch.items:
        item = DetectedItem()
        item.detection_id, item.item_id, item.label = source.detection_id, source.item_id, source.label
        item.confidence, item.pose_valid, item.occluded = source.confidence, source.pose_valid, source.occluded
        pose = item.grasp_pose
        pose.header.frame_id = source.grasp_pose.frame_id
        _set_time(pose.header.stamp, source.grasp_pose.observed_at)
        _set_time(item.valid_until, source.valid_until)
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = source.grasp_pose.position
        q.x, q.y, q.z, q.w = source.grasp_pose.orientation
        result.items.append(item)
    return result


def selection_feedback(plan):
    """Only ongoing ExecuteTask.Feedback; selection never makes a final Result."""
    from lockerbot_interfaces.action import ExecuteTask

    feedback = ExecuteTask.Feedback()
    feedback.task_id = plan.request.task_id
    feedback.stage = "RETURN_TARGETS_NEED_REVIEW" if plan.issues else "RETURN_TARGETS_SELECTED"
    feedback.progress = -1.0
    feedback.completed_items = 0
    feedback.total_items = len(plan.targets) + len(plan.blocked_item_ids)
    feedback.message = plan.status.message
    return feedback


def mock_item_result_message(payload):
    """Encode a simulated RETURN payload as the existing ItemResult type.

    This helper neither publishes nor writes records. Simulations stay in the
    executor-owned temporary DB and are identified by their sim-return event IDs.
    """
    from lockerbot_interfaces.msg import ItemResult

    message = ItemResult()
    for field in ("event_id", "user_id", "item_id", "action", "outcome", "target_location",
                  "expected_updated_at", "reason"):
        setattr(message, field, getattr(payload, field))
    _set_time(message.occurred_at, payload.occurred_at)
    return message
