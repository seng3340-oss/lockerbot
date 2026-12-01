"""Existing DB services / DetectItems action only; no node, spin or robot driver.

Call from a task-manager worker while a separate ROS executor spins this node.
Empty-space and blocker evidence are internal integration hooks, not fabricated
DetectItems fields. This adapter never infers an empty slot from non-detection.
"""
from dataclasses import asdict
import threading
import time
from types import SimpleNamespace

from .perception import assess_detection
from .ros_adapter import (detect_goal, detection_from_result, _status_from_message,
                          item_result_message)
from .search_input import SearchScan
from .selection import Code, ItemSnapshot, SelectionError


def wait_future(future, timeout):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout):
        # No command is resent. Late responses never change a timed-out decision.
        raise SelectionError(Code.TIMEOUT, "ROS 응답 대기 시간이 지났습니다. 자동 재전송하지 않습니다.")
    return future.result()


class RosWorkflowTransport:
    def __init__(self, node, settings, *, authorize, now, slot_provider, blocker_provider):
        from lockerbot_interfaces.action import DetectItems
        from lockerbot_interfaces.srv import GetItems, RecordItemResult
        from rclpy.action import ActionClient
        from rclpy.callback_groups import ReentrantCallbackGroup

        self.node, self.settings = node, settings
        self.authorize, self.now = authorize, now
        self.slot_provider, self.blocker_provider = slot_provider, blocker_provider
        self.clients = []
        self.action = None
        self.observations, self.slot_cache = {}, {}
        self.group = ReentrantCallbackGroup()
        try:
            self.get = node.create_client(GetItems, settings.get_items_service, callback_group=self.group)
            self.clients.append(self.get)
            self.record = node.create_client(RecordItemResult, settings.record_result_service, callback_group=self.group)
            self.clients.append(self.record)
            # Record-only recovery intentionally creates no perception/arm/gripper client.
            if slot_provider is not None:
                self.action = ActionClient(node, DetectItems, settings.detect_items_action, callback_group=self.group)
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.action is not None:
            self.action.destroy()
            self.action = None
        for client in self.clients:
            self.node.destroy_client(client)
        self.clients.clear()

    def clear_evidence(self):
        self.observations.clear()
        self.slot_cache.clear()

    def _call(self, client, request):
        deadline = time.monotonic() + self.settings.service_timeout_seconds
        if not client.wait_for_service(timeout_sec=self.settings.service_timeout_seconds):
            raise SelectionError(Code.TIMEOUT, "DB ROS 서비스를 찾지 못했습니다.")
        self.authorize()
        response = wait_future(client.call_async(request), max(0., deadline - time.monotonic()))
        status = _status_from_message(response.status)
        if not status.success:
            raise SelectionError(status.code, status.message)
        return response

    def list_items(self, user_id, stored_only=False):
        from lockerbot_interfaces.srv import GetItems
        session = self.authorize()
        if user_id != session.user_id:
            raise SelectionError(Code.OWNERSHIP_ERROR, "인증 사용자 본인의 DB만 조회할 수 있습니다.")
        request = GetItems.Request(user_id=user_id, stored_only=stored_only)
        response = self._call(self.get, request)
        self.authorize()
        items = tuple(ItemSnapshot(
            item.item_id, item.owner_id, item.name, item.kind, item.status,
            item.location or None, item.updated_at, item.last_confirmed_status or None,
            item.last_confirmed_location or None, item.last_confirmed_at or None,
        ) for item in response.items)
        if any(item.owner_id != user_id for item in items):
            raise SelectionError(Code.OWNERSHIP_ERROR, "DB 응답에 다른 사용자의 물품이 섞여 있습니다.")
        return [asdict(item) for item in items]

    def record_item_result(self, **payload):
        from lockerbot_interfaces.srv import RecordItemResult
        if self.authorize().user_id != payload['user_id']:
            raise SelectionError(Code.OWNERSHIP_ERROR, "다른 사용자 결과를 기록할 수 없습니다.")
        request = RecordItemResult.Request()
        request.result = item_result_message(SimpleNamespace(**payload))
        self._call(self.record, request)
        # Public service returns status only. OK acknowledges this exact event;
        # event_id idempotency and payload conflict checks belong to storage.
        return dict(payload)

    def scan(self, query):
        session = self.authorize()
        if query.session_id != session.session_id or self.action is None:
            raise SelectionError(Code.IDENTITY_MISMATCH, "인식 요청 세션 또는 연결 상태가 다릅니다.")
        deadline = time.monotonic() + query.timeout_seconds
        remaining = lambda: max(0., deadline - time.monotonic())
        if not self.action.wait_for_server(timeout_sec=remaining()):
            raise SelectionError(Code.TIMEOUT, "DetectItems 서버를 찾지 못했습니다.")
        self.authorize()
        handle = wait_future(self.action.send_goal_async(detect_goal(query)), remaining())
        if not handle.accepted:
            raise SelectionError(Code.EXECUTION_FAILED, "인식 요청이 거절되었습니다.")
        wrapped = wait_future(handle.get_result_async(), remaining())
        self.authorize()
        if wrapped.status != 4:  # action_msgs/GoalStatus.STATUS_SUCCEEDED
            raise SelectionError(Code.EXECUTION_FAILED, "인식 action이 정상 종료되지 않았습니다.")
        batch = detection_from_result(wrapped.result)
        checked = assess_detection(query, batch, now=self.now())
        if checked.status.code not in (Code.OK, Code.NOT_FOUND):
            raise SelectionError(checked.status.code, checked.status.message)
        for item in batch.items:
            self.observations[(query.location_id, item.item_id)] = item
        candidates = tuple(self.blocker_provider(query, batch))
        for candidate in candidates:
            if candidate.location_id != query.location_id or candidate.target_item_id not in query.target_item_ids:
                raise SelectionError(Code.INVALID_REQUEST, "가림 물품 증거의 요청 위치·대상이 다릅니다.")
            self.observations[(candidate.location_id, candidate.observation.item_id)] = candidate.observation
        return SearchScan(((query, batch),), candidates)

    def slots(self, locations, *, item_id='', preferred_pose=None):
        session = self.authorize()
        slots = tuple(self.slot_provider(session, locations, item_id=item_id, preferred_pose=preferred_pose))
        self.authorize()
        for slot in slots:
            if slot.location_id not in locations:
                raise SelectionError(Code.INVALID_REQUEST, "빈 공간 증거의 위치가 요청과 다릅니다.")
            self.slot_cache[(slot.location_id, slot.place_pose)] = slot
        return slots
