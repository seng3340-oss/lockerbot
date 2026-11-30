"""One guarded live assembly for MainExecutor and the existing RG2 executor.

Importing/constructing the default runtime creates no ROS client. No ROS init,
spin, manufacturer node, Modbus socket or operating DB is created here.
"""
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import threading

from .item_transfer import ItemTransferExecutor, TransferPolicy, connect_item_executor, context_from_storage
from .main_executor import MainExecutor, MainReport
from .perception import DetectionQuery
from .selection import AuthenticatedSession, Code, ItemSnapshot, OperationStatus, SelectionError, require_time


@dataclass(frozen=True)
class LiveWorkflowSettings:
    execution_enabled: bool = False
    get_items_service: str = '/lockerbot/storage/get_items'
    record_result_service: str = '/lockerbot/storage/record_item_result'
    detect_items_action: str = '/lockerbot/detect_items'
    service_timeout_seconds: float = 3.

    def validate(self):
        if type(self.execution_enabled) is not bool:
            raise ValueError('execution_enabled는 bool이어야 합니다.')
        for name in (self.get_items_service, self.record_result_service, self.detect_items_action):
            if not isinstance(name, str) or not name.startswith('/') or any(c.isspace() for c in name):
                raise ValueError('ROS 연결 이름은 공백 없는 절대 이름이어야 합니다.')
        timeout = self.service_timeout_seconds
        if type(timeout) not in (float, int) or not math.isfinite(timeout) or not 0 < timeout <= 30:
            raise ValueError('서비스 대기 시간은 0초 초과 30초 이하여야 합니다.')


def load_live_workflow_settings(path):
    with open(path, encoding='utf-8') as stream:
        settings = LiveWorkflowSettings(**json.load(stream))
    settings.validate()
    return settings


class LiveWorkflowRuntime:
    """Task manager calls execute_full_task; it never bypasses the main flow.

    session_provider reads the task manager's trusted live session registry.
    slot_provider / blocker_provider supply measured, fresh internal evidence.
    grasp_profile(item) returns (close_command, confirmed), never a guessed width.
    Real TF and full-path verification remain mandatory injected robot adapters.
    """
    def __init__(self, node=None, *, settings=LiveWorkflowSettings(), teaching=None,
                 connection_policy=None, driver_settings=None, transfer_policy=None,
                 journal=None, session_provider=None, slot_provider=None,
                 blocker_provider=None, grasp_profile=None, transform_pose=None,
                 validate_path=None, allow_real_robot=False, record_only=False,
                 card_return_handler=None):
        settings.validate()
        if type(record_only) is not bool:
            raise ValueError('record_only는 bool이어야 합니다.')
        self.settings, self.journal = settings, journal
        self.session_provider, self.grasp_profile = session_provider, grasp_profile
        self.now = lambda: datetime.now(timezone.utc)
        self._lock = threading.Lock()
        self._session = None
        self._closed = False
        self.transport = self.item_executor = None
        self.main = MainExecutor()
        self.record_only = record_only
        if not settings.execution_enabled and not record_only:
            return
        if node is None or journal is None or not callable(session_provider):
            raise SelectionError(Code.STATE_UNKNOWN, 'ROS 노드·영속 기록·인증 세션 연결이 필요합니다.')
        if not record_only:
            if allow_real_robot is not True:
                raise SelectionError(Code.STATE_UNKNOWN, '실제 연결 허용이 없어 ROS 연결을 차단합니다.')
            if not all(callable(hook) for hook in (slot_provider, blocker_provider, grasp_profile,
                                                   transform_pose, validate_path)):
                raise SelectionError(Code.STATE_UNKNOWN, '빈 공간·가림 증거·파지 조건·TF·경로 검사 연결이 필요합니다.')
            if any(value is None for value in (teaching, connection_policy, driver_settings, transfer_policy)):
                raise SelectionError(Code.STATE_UNKNOWN, '티칭·로봇·그리퍼·소지품 설정이 필요합니다.')
            transfer_policy.require_ready()
            driver_settings.require_ready(teaching, connection_policy, gripper=True)
            poses = teaching.require(tuple(entry.name for entry in teaching.entries))
            connection_policy.workspace.validate(teaching, poses)
            if driver_settings.feedback_source != 'onrobot':
                raise SelectionError(Code.STATE_UNKNOWN, '기존 OnRobot 서비스와 상태 피드백 방식으로 연결해야 합니다.')
            if journal.blockers():
                raise SelectionError(Code.STATE_UNKNOWN, '미저장·미확정 결과를 record_only로 먼저 확인하세요.')

        from .ros_workflow_transport import RosWorkflowTransport
        try:
            self.transport = RosWorkflowTransport(node, settings, authorize=self._authorize, now=self.now,
                slot_provider=None if record_only else slot_provider, blocker_provider=blocker_provider)
            if record_only:
                self.item_executor = ItemTransferExecutor(None, TransferPolicy(), journal=journal,
                    record_result=self.transport.record_item_result)
            else:
                def checked_path(step, commands):
                    session = self._authorize()
                    if step.session_id != session.session_id or step.user_id != session.user_id:
                        raise SelectionError(Code.IDENTITY_MISMATCH, '경로 요청 사용자·세션이 다릅니다.')
                    return validate_path(step, commands)

                self.item_executor = connect_item_executor(node, teaching, connection_policy,
                    driver_settings, transfer_policy, journal=journal, resolve_context=self._resolve_context,
                    transform_pose=transform_pose, validate_path=checked_path,
                    verify_placement=self._verify_placement, record_result=self.transport.record_item_result,
                    allow_real_robot=True)
            self.main = MainExecutor(self.transport, self.item_executor, self.transport,
                                     execution_enabled=not record_only, card_return_handler=card_return_handler)
        except BaseException:
            self.close()
            raise

    def _authorize(self):
        expected = self._session
        if expected is None:
            raise SelectionError(Code.NOT_RECOGNIZED, '진행 중인 인증 업무가 없습니다.')
        session = self.session_provider(expected.session_id)
        self._validate_session(session, expected.session_id)
        if session.user_id != expected.user_id:
            raise SelectionError(Code.IDENTITY_MISMATCH, '진행 중 인증 사용자가 바뀌었습니다.')
        return session

    def _validate_session(self, session, session_id):
        if not isinstance(session, AuthenticatedSession) or session.verified is not True:
            raise SelectionError(Code.NOT_RECOGNIZED, '현재 유효한 인증 세션이 필요합니다.')
        if session.session_id != session_id or not session.user_id:
            raise SelectionError(Code.IDENTITY_MISMATCH, '요청한 인증 세션과 다릅니다.')
        require_time(session.expires_at, 'session.expires_at')
        if session.expires_at <= self.now():
            raise SelectionError(Code.SESSION_EXPIRED, '인증 세션이 만료되었습니다.')

    def execute_full_task(self, request, *, preferred_levels=None):
        if self._closed:
            raise SelectionError(Code.STATE_UNKNOWN, '종료한 연결부입니다.')
        if not self.settings.execution_enabled or self.record_only:
            return MainReport(OperationStatus(Code.STATE_UNKNOWN, '전체 로봇 실행이 비활성 또는 기록 복구 전용입니다.'),
                getattr(request, 'task_id', ''), getattr(request, 'task_type', 'STORE'), '', 'BLOCKED')
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '다른 전체 업무·기록 복구가 진행 중입니다.')
        try:
            session = self.session_provider(request.session_id)
            self._validate_session(session, request.session_id)
            self._session = session
            self.transport.clear_evidence()
            return self.main.execute_full_task(request, session, preferred_levels=preferred_levels)
        finally:
            self._session = None
            self._lock.release()

    def _resolve_context(self, step):
        session = self._authorize()
        try:
            observation = self.transport.observations[(step.source_location, step.item_id)]
            slot = self.transport.slot_cache[(step.target_location, step.place_pose)]
        except KeyError as exc:
            raise SelectionError(Code.STATE_UNKNOWN, '이번 업무의 동일한 인식·빈 공간 증거가 없습니다.') from exc
        items = self.transport.list_items(session.user_id)
        item = next((item for item in items if item['item_id'] == step.item_id), None)
        if item is None:
            raise SelectionError(Code.NOT_FOUND, '등록된 물품을 찾지 못했습니다.')
        command, confirmed = self.grasp_profile(ItemSnapshot.from_record(item))
        return context_from_storage(self.transport, session, step, observation, slot, journal=self.journal,
            open_drawer_locations=self.main.open_drawer_locations, close_command=command,
            grasp_profile_confirmed=confirmed, now=self.now())

    def _verify_placement(self, step, since, timeout):
        query = DetectionQuery(step.session_id, step.task_id, step.target_location, (step.item_id,), timeout)
        batch = self.transport.scan(query).detections[0][1]
        return next((item for item in batch.items if item.item_id == step.item_id
                     and item.grasp_pose.observed_at >= since), None)

    def retry_records(self, session_id):
        """Only exact saved payloads; usable on a new record_only runtime after restart."""
        if self._closed or self.transport is None:
            raise SelectionError(Code.STATE_UNKNOWN, '기록 복구 연결이 비활성 상태입니다.')
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '다른 업무가 진행 중입니다.')
        try:
            session = self.session_provider(session_id)
            self._validate_session(session, session_id)
            self._session = session
            if any(value['item_result']['user_id'] != session.user_id
                   for _, value in self.journal.pending_records()):
                raise SelectionError(Code.OWNERSHIP_ERROR, '다른 사용자의 미저장 결과는 해당 인증 후 복구하세요.')
            return self.main.retry_records()
        finally:
            self._session = None
            self._lock.release()

    def close(self):
        """Caller drains ROS callbacks first; node/context/journal stay caller-owned."""
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '전체 업무가 끝난 후 연결부를 종료하세요.')
        try:
            if self._closed:
                return
            if self.item_executor is not None and self.item_executor.driver is not None:
                self.item_executor.driver.transport.close()
            if self.transport is not None:
                self.transport.close()
            self._closed = True
        finally:
            self._lock.release()
