"""Fixed-layout hardware experiment: taught poses and explicit human evidence.

No CV/STT/LLM server, no automatic detection/placement success, no production DB.
The same MainExecutor / ItemTransferExecutor / Doosan backend performs motion.
Manual path review is an operator review, NOT an IK/collision implementation.
"""
from datetime import datetime, timedelta, timezone
import json
import math
import threading
from uuid import uuid4

from .demo_config import _object, _unique_pairs, _invalid_number
from .item_transfer import ItemTransferExecutor, TransferPolicy, connect_item_executor, context_from_storage
from .main_executor import MainExecutor, MainReport
from .locations import is_card_holder
from .perception import DetectionBatch, Observation, Pose
from .search_input import SearchScan
from .selection import Code, OperationStatus, ReturnRequest, SelectionError, require_text
from .store_planning import PlacementSlot, StoreRequest
from .teaching import TaughtPose, _coordinates


def load_manual_config(path):
    with open(path, encoding='utf-8') as stream:
        config = json.load(stream, object_pairs_hook=_unique_pairs, parse_constant=_invalid_number)
    fields = ('execution_enabled', 'operator_path_review_confirmed', 'user_id', 'session_id',
              'base_frame', 'tcp_frame', 'evidence_valid_seconds', 'task', 'items', 'slots')
    _object(config, 'manual_test', fields, fields)
    for flag in ('execution_enabled', 'operator_path_review_confirmed'):
        if type(config[flag]) is not bool:
            raise ValueError(flag + '는 bool이어야 합니다.')
    require_text(config['session_id'], 'session_id')
    for field in ('user_id', 'base_frame', 'tcp_frame'):
        if config[field] is not None:
            require_text(config[field], field)
    task = config['task']
    fields = ('task_id', 'operation', 'item_ids', 'preferred_levels', 'timeout_seconds')
    _object(task, 'task', fields, fields)
    require_text(task['task_id'], 'task_id')
    if task['operation'] not in ('GO_OUT', 'CHECK_OUT', 'STORE'):
        raise ValueError('외출·퇴근·수납만 시험할 수 있습니다.')
    ids = task['item_ids']
    if not isinstance(ids, list) or not ids or any(not isinstance(i, str) or not i.strip() for i in ids) or len(set(ids)) != len(ids):
        raise ValueError('item_ids에 중복 없는 물품 ID를 입력하세요.')
    if (not isinstance(task['preferred_levels'], dict) or not set(task['preferred_levels']) <= set(ids)
            or any(type(level) is not int or level not in (1, 2) for level in task['preferred_levels'].values())):
        raise ValueError('preferred_levels는 요청 물품의 1·2층 설정이어야 합니다.')
    for value in (config['evidence_valid_seconds'], task['timeout_seconds']):
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= 900:
            raise ValueError('확인 유효 시간·업무 제한 시간은 0초 초과 900초 이하여야 합니다.')
    for group in ('items', 'slots'):
        if not isinstance(config[group], dict) or not config[group]:
            raise ValueError(group + '는 비어 있지 않은 객체여야 합니다.')
        for key, entry in config[group].items():
            require_text(key, group + '.id')
            fields = ('location_id', 'position', 'orientation', 'taught')
            if group == 'items':
                fields += ('name', 'kind', 'status', 'close_command', 'grasp_profile_confirmed')
            _object(entry, group + '.' + key, fields, fields)
            require_text(entry['location_id'], 'location_id')
            if type(entry['taught']) is not bool:
                raise ValueError('taught는 bool이어야 합니다.')
            _coordinates(entry['position'], 3, key + '.position')
            quaternion = _coordinates(entry['orientation'], 4, key + '.orientation')
            if quaternion is not None and not math.isclose(sum(v*v for v in quaternion), 1., abs_tol=1e-5):
                raise ValueError('orientation은 quaternion_xyzw 단위 쿼터니언이어야 합니다.')
            if group == 'items':
                require_text(entry['name'], 'name')
                if entry['kind'] not in ('BELONGING', 'ACCESS_CARD') or entry['status'] not in ('STORED', 'ON_TRAY'):
                    raise ValueError('시험 물품 종류·초기 상태가 잘못되었습니다.')
                if type(entry['grasp_profile_confirmed']) is not bool:
                    raise ValueError('grasp_profile_confirmed는 bool이어야 합니다.')
                command = entry['close_command']
                if command is not None and not (isinstance(command, str) and (command == 'c' or
                        (command.isdecimal() and 0 <= int(command) <= 1100 and str(int(command)) == command))):
                    raise ValueError('close_command는 c 또는 0~1100의 정규 정수 문자열이어야 합니다.')
    if not set(ids) <= set(config['items']):
        raise ValueError('요청 물품은 items에 등록되어 있어야 합니다.')
    return config


def require_manual_ready(config, teaching, connection_policy):
    for field in ('user_id', 'base_frame', 'tcp_frame'):
        require_text(config[field], field)
    if (config['base_frame'], config['tcp_frame']) != (teaching.base_frame, teaching.tcp_frame):
        raise SelectionError(Code.POSE_INVALID, '수동 물품 좌표와 티칭의 base/TCP가 다릅니다.')
    poses = list(teaching.require(tuple(entry.name for entry in teaching.entries)))
    for group in ('items', 'slots'):
        for key, entry in config[group].items():
            if entry['taught'] is not True or entry['position'] is None or entry['orientation'] is None:
                raise SelectionError(Code.STATE_UNKNOWN, '직접 티칭한 좌표가 필요합니다: ' + key)
            locations = teaching.drawer_locations + teaching.station_locations
            if entry['location_id'] not in locations:
                raise SelectionError(Code.INVALID_REQUEST, '티칭에 없는 위치입니다: ' + entry['location_id'])
            if group == 'items':
                if entry['grasp_profile_confirmed'] is not True or entry['close_command'] is None:
                    raise SelectionError(Code.STATE_UNKNOWN, '물품별 파지 조건 확인이 필요합니다: ' + key)
                if entry['kind'] == 'ACCESS_CARD' and (
                        entry['status'] != 'STORED' or not is_card_holder(entry['location_id'])):
                    raise SelectionError(Code.INVALID_REQUEST, '출입증은 별도 카드 홀더에 보관해야 합니다: ' + key)
                if entry['kind'] == 'BELONGING' and (entry['status'] == 'STORED') != (entry['location_id'] in teaching.drawer_locations):
                    raise SelectionError(Code.INVALID_REQUEST, '물품 초기 상태와 위치가 맞지 않습니다: ' + key)
                if entry['status'] == 'ON_TRAY' and not entry['location_id'].startswith('tray:'):
                    raise SelectionError(Code.INVALID_REQUEST, 'ON_TRAY 물품은 트레이에 있어야 합니다.')
            poses.append(TaughtPose(key, teaching.base_frame, teaching.tcp_frame,
                                   tuple(entry['position']), tuple(entry['orientation'])))
    connection_policy.workspace.validate(teaching, poses)


def make_manual_request(config):
    task = config['task']
    if task['operation'] == 'STORE':
        return StoreRequest(config['session_id'], task['task_id'], tuple(task['item_ids']),
                            timeout_seconds=task['timeout_seconds'])
    return ReturnRequest(config['session_id'], task['task_id'], task['operation'],
                         tuple(task['item_ids']), timeout_seconds=task['timeout_seconds'])


class ManualEvidence:
    """Human observations have their actual confirmation time and finite lifetime."""
    def __init__(self, config, confirm, *, audit, now=None):
        self.config, self.confirm, self.audit = config, confirm, audit
        self.now = now or (lambda: datetime.now(timezone.utc))
        self.observations, self.slot_cache = {}, {}
        self.positions = {(entry['location_id'], key): (tuple(entry['position']), tuple(entry['orientation']))
                          for key, entry in config['items'].items()}

    def ask(self, kind, details):
        accepted = self.confirm(kind, details)
        if type(accepted) is not bool:
            raise SelectionError(Code.INVALID_REQUEST, '작업자 확인은 True/False여야 합니다.')
        self.audit(dict(kind=kind, details=details, accepted=accepted, occurred_at=self.now().isoformat()))
        return accepted

    def observation(self, item_id, geometry):
        now = self.now()
        pose = Pose(self.config['base_frame'], now, *geometry)
        return Observation('manual:' + uuid4().hex, item_id, 'operator_confirmed', 1., pose, True,
                           now + timedelta(seconds=self.config['evidence_valid_seconds']))

    def scan(self, query):
        items, missing = [], []
        for item_id in query.target_item_ids:
            geometry = self.positions.get((query.location_id, item_id))
            if geometry is None or not self.ask('ITEM_PRESENT', dict(item_id=item_id,
                    location_id=query.location_id, position=geometry[0], orientation=geometry[1])):
                missing.append(item_id)
                continue
            item = self.observation(item_id, geometry)
            self.observations[(query.location_id, item_id)] = item
            items.append(item)
        code = Code.OK if not missing else Code.PARTIAL_FAILURE if items else Code.NOT_FOUND
        batch = DetectionBatch(OperationStatus(code, '작업자의 고정 배치 확인 결과'), tuple(items), tuple(missing))
        # No guessed occlusion candidates in this fixed-layout experiment.
        return SearchScan(((query, batch),))

    def slots(self, locations, *, item_id='', preferred_pose=None):
        slots = []
        for key, entry in self.config['slots'].items():
            if entry['location_id'] not in locations:
                continue
            geometry = (tuple(entry['position']), tuple(entry['orientation']))
            if preferred_pose is not None and geometry != (preferred_pose.position, preferred_pose.orientation):
                continue
            if not self.ask('SLOT_EMPTY', dict(slot_id=key, location_id=entry['location_id'],
                    item_id=item_id, position=geometry[0], orientation=geometry[1])):
                continue
            now = self.now()
            slot = PlacementSlot(key, entry['location_id'], Pose(self.config['base_frame'], now, *geometry),
                                 True, now + timedelta(seconds=self.config['evidence_valid_seconds']))
            self.slot_cache[(slot.location_id, slot.place_pose)] = slot
            slots.append(slot)
        return tuple(slots)

    def verify_placement(self, step, since, timeout):
        if not self.ask('PLACEMENT_PRESENT', dict(item_id=step.item_id, location_id=step.target_location,
                position=step.place_pose.position, orientation=step.place_pose.orientation,
                after=since.isoformat())):
            return None
        item = self.observation(step.item_id, (step.place_pose.position, step.place_pose.orientation))
        # Only the confirmed physical position is remembered; planned motion is never evidence.
        self.positions = {key: value for key, value in self.positions.items() if key[1] != step.item_id}
        self.positions[(step.target_location, step.item_id)] = (step.place_pose.position, step.place_pose.orientation)
        return item


class ManualWorkflowRuntime:
    """An explicit local test session + owned test DB; no public auth bypass server."""
    def __init__(self, node=None, *, config, teaching=None, connection_policy=None, driver_settings=None,
                 transfer_policy=None, storage=None, session=None, journal=None, confirm=None,
                 audit=None, allow_real_robot=False, record_only=False, card_return_handler=None):
        self.config, self.storage, self.session, self.journal = config, storage, session, journal
        self.item_executor = self.evidence = None
        self.main = MainExecutor()
        self.approved_paths = {}
        self._lock = threading.Lock()
        self._closed = False
        self.record_only = record_only
        if record_only:
            if any(value is None for value in (storage, session, journal)):
                raise SelectionError(Code.STATE_UNKNOWN, '기록 복구용 시험 DB·세션·journal이 필요합니다.')
            self.check_session()
            self.item_executor = ItemTransferExecutor(None, TransferPolicy(), journal=journal,
                                                       record_result=storage.record_item_result)
            self.main = MainExecutor(storage, self.item_executor)
            return
        if config['execution_enabled'] is not True:
            return
        if allow_real_robot is not True or config['operator_path_review_confirmed'] is not True:
            raise SelectionError(Code.STATE_UNKNOWN, '실제 시험 허용과 작업자 경로 검토 설정이 필요합니다.')
        if any(value is None for value in (node, teaching, connection_policy, driver_settings,
                transfer_policy, storage, session, journal)) or not callable(confirm) or not callable(audit):
            raise SelectionError(Code.STATE_UNKNOWN, '실제 시험 설정·시험 DB·세션·기록·작업자 확인 연결이 필요합니다.')
        require_manual_ready(config, teaching, connection_policy)
        self.check_session()
        self.evidence = ManualEvidence(config, confirm, audit=audit)
        self.item_executor = connect_item_executor(node, teaching, connection_policy, driver_settings,
            transfer_policy, journal=journal, resolve_context=self.resolve_context,
            transform_pose=self.transform_pose, validate_path=self.validate_path,
            verify_placement=self.evidence.verify_placement, record_result=storage.record_item_result,
            allow_real_robot=True)
        self.main = MainExecutor(storage, self.item_executor, self.evidence, execution_enabled=True,
                                 card_return_handler=card_return_handler)

    def check_session(self):
        session = self.session
        if (session is None or session.verified is not True or session.user_id != self.config['user_id']
                or session.session_id != self.config['session_id']):
            raise SelectionError(Code.IDENTITY_MISMATCH, '명시적으로 지정한 시험 사용자·세션과 다릅니다.')
        if datetime.now(timezone.utc) >= session.expires_at:
            raise SelectionError(Code.SESSION_EXPIRED, '수동 시험 세션이 만료되었습니다.')

    def resolve_context(self, step):
        self.check_session()
        entry = self.config['items'].get(step.item_id)
        if entry is None:
            raise SelectionError(Code.NOT_FOUND, '시험 설정에 없는 물품입니다.')
        try:
            observation = self.evidence.observations[(step.source_location, step.item_id)]
            slot = self.evidence.slot_cache[(step.target_location, step.place_pose)]
        except KeyError as exc:
            raise SelectionError(Code.STATE_UNKNOWN, '현재 물품·빈 공간의 작업자 확인이 필요합니다.') from exc
        return context_from_storage(self.storage, self.session, step, observation, slot,
            journal=self.journal, open_drawer_locations=self.main.open_drawer_locations,
            close_command=entry['close_command'], grasp_profile_confirmed=entry['grasp_profile_confirmed'],
            now=datetime.now(timezone.utc))

    def transform_pose(self, pose, base, tcp):
        if (pose.frame_id, base, tcp) != (self.config['base_frame'], self.config['base_frame'], self.config['tcp_frame']):
            raise SelectionError(Code.POSE_INVALID, '직접 티칭한 base/TCP 좌표만 허용합니다. 카메라 TF는 사용하지 않습니다.')
        return pose

    def validate_path(self, step, commands):
        self.check_session()
        if step.session_id != self.session.session_id or step.user_id != self.session.user_id:
            return OperationStatus(Code.IDENTITY_MISMATCH, '경로의 시험 사용자·세션이 다릅니다.')
        poses = tuple(command.pose for command in commands if command.pose is not None)
        driver = self.item_executor.driver
        driver.policy.workspace.validate(driver.teaching, poses)
        if any((pose.frame_id, pose.tcp_frame) != (self.config['base_frame'], self.config['tcp_frame']) for pose in poses):
            return OperationStatus(Code.POSE_INVALID, '경로 좌표계가 다릅니다.')
        key = (step.session_id, step.task_id, step.step_id)
        previous = self.approved_paths.get(key)
        commands = tuple(commands)
        if previous is not None:
            if not commands or len(commands) > len(previous) or commands != previous[-len(commands):]:
                return OperationStatus(Code.STALE_STATE, '검토한 경로가 바뀌었습니다.')
        else:
            details = dict(task_id=step.task_id, step_id=step.step_id, operation=step.operation,
                commands=[dict(kind=c.kind, requires_grip=c.requires_grip,
                    position=c.pose.position if c.pose else None,
                    orientation=c.pose.orientation if c.pose else None) for c in commands])
            if not self.evidence.ask('REVIEW_LINEAR_PATH', details):
                return OperationStatus(Code.EXECUTION_FAILED, '작업자가 경로 실행을 거절했습니다. 동작하지 않습니다.')
            self.approved_paths[key] = commands
        return OperationStatus(Code.OK, '작업자가 티칭 펜던트로 현재 자세부터의 직선 경로를 검토했습니다. 자동 IK·충돌 검사는 아닙니다.')

    def execute(self):
        request = make_manual_request(self.config)
        if self._closed or self.item_executor is None or self.record_only:
            return MainReport(OperationStatus(Code.STATE_UNKNOWN, '수동 실물 시험은 기본 비활성입니다.'),
                              request.task_id, self.config['task']['operation'], '', 'BLOCKED')
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '수동 시험 실행 중입니다.')
        try:
            return self.main.execute_full_task(request, self.session,
                preferred_levels=self.config['task']['preferred_levels'])
        finally:
            self._lock.release()

    def retry_records(self):
        if self._closed or self.item_executor is None:
            raise SelectionError(Code.STATE_UNKNOWN, '기록 복구 연결이 없습니다.')
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '수동 시험 실행 중입니다.')
        try:
            self.check_session()
            if any(value['item_result']['user_id'] != self.session.user_id
                   for _, value in self.journal.pending_records()):
                raise SelectionError(Code.OWNERSHIP_ERROR, '다른 시험 사용자 결과를 기록할 수 없습니다.')
            return self.main.retry_records()
        finally:
            self._lock.release()

    def close(self):
        if not self._lock.acquire(blocking=False):
            raise SelectionError(Code.BUSY, '진행 중인 수동 시험을 마친 후 종료하세요.')
        try:
            if not self._closed and self.item_executor is not None and self.item_executor.driver is not None:
                self.item_executor.driver.transport.close()
            self._closed = True
        finally:
            self._lock.release()
