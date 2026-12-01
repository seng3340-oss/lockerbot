"""Guarded STORE/RETURN/TEMP_MOVE/RESTORE using the existing M0609/RG2 backend.

No node, client, DB connection or motion is created at import. Perception,
authentication, live DB snapshots, TF, path checks and placement confirmation
are supplied by the integrating task manager. Unknown outcomes never auto retry.
"""

from dataclasses import asdict, dataclass
from collections.abc import Mapping
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sqlite3
import threading

from .demo_config import _object, _unique_pairs, _invalid_number
from .doosan_driver import DriverCommand, doosan_posx, rotation_from_quaternion
from .exception_manager import Action, Context
from .locations import is_card_holder
from .perception import Observation, Pose, _pose_problem
from .robot_connection import ConnectionReport, GuardedRobotConnection
from .selection import Code, OperationStatus, SelectionError, require_text, require_time
from .teaching import TaughtPose, _coordinates


OPERATIONS = ("STORE_ITEM", "RETURN_ITEM", "TEMP_MOVE_ITEM", "RESTORE_ITEM")


class SafetyFault(SelectionError):
    """실행 시점 물리 상태 불확실 → STEP 6-3 안전예외 ID로 분류한다.

    기존 SelectionError 계약(코드·메시지)은 그대로 유지하고, 실행기 catch에서만
    ExceptionManager/SafetyStop으로 연결한다. 계획 단계 오류는 이 예외를 쓰지 않는다.
    """

    def __init__(self, exception_id, message, code=Code.STATE_UNKNOWN):
        self.exception_id = exception_id
        super().__init__(code, message)


@dataclass(frozen=True)
class TransferPolicy:
    execution_enabled: bool = False
    clearance_m: float | None = None
    max_vertical_tilt_degrees: float | None = None
    placement_tolerance_m: float | None = None

    def require_ready(self):
        if self.execution_enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "소지품 실행은 기본 비활성 상태입니다.")
        for value in (self.clearance_m, self.max_vertical_tilt_degrees, self.placement_tolerance_m):
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise SelectionError(Code.STATE_UNKNOWN, "실측 접근 높이·수직 파지 허용 각도·적치 허용 오차가 필요합니다.")
        if self.max_vertical_tilt_degrees > 90:
            raise SelectionError(Code.INVALID_REQUEST, "수직 파지 허용 각도는 90도 이하여야 합니다.")


def load_transfer_policy(path):
    data = json.loads(Path(path).read_text(), object_pairs_hook=_unique_pairs, parse_constant=_invalid_number)
    fields = ("schema_version", "execution_enabled", "clearance_m", "max_vertical_tilt_degrees", "placement_tolerance_m")
    _object(data, "item_transfer", fields, fields)
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("item_transfer.schema_version은 1이어야 합니다.")
    if type(data["execution_enabled"]) is not bool:
        raise ValueError("item_transfer.execution_enabled는 bool이어야 합니다.")
    for field in fields[2:]:
        value = data[field]
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0):
            raise ValueError(f"{field}: 양수인 유한한 숫자가 필요합니다.")
    if data["max_vertical_tilt_degrees"] is not None and data["max_vertical_tilt_degrees"] > 90:
        raise ValueError("max_vertical_tilt_degrees는 90 이하여야 합니다.")
    return TransferPolicy(*(data[field] for field in fields[1:]))


@dataclass(frozen=True)
class TransferContext:
    session: object                 # AuthenticatedSession from the live session registry.
    item: object                    # Exact current ItemSnapshot from the DB.
    observation: Observation        # Associated individual item, never class label alone.
    source_location: str            # Physical position (may differ during a TEMP move).
    slot: object                    # PlacementSlot with CURRENT empty-space evidence.
    open_drawer_locations: tuple[str, ...]
    close_command: str              # Validated grasp width for this item, not the handle width.
    grasp_profile_confirmed: bool = False


@dataclass(frozen=True)
class TransferStep:
    session_id: str
    task_id: str
    step_id: str
    operation: str
    user_id: str
    item_id: str
    source_location: str
    target_location: str
    result_event_id: str
    expected_updated_at: str
    timeout_seconds: float
    pick_pose: Pose
    place_pose: Pose
    observation_valid_until: datetime


@dataclass(frozen=True)
class ItemTransferResult:
    event_id: str
    user_id: str
    item_id: str
    action: str
    outcome: str
    target_location: str
    occurred_at: datetime
    expected_updated_at: str
    reason: str


@dataclass(frozen=True)
class TransferReport:
    status: OperationStatus
    started: bool = False
    outcome: str | None = None
    item_result: ItemTransferResult | None = None
    record_status: OperationStatus | None = None
    replayed: bool = False


def context_from_storage(storage, session, step, observation, slot, *, journal,
                         open_drawer_locations, close_command, grasp_profile_confirmed, now):
    """Read the existing DB API after authentication; apply our temporary overlay.

    The caller obtains observation/slot from the current source/destination query,
    not from DB coordinates. No business DB changes or ROS node calls occur here.
    """
    require_time(now, "now")
    require_time(session.expires_at, "session.expires_at")
    if session.verified is not True:
        raise SelectionError(Code.NOT_RECOGNIZED, "사용자 인증이 필요합니다.")
    if session.session_id != step.session_id or session.user_id != step.user_id:
        raise SelectionError(Code.IDENTITY_MISMATCH, "인증 사용자·세션이 다릅니다.")
    if now >= session.expires_at:
        raise SelectionError(Code.SESSION_EXPIRED, "인증 세션이 만료되었습니다.")
    from .selection import ItemSnapshot
    row = next((row for row in storage.list_items(session.user_id, stored_only=False)
                if row["item_id"] == step.item_id), None)
    if row is None:
        raise SelectionError(Code.NOT_FOUND, "본인에게 등록된 물품을 확인하지 못했습니다.")
    temporary = journal.temporary(step.item_id)
    source = row["location"] if temporary is None else temporary["current_location"]
    return TransferContext(session, ItemSnapshot.from_record(row), observation, source, slot,
                           tuple(open_drawer_locations), close_command, grasp_profile_confirmed)


def _pose_from_message(message):
    from .ros_adapter import _datetime_from_time
    p, q = message.pose.position, message.pose.orientation
    return Pose(message.header.frame_id, _datetime_from_time(message.header.stamp),
                (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def transfer_step_from_goal(goal):
    from .ros_adapter import _datetime_from_time, _duration_seconds
    return TransferStep(*(getattr(goal, field) for field in (
        "session_id", "task_id", "step_id", "operation", "user_id", "item_id", "source_location",
        "target_location", "result_event_id", "expected_updated_at")), _duration_seconds(goal.timeout),
        _pose_from_message(goal.pick_pose), _pose_from_message(goal.place_pose),
        _datetime_from_time(goal.observation_valid_until))


def _encoded(value):
    return json.loads(json.dumps(asdict(value), default=lambda x: x.isoformat(), allow_nan=False))


def _same_geometry(first, second):
    return (first.frame_id == second.frame_id and tuple(first.position) == tuple(second.position)
            and (tuple(first.orientation) == tuple(second.orientation)
                 or tuple(first.orientation) == tuple(-v for v in second.orientation)))


class ItemTransferExecutor:
    """One serialized physical transfer; source DB records are an injected sink.

    resolve_context(step) must re-read the authenticated session, DB version,
    physical overlay and perception evidence without causing robot motion.
    transform_pose(pose, base_frame, tcp_frame) must perform real timestamped TF
    and camera/grasp-to-TCP conversion; identity is accepted only for base poses.
    verify_placement(step, since, timeout) returns a fresh associated Observation
    from the DESTINATION, after release; a grip-open ack is not item delivery.
    """

    def __init__(self, driver, policy, *, journal=None, resolve_context=None,
                 transform_pose=None, validate_path=None, verify_placement=None,
                 record_result=None, wall_clock=None):
        self.driver, self.policy, self.journal = driver, policy, journal
        self.resolve_context, self.transform_pose = resolve_context, transform_pose
        self.validate_path, self.verify_placement = validate_path, verify_placement
        self.record_result = record_result
        self.now = wall_clock or (lambda: datetime.now(timezone.utc))
        self._lock = threading.Lock()
        self._faulted = False
        # A record-only recovery instance deliberately has no robot transport.
        self._static = (GuardedRobotConnection(driver.teaching, driver.policy, backend=driver, clock=driver.clock)
                        if driver is not None else None)

    def _context(self, step):
        now = self.now()
        require_time(now, "now")
        context = self.resolve_context(step)
        if not isinstance(context, TransferContext):
            raise SelectionError(Code.STATE_UNKNOWN, "최신 물품 실행 문맥이 필요합니다.")
        session, item, observation, slot = context.session, context.item, context.observation, context.slot
        require_time(session.expires_at, "session.expires_at")
        if session.verified is not True:
            raise SelectionError(Code.NOT_RECOGNIZED, "사용자 인증이 필요합니다.")
        if session.session_id != step.session_id or session.user_id != step.user_id:
            raise SelectionError(Code.IDENTITY_MISMATCH, "인증 사용자·세션이 다릅니다.")
        if now >= session.expires_at:
            raise SelectionError(Code.SESSION_EXPIRED, "인증 세션이 만료되었습니다.")
        if item.item_id != step.item_id or item.owner_id != step.user_id:
            raise SelectionError(Code.OWNERSHIP_ERROR, "본인에게 등록된 물품만 이동할 수 있습니다.")
        if item.kind not in ("BELONGING", "ACCESS_CARD"):
            raise SelectionError(Code.INVALID_REQUEST, "지원하지 않는 물품 종류입니다.")
        if item.updated_at != step.expected_updated_at:
            raise SelectionError(Code.STALE_STATE, "물품 상태가 바뀌었습니다. 새 계획이 필요합니다.")
        if observation.item_id != step.item_id or not observation.detection_id:
            raise SelectionError(Code.IDENTITY_MISMATCH, "개별 물품 ID와 인식 결과가 일치하지 않습니다.")
        problem = _pose_problem(observation, now)
        if problem:
            raise SelectionError(Code.POSE_INVALID, problem)
        require_time(step.observation_valid_until, "observation_valid_until")
        if (not observation.grasp_pose == step.pick_pose or now >= step.observation_valid_until
                or step.observation_valid_until > observation.valid_until):
            raise SelectionError(Code.POSE_INVALID, "요청 집기 자세·유효 기간이 최신 인식과 다릅니다.")
        updated_at = datetime.fromisoformat(item.updated_at)
        require_time(updated_at, "updated_at")
        if observation.grasp_pose.observed_at < updated_at:
            raise SelectionError(Code.STALE_STATE, "DB 갱신 이후의 새 인식이 필요합니다.")
        if (context.source_location != step.source_location or slot.location_id != step.target_location
                or slot.verified_empty is not True or not slot.place_pose == step.place_pose
                or step.observation_valid_until > slot.valid_until):
            raise SelectionError(Code.STATE_UNKNOWN, "현재 출발 위치·목적지 빈 공간 확인이 필요합니다.")
        slot_observation = Observation("slot:" + slot.slot_id, step.item_id, "placement", 1.,
                                       slot.place_pose, True, slot.valid_until)
        problem = _pose_problem(slot_observation, now)
        if problem:
            raise SelectionError(Code.POSE_INVALID, problem)
        temporary = self.journal.temporary(step.item_id)
        if temporary is not None:
            if (temporary["user_id"] != step.user_id or temporary["current_location"] != step.source_location
                    or temporary["expected_updated_at"] != item.updated_at
                    or item.location != temporary["origin_location"]):
                raise SelectionError(Code.STATE_UNKNOWN, "임시 이동 이력과 현재 물품 상태가 다릅니다.")
        elif item.location != step.source_location:
            raise SelectionError(Code.STATE_UNKNOWN, "DB와 현재 출발 위치가 다릅니다.")
        drawers = self.driver.teaching.drawer_locations
        stations = self.driver.teaching.station_locations
        is_drawer = lambda value: value in drawers
        is_station = lambda value, kind: value in stations and value.startswith(kind + ":")
        if step.operation == "STORE_ITEM":
            valid = (temporary is None and item.kind == "BELONGING" and item.status == "ON_TRAY"
                     and is_station(step.source_location, "tray") and is_drawer(step.target_location))
        elif step.operation == "RETURN_ITEM":
            source_valid = (temporary is None and is_card_holder(step.source_location)
                            and step.source_location in stations) if item.kind == "ACCESS_CARD" else (
                                is_drawer(step.source_location) or temporary is not None)
            valid = (item.status == "STORED" and is_station(step.target_location, "tray")
                     and source_valid)
        elif step.operation == "TEMP_MOVE_ITEM":
            valid = (item.kind == "BELONGING" and temporary is None and item.status == "STORED" and is_drawer(step.source_location)
                     and is_station(step.target_location, "buffer"))
        else:
            valid = (item.kind == "BELONGING" and temporary is not None and item.status == "STORED"
                     and step.target_location == temporary["origin_location"])
        if not valid:
            raise SelectionError(Code.INVALID_REQUEST, "물품 상태와 이동 종류·위치가 맞지 않습니다.")
        for location in (step.source_location, step.target_location):
            if is_drawer(location) and location not in context.open_drawer_locations:
                raise SelectionError(Code.STATE_UNKNOWN, "해당 층 서랍의 개방 확인이 필요합니다.")
        command = context.close_command
        if (context.grasp_profile_confirmed is not True or not isinstance(command, str)
                or not (command == "c" or (command.isdecimal() and 0 <= int(command) <= 1100
                                          and str(int(command)) == command))):
            raise SelectionError(Code.STATE_UNKNOWN, "물품별 RG2 파지 폭·파지 조건 확인이 필요합니다.")
        return context

    def _base_pose(self, pose, name):
        driver = self.driver
        transformed = self.transform_pose(pose, driver.base_frame, driver.tcp_frame)
        if (not isinstance(transformed, Pose) or transformed.frame_id != driver.base_frame
                or transformed.observed_at != pose.observed_at):
            raise SelectionError(Code.POSE_INVALID, "관측 시각을 유지한 실제 기준 좌표계·TCP 변환이 필요합니다.")
        result = TaughtPose(name, driver.base_frame, driver.tcp_frame,
                           _coordinates(list(transformed.position), 3, name),
                           _coordinates(list(transformed.orientation), 4, name))
        tilt = math.degrees(math.acos(max(-1., min(1., -rotation_from_quaternion(result.orientation)[2][2]))))
        if tilt > self.policy.max_vertical_tilt_degrees:
            raise SelectionError(Code.POSE_INVALID, "물품 집기·놓기 자세가 확인된 수직 파지 범위를 벗어났습니다.")
        return result

    def _prepare(self, step):
        self.policy.require_ready()
        driver = self.driver
        driver.require_ready(gripper=True)
        for name in ("session_id", "task_id", "step_id", "operation", "user_id", "item_id",
                     "source_location", "target_location", "expected_updated_at"):
            require_text(getattr(step, name), name)
        if step.operation not in OPERATIONS or step.source_location == step.target_location:
            raise SelectionError(Code.INVALID_REQUEST, "서로 다른 위치의 소지품 이동 요청이 필요합니다.")
        if type(step.timeout_seconds) not in (int, float) or not math.isfinite(step.timeout_seconds) or step.timeout_seconds <= 0:
            raise SelectionError(Code.INVALID_REQUEST, "유한한 양수 timeout이 필요합니다.")
        if step.operation in ("STORE_ITEM", "RETURN_ITEM"):
            require_text(step.result_event_id, "result_event_id")
        elif step.result_event_id:
            raise SelectionError(Code.INVALID_REQUEST, "임시 이동·복원에는 최종 DB 이벤트 ID를 넣지 마세요.")
        if self.journal is None or not all(callable(callback) for callback in (
                self.resolve_context, self.transform_pose, self.validate_path, self.verify_placement)):
            raise SelectionError(Code.STATE_UNKNOWN, "영속 실행 기록·인증/DB/인식·TF·경로·적치 확인 연결이 필요합니다.")
        context = self._context(step)
        driver.validate_gripper_target(context.close_command)
        pick, place = self._base_pose(step.pick_pose, "item_pick"), self._base_pose(step.place_pose, "item_place")
        temporary = self.journal.temporary(step.item_id)
        if step.operation == "RESTORE_ITEM":
            original = temporary["origin_pose"]
            if not _same_geometry(place, TaughtPose("original", original["frame_id"], driver.tcp_frame,
                                                 tuple(original["position"]), tuple(original["orientation"]))):
                raise SelectionError(Code.POSE_INVALID, "복원은 임시 이동 전에 보존한 원래 자세로만 가능합니다.")
        if math.dist(pick.position, place.position) <= driver.settings.position_tolerance_m:
            raise SelectionError(Code.POSE_INVALID, "출발·목적지 좌표를 구분해야 합니다.")
        def above(pose, suffix):
            return TaughtPose(pose.name + suffix, pose.frame_id, pose.tcp_frame,
                             (*pose.position[:2], pose.position[2] + self.policy.clearance_m), pose.orientation)
        approach, departure = above(pick, "_approach"), above(place, "_approach")
        commands = (DriverCommand("GRIPPER_OPEN"), DriverCommand("MOVE_LINE", approach),
                    DriverCommand("MOVE_LINE", pick), DriverCommand("GRIPPER_CLOSE"),
                    DriverCommand("MOVE_LINE", approach, True), DriverCommand("MOVE_LINE", departure, True),
                    DriverCommand("MOVE_LINE", place, True), DriverCommand("GRIPPER_OPEN"),
                    DriverCommand("MOVE_LINE", departure), DriverCommand("VERIFY_PLACEMENT"))
        poses = tuple(c.pose for c in commands if c.pose is not None)
        driver.policy.workspace.validate(driver.teaching, poses)
        for pose in poses:
            doosan_posx(pose)
        return context, pick, commands

    def _path(self, step, commands, deadline):
        checked = self.validate_path(step, commands)
        self.driver._remaining(deadline)
        if not isinstance(checked, OperationStatus) or not checked.success:
            raise SelectionError(checked.code if isinstance(checked, OperationStatus) else Code.STATE_UNKNOWN,
                                 "소지품 TF·직선 이동 경로·충돌·현재 상태 검사에 실패했습니다.")

    def _report(self, value, *, replayed=False):
        result = value["item_result"]
        if result is not None:
            result = ItemTransferResult(**{**result, "occurred_at": datetime.fromisoformat(result["occurred_at"])})
        record_status = None
        status = OperationStatus(Code(value["code"]), value["message"])
        if result is not None:
            record_status = OperationStatus(Code.OK if value["recorded"] else Code.STORAGE_ERROR,
                                            "기록 완료" if value["recorded"] else "기록만 재시도해야 합니다.")
            if status.success and not value["recorded"]:
                status = record_status
        return TransferReport(status, not replayed, value["outcome"], result, record_status, replayed)

    def retry_records(self):
        """Exact payload replay ONLY; no driver/context/perception callback calls."""
        if not self._lock.acquire(blocking=False):
            return OperationStatus(Code.BUSY, "물품 실행 또는 기록 복구 중입니다.")
        try:
            if self.journal is None or not callable(self.record_result):
                return OperationStatus(Code.STORAGE_ERROR, "기록부 연결이 필요합니다.")
            for key, value in self.journal.pending_records():
                if value["recorded"]:
                    continue
                payload = dict(value["item_result"])
                payload["occurred_at"] = datetime.fromisoformat(payload["occurred_at"])
                try:
                    self._write_result(payload)
                    self.journal.recorded(key)
                except Exception as exc:
                    return OperationStatus(Code.STORAGE_ERROR, f"기록 재시도 실패: {exc}")
            if self.journal.blockers():
                return OperationStatus(Code.STATE_UNKNOWN, "기록은 복구했지만 중단·미확정 동작의 실물 확인이 남아 있습니다.")
            return OperationStatus(Code.OK, "보존한 결과 기록을 확인했습니다. 추가 물품 이동은 없습니다.")
        finally:
            self._lock.release()

    def _write_result(self, payload):
        acknowledged = self.record_result(**payload)
        if not isinstance(acknowledged, Mapping):
            raise ValueError("DB 저장 확인 이벤트가 없습니다.")
        for field, expected in payload.items():
            actual = acknowledged.get(field)
            if field == "occurred_at" and isinstance(actual, str):
                actual = datetime.fromisoformat(actual)
            if actual != expected:
                raise ValueError(f"DB 저장 확인 이벤트의 {field}가 원본 결과와 다릅니다.")

    def execute_goal(self, goal):
        try:
            if goal.operation in ("MOVE_NAMED_POSE", "OPEN_DRAWER", "CLOSE_DRAWER"):
                from .robot_connection import result_message
                return result_message(self.execute_static(goal))
            report = self.execute(transfer_step_from_goal(goal))
        except Exception as exc:
            report = TransferReport(OperationStatus(Code.INVALID_REQUEST, str(exc)))
        return transfer_result_message(report)

    def execute_static(self, goal):
        """Single server entry for static steps too; never close over pending restores."""
        if not self._lock.acquire(blocking=False):
            return ConnectionReport(OperationStatus(Code.BUSY, "물품 실행 또는 기록 복구 중입니다."), False, True)
        journal_started = False
        try:
            if self.driver is None:
                raise SelectionError(Code.STATE_UNKNOWN, "기록 복구 전용 실행부는 로봇 동작을 수행할 수 없습니다.")
            step = self._static.prepare(goal)
            key = json.dumps([step.session_id, step.task_id, step.step_id])
            fingerprint = json.dumps(_encoded(step), sort_keys=True, allow_nan=False)
            if self.journal is not None:
                previous = self.journal.lookup(key)
                if previous is not None:
                    if previous[0] != fingerprint:
                        raise SelectionError(Code.EVENT_CONFLICT, "이미 사용한 단계 ID의 내용이 다릅니다.")
                    if previous[2] is None:
                        raise SelectionError(Code.STATE_UNKNOWN, "중단된 고정 동작입니다. 실물 확인 전 재실행하지 않습니다.")
                    value = previous[2]
                    return ConnectionReport(OperationStatus(Code(value["code"]), value["message"]), False, False)
            self.policy.require_ready()
            if self.journal is None or self._faulted or self.driver._faulted or self.journal.blockers():
                raise SelectionError(Code.STATE_UNKNOWN, "영속 실행 기록 또는 실물 상태 복구가 필요합니다.")
            if goal.operation == "CLOSE_DRAWER" and any(
                    item["origin_location"] == goal.target_location for item in self.journal.pending_restorations()):
                raise SelectionError(Code.STATE_UNKNOWN, "해당 층의 임시 이동 물품을 복원·반환하기 전 서랍을 닫을 수 없습니다.")
            self.journal.begin(key, fingerprint, None)
            journal_started = True
            report = self._static.execute((goal,))
            self.journal.finish_static(key, report.status, started=report.started)
            return report
        except Exception as exc:
            if journal_started:
                self._faulted = self.driver._faulted = True
                return ConnectionReport(OperationStatus(Code.STORAGE_ERROR,
                    f"고정 동작의 영속 결과 저장 실패: {exc}. 재실행 금지."), True, True)
            return ConnectionReport(OperationStatus(exc.code if isinstance(exc, SelectionError) else Code.STATE_UNKNOWN,
                                                    str(exc)), False, True)
        finally:
            self._lock.release()

    def _apply_safety_exception(self, step, exc, deadline, moving):
        """B 실패를 STEP 6-3 판정과 STEP 6-4 정지/잠금으로 연결한다.

        정책이 없는 기존 시험·단독 경로에서는 이전과 같은 보수적 정지 요청을 쓴다.
        RETRY 판정이어도 실행기는 이미 실패했으므로 다음 명령으로 진행하지 않는다.
        """
        eid = getattr(exc, 'exception_id', None)
        manager = getattr(self.driver, 'exception_manager', None)
        stop = getattr(getattr(self.driver, 'transport', None), 'safety_stop', None)
        if eid is None or manager is None:
            if not self.driver._command_attempted:
                return ""
            try:
                return self.driver._request_stop()
            except Exception:
                return "; 팔 정지 요청 결과 미확인"
        context = Context(step.task_id, step.item_id, step.operation, deadline,
                          moving=moving, physical_state_known=False, stopped_confirmed=False,
                          safe_to_retry_motion=False, safe_to_skip=False)
        try:
            decision = manager.handle_exception(eid, context)
        except Exception as policy_error:
            note = f"; {eid} 정책 판정 실패: {policy_error}"
            if self.driver._command_attempted:
                note += self.driver._request_stop()
            return note
        note = f"; 안전예외 {decision.exception_id}={decision.action.value}"
        try:
            if stop is None:
                if decision.stop_required or decision.lock_required:
                    note += self.driver._request_stop()
                return note
            result = stop.snapshot()
            if decision.stop_required or decision.lock_required:
                result = stop.apply_decision(decision)
            if decision.action == Action.DIAGNOSE:
                result = stop.diagnose_once()
            if result is not None:
                note += f", 정지={getattr(result.state, 'value', result.state)}"
                note += ", 확인됨" if getattr(result, 'stop_confirmed', False) else ", 미확인"
                if result.admin_required:
                    note += ", 관리자 확인 필요"
        except Exception as stop_error:
            note += f"; 안전 정지/잠금 적용 실패: {stop_error}"
        return note

    def execute(self, step):
        if not self._lock.acquire(blocking=False):
            return TransferReport(OperationStatus(Code.BUSY, "소지품 실행 중입니다."))
        driver_locked = False
        started = False
        confirmed = False
        payload = None
        deadline = None
        try:
            if self.driver is None:
                raise SelectionError(Code.STATE_UNKNOWN, "기록 복구 전용 실행부는 물품을 이동할 수 없습니다.")
            # Fingerprint the original ROS-equivalent request before any live lookup.
            key = json.dumps([step.session_id, step.task_id, step.step_id])
            fingerprint = json.dumps(_encoded(step), sort_keys=True, allow_nan=False)
            if self.journal is not None:
                previous = self.journal.lookup(key)
                if previous is not None:
                    if previous[0] != fingerprint:
                        raise SelectionError(Code.EVENT_CONFLICT, "이미 사용한 단계 ID의 내용이 다릅니다.")
                    if previous[2] is None:
                        raise SelectionError(Code.STATE_UNKNOWN, "중단된 물품 동작입니다. 실물 확인 전 재실행하지 않습니다.")
                    return self._report(previous[2], replayed=True)
                if self.journal.has_event(step.result_event_id):
                    raise SelectionError(Code.EVENT_CONFLICT, "최종 결과 이벤트 ID가 이미 다른 단계에 사용되었습니다.")
            if self._faulted or self.driver._faulted or (self.journal is not None and self.journal.blockers()):
                raise SelectionError(Code.STATE_UNKNOWN, "미확정 동작·미저장 결과가 있어 새 이동을 차단합니다.")
            driver_locked = self.driver._lock.acquire(blocking=False)
            if not driver_locked:
                raise SelectionError(Code.BUSY, "서랍 또는 다른 로봇 동작이 실행 중입니다.")
            deadline = self.driver.clock() + step.timeout_seconds
            context, pick, commands = self._prepare(step)
            monitor = self.driver.motion_monitor
            if monitor is not None and context.observation.label not in monitor.grip_policy['objects']:
                raise SelectionError(Code.STATE_UNKNOWN, '물품 분류에 해당하는 파지 감시 설정이 없습니다.')
            self._path(step, commands, deadline)
            self.driver._ready(deadline)
            if self.driver._grip(deadline) != (False, False):
                raise SafetyFault("GR-04", "그리퍼가 이미 물체를 잡았거나 동작 중입니다.")
            self.driver._sample(self.driver.clock(), deadline)
            # Re-read after planning/status waits: no stale observation reaches the first command.
            if context != self._context(step):
                raise SafetyFault("CV-07", "실행 준비 중 인식·상태·적치 조건이 바뀌었습니다.", Code.STALE_STATE)
            self.driver._remaining(deadline)
            self.journal.begin(key, fingerprint, step.result_event_id)
            started = True
            self.driver._command_attempted = False
            released_at = None
            monitor_context = Context(step.task_id, step.item_id, step.operation, deadline)
            try:
                for index, command in enumerate(commands):
                    self.driver._remaining(deadline)
                    if command.kind == "MOVE_LINE":
                        self._path(step, commands[index:], deadline)
                        if monitor is None:
                            self.driver._move(command, deadline)
                        else:
                            profile = 'object_transport' if command.requires_grip else 'object_approach'
                            self.driver._move(command, deadline, monitor_context=monitor_context,
                                              profile=profile, object_class=context.observation.label)
                    elif command.kind == "GRIPPER_CLOSE":
                        if context != self._context(step):
                            raise SafetyFault("CV-07", "집기 직전 상태·인식이 바뀌었습니다.", Code.STALE_STATE)
                        self.driver._gripper(True, deadline, close_command=context.close_command)
                    elif command.kind == "GRIPPER_OPEN":
                        if index > 0:
                            now = self.now()
                            if now >= context.slot.valid_until or now >= context.session.expires_at:
                                raise SafetyFault("OR-08", "적치 공간 확인 또는 인증이 만료되어 자동 해제를 차단합니다.")
                        self.driver._gripper(False, deadline)
                        if index > 0:
                            released_at = self.now()
                    else:
                        # Retreat clears the gripper from the view. Require a NEW
                        # destination observation after both release and retreat.
                        confirmation_since = self.now()
                        observation = self.verify_placement(step, confirmation_since, self.driver._remaining(deadline))
                        self.driver._remaining(deadline)
                        if (not isinstance(observation, Observation) or observation.item_id != step.item_id
                                or not observation.detection_id or _pose_problem(observation, self.now())
                                or observation.grasp_pose.observed_at < confirmation_since):
                            raise SafetyFault("OR-08", "놓은 뒤 목적지의 새 물품 인식을 확인하지 못했습니다.")
                        actual = self._base_pose(observation.grasp_pose, "confirmed_destination")
                        planned = self._base_pose(step.place_pose, "destination")
                        if math.dist(actual.position, planned.position) > self.policy.placement_tolerance_m:
                            raise SafetyFault("OR-08", "물품이 확인된 목적지 범위에 없습니다.")
                        confirmed = True
                status = OperationStatus(Code.OK, "파지·이동·해제·목적지 물품 확인을 완료했습니다.")
            except Exception as exc:
                self._faulted = self.driver._faulted = True
                # B 게이트 실패는 물리 상태 미확정 안전예외로 판정·정지·잠금한다.
                context_deadline = (deadline if deadline is not None
                                    else self.driver.clock() + step.timeout_seconds)
                stop_note = self._apply_safety_exception(
                    step, exc, context_deadline, moving=bool(self.driver._command_attempted))
                status = OperationStatus(Code.TIMEOUT if isinstance(exc, TimeoutError) else Code.STATE_UNKNOWN,
                                         f"물품 동작 완료 확인 실패: {exc}{stop_note}. 자동 재집기·해제·복원하지 않습니다.")
            outcome = "SUCCESS" if confirmed else "UNKNOWN"
            payload = None
            if step.operation in ("STORE_ITEM", "RETURN_ITEM"):
                payload = ItemTransferResult(step.result_event_id, step.user_id, step.item_id,
                    "STORE" if step.operation == "STORE_ITEM" else "RETURN", outcome, step.target_location,
                    self.now(), step.expected_updated_at, "" if confirmed else status.message)
            value = dict(code=int(status.code), message=status.message, outcome=outcome,
                         item_result=None if payload is None else _encoded(payload), recorded=False)
            temporary = None
            remove_item = None
            if confirmed and step.operation == "TEMP_MOVE_ITEM":
                temporary = dict(item_id=step.item_id, user_id=step.user_id, origin_location=step.source_location,
                                 origin_pose=_encoded(pick), current_location=step.target_location,
                                 expected_updated_at=step.expected_updated_at)
            elif confirmed and step.operation in ("RETURN_ITEM", "RESTORE_ITEM"):
                remove_item = step.item_id
            self.journal.finish(key, value, temporary=temporary, remove_item=remove_item)
            if payload is not None and callable(self.record_result):
                try:
                    self._write_result(asdict(payload))
                    self.journal.recorded(key)
                    value["recorded"] = True
                except Exception:
                    pass  # Immutable READY result survives; retry_records never touches the driver.
            return self._report(value)
        except Exception as exc:
            # A STARTED journal remains blocked if saving the final result itself fails.
            code = exc.code if isinstance(exc, SelectionError) else Code.STATE_UNKNOWN
            if isinstance(exc, sqlite3.IntegrityError):
                code = Code.EVENT_CONFLICT
            if started:
                self._faulted = self.driver._faulted = True
                return TransferReport(OperationStatus(Code.STORAGE_ERROR, f"동작 후 영속 결과 저장 실패: {exc}. 재실행 금지."),
                                      True, "SUCCESS" if confirmed else "UNKNOWN", payload,
                                      OperationStatus(Code.STORAGE_ERROR, "영속 실행 기록을 확인해야 합니다."))
            return TransferReport(OperationStatus(code, str(exc)))
        finally:
            if driver_locked:
                self.driver._lock.release()
            self._lock.release()


def transfer_result_message(report):
    from lockerbot_interfaces.action import ExecuteRobotStep
    from lockerbot_interfaces.msg import ItemResult
    from .ros_adapter import _set_status, _set_time
    result = ExecuteRobotStep.Result()
    _set_status(result.status, report.status)
    result.reached_pose_valid = False
    result.has_item_result = report.item_result is not None
    if report.item_result is not None:
        item_result = ItemResult()
        for field in ("event_id", "user_id", "item_id", "action", "outcome", "target_location", "expected_updated_at", "reason"):
            setattr(item_result, field, getattr(report.item_result, field))
        _set_time(item_result.occurred_at, report.item_result.occurred_at)
        result.item_result = item_result
    return result


def connect_item_executor(node, teaching, connection_policy, driver_settings, transfer_policy, *,
                          journal=None, resolve_context=None, transform_pose=None, validate_path=None,
                          verify_placement=None, record_result=None, allow_real_robot=False, **transport_options):
    """Explicit future wiring only. All transfer gates precede ROS client creation."""
    if allow_real_robot is not True:
        raise SelectionError(Code.STATE_UNKNOWN, "실제 소지품 드라이버 연결은 기본 비활성 상태입니다.")
    transfer_policy.require_ready()
    if journal is None or not all(callable(callback) for callback in (
            resolve_context, transform_pose, validate_path, verify_placement)):
        raise SelectionError(Code.STATE_UNKNOWN, "영속 실행 기록·인식·TF·경로·목적지 확인 연결이 필요합니다.")
    if journal.blockers():
        raise SelectionError(Code.STATE_UNKNOWN, "미확정 동작·미저장 결과를 먼저 복구해야 합니다. 실제 연결을 차단합니다.")
    gripper_controller = transport_options.get("gripper_controller")
    driver_settings.require_ready(teaching, connection_policy, gripper=gripper_controller is None)
    if gripper_controller is not None:
        if driver_settings.gripper_enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "그리퍼 실행이 비활성 상태입니다.")
        gripper_controller.require_ready()
    from .ros_driver_transport import connect_doosan_backend
    driver = connect_doosan_backend(node, teaching, connection_policy, driver_settings,
                                   validate_path=validate_path, allow_real_robot=True, **transport_options)
    return ItemTransferExecutor(driver, transfer_policy, journal=journal, resolve_context=resolve_context,
                                transform_pose=transform_pose, validate_path=validate_path,
                                verify_placement=verify_placement, record_result=record_result)
