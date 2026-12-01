"""외출·퇴근·수납 전체 순서를 관리하는 메인 executor.

1차 프로젝트처럼 execute_*에 단계 목록을 두고, _do_*가 기존 선정·인식
검사·ItemTransferExecutor를 호출한다. ROS 노드·제조사 드라이버는 생성하지
않는다. 전체 업무 관리는 task_manager에서 이 클래스를 호출하고 기존
ExecuteRobotStep 서버는 개별 동작 인터페이스로 유지한다.
"""

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
import json
import threading
import time
from types import SimpleNamespace
from typing import Protocol
from uuid import NAMESPACE_URL, uuid5

from .item_transfer import ItemTransferResult, TransferStep
from .card_holder import CardHolderReturnAdapter
from .perception import DetectionQuery, Observation, Pose, assess_detection, _pose_problem
from .search_input import SearchScan
from .selection import (
    Code, Issue, ItemSnapshot, OperationStatus, ReturnRequest, SelectionError,
    validate_context,
)
from .storage_adapter import select_from_storage
from .store_planning import StoreRequest, PlacementSlot, plan_storage, _validate as validate_store
from .teaching import camera_name
from .workflow_history import WorkflowHistory


class WorkflowPerception(Protocol):
    """조원 인식 노드 앞에 붙일 내부 어댑터. 공용 ROS 타입 변경은 없다.

    scan은 요청 위치의 결과와 확인된 위쪽 후보만 제공한다. slots는 현재
    비어 있는 공간의 증거이며, 미검출만으로 비어 있다고 만들면 안 된다.
    물품 실행부의 resolve_context도 같은 관측·슬롯 증거를 확인해야 한다.
    """

    def scan(self, query: DetectionQuery) -> SearchScan: ...

    def slots(self, locations: tuple[str, ...], *, item_id: str = "",
              preferred_pose: Pose | None = None) -> tuple[PlacementSlot, ...]: ...


@dataclass(frozen=True)
class MainReport:
    """업무 전체 결과. 개별 물품 성공과 전체 작업 성공을 구분한다."""

    status: OperationStatus
    task_id: str
    task_type: str
    user_id: str
    state: str
    completed_item_ids: tuple[str, ...] = ()
    unresolved_item_ids: tuple[str, ...] = ()
    item_results: tuple[ItemTransferResult, ...] = ()
    stages: tuple[str, ...] = ()
    actions: tuple[dict, ...] = ()
    issues: tuple[Issue, ...] = ()
    open_drawer_locations: tuple[str, ...] = ()
    restore_required_item_ids: tuple[str, ...] = ()
    pending_record_event_ids: tuple[str, ...] = ()
    replayed: bool = False


def report_dict(report):
    """CLI/작업 이력에서 읽을 수 있는 JSON으로 바꾼다. ROS 결과는 아니다."""
    value = asdict(report)
    value["status"]["code"] = report.status.code.name
    value["status"]["success"] = report.status.success
    for issue in value["issues"]:
        issue["code"] = Code(issue["code"]).name
    for result in value["item_results"]:
        result["occurred_at"] = result["occurred_at"].isoformat()
    return value


def _report_from_dict(value, *, interrupted=False):
    status = OperationStatus(Code[value["status"]["code"]], value["status"]["message"])
    if interrupted:
        status = OperationStatus(Code.STATE_UNKNOWN, "중단된 전체 작업입니다. 자동 재실행하지 않고 기록·실물 상태를 확인해야 합니다.")
    results = tuple(ItemTransferResult(**{**r, "occurred_at": datetime.fromisoformat(r["occurred_at"])})
                    for r in value["item_results"])
    return MainReport(
        status, value["task_id"], value["task_type"], value["user_id"],
        "RECOVERY_REQUIRED" if interrupted else value["state"],
        tuple(value["completed_item_ids"]), tuple(value["unresolved_item_ids"]), results,
        tuple(value["stages"]), tuple(value["actions"]),
        tuple(Issue(Code[i["code"]], i["message"], i["item_id"]) for i in value["issues"]),
        tuple(value["open_drawer_locations"]), tuple(value["restore_required_item_ids"]),
        tuple(value["pending_record_event_ids"]), True,
    )


@dataclass
class _Run:
    request: object
    session: object
    task_type: str
    key: str
    deadline: float
    preferred_levels: dict
    plan: object = None
    tray_batch: object = None
    target_ids: tuple = ()
    completed: list = field(default_factory=list)
    results: list = field(default_factory=list)
    stages: list = field(default_factory=list)
    actions: list = field(default_factory=list)
    issues: list = field(default_factory=list)
    opened: list = field(default_factory=list)
    moved: list = field(default_factory=list)
    side_checked: set = field(default_factory=set)
    current_views: dict = field(default_factory=dict)


class MainExecutor:
    """전체 작업의 단일 진입점. 기본 비활성이며 실제 동작은 주입된 실행부가 담당한다.

    같은 로봇은 하나의 MainExecutor/ItemTransferExecutor/journal을 공유한다.
    실행 중 다른 진입점에서 개별 로봇 단계를 끼워 넣지 않는다. 인증은 매
    작업/단계에서 확인하고, 물품 실행부는 집기 직전에도 자체 검사를 유지한다.
    """

    def __init__(self, storage=None, item_executor=None, perception=None, *,
                 execution_enabled=False, tray="tray:1", buffer="buffer:1",
                 max_blocker_moves=3, wall_clock=None, monotonic=time.monotonic,
                 card_return_handler=None):
        if type(execution_enabled) is not bool:
            raise ValueError("execution_enabled는 bool이어야 합니다.")
        if type(max_blocker_moves) is not int or max_blocker_moves < 1:
            raise ValueError("가림 물품 이동 횟수는 양의 정수여야 합니다.")
        self.storage, self.item_executor, self.perception = storage, item_executor, perception
        self.card_returns = card_return_handler if card_return_handler is not None else CardHolderReturnAdapter()
        self.execution_enabled, self.tray, self.buffer = execution_enabled, tray, buffer
        self.max_blocker_moves = max_blocker_moves
        self.now = wall_clock or (lambda: datetime.now(timezone.utc))
        self.monotonic = monotonic
        self._lock = threading.Lock()
        self._active = None
        self._workflow_faulted = False
        journal = getattr(item_executor, "journal", None)
        self.history = WorkflowHistory(journal) if journal is not None else None

    @property
    def open_drawer_locations(self):
        """통합 어댑터가 참조할 현재 작업의 개방 확인 상태."""
        return tuple(self._active.opened) if self._active is not None else ()

    # 여기서 세 업무의 전체 순서를 확인·수정할 수 있다.
    def execute_go_out(self, request, session):
        """외출: 기존 선정 정책으로 요청한 본인 물품을 반환한다."""
        return self._run_return(request, session, "GO_OUT")

    def execute_check_out(self, request, session):
        """퇴근: 기존 선정 정책에서 출입증까지 필수 확인한다."""
        return self._run_return(request, session, "CHECK_OUT")

    def _run_return(self, request, session, task_type):
        steps = (
            ("VALIDATING", self._do_validate),
            ("SELECTING_ITEMS", self._do_select_return_targets),
            ("OPENING_DRAWERS", self._do_open_drawers),
            ("FINDING_AND_RETURNING", self._do_find_and_return_items),
            ("RESTORING_ITEMS", self._do_restore_items),
            ("CLOSING_DRAWERS", self._do_close_drawers),
        )
        return self._execute(request, session, task_type, steps, {})

    def execute_store(self, request, session, *, preferred_levels=None):
        """수납: 트레이의 등록 물품을 확인된 빈 서랍 슬롯으로 이동한다."""
        steps = (
            ("VALIDATING", self._do_validate),
            ("SCANNING_TRAY", self._do_scan_tray),
            ("OPENING_DRAWERS", self._do_open_drawers),
            ("PLANNING_STORAGE", self._do_plan_storage),
            ("STORING_ITEMS", self._do_store_items),
            ("CLOSING_DRAWERS", self._do_close_drawers),
        )
        return self._execute(request, session, "STORE", steps, preferred_levels or {})

    def execute_full_task(self, request, session, *, preferred_levels=None):
        """작업관리자가 사용할 공통 진입점. 새 ROS 액션을 만들지 않는다."""
        if isinstance(request, StoreRequest):
            return self.execute_store(request, session, preferred_levels=preferred_levels)
        if isinstance(request, ReturnRequest) and request.task_type == "GO_OUT":
            return self.execute_go_out(request, session)
        if isinstance(request, ReturnRequest) and request.task_type == "CHECK_OUT":
            return self.execute_check_out(request, session)
        return MainReport(OperationStatus(Code.INVALID_REQUEST, "외출·퇴근·수납 요청이 필요합니다."),
                          getattr(request, "task_id", ""), "", "", "BLOCKED")

    def _authenticate(self, request, session, task_type, preferences):
        if task_type == "STORE":
            if not isinstance(request, StoreRequest):
                raise SelectionError(Code.INVALID_REQUEST, "StoreRequest가 필요합니다.")
            validate_store(request, session, self.now(), preferences)
        else:
            if not isinstance(request, ReturnRequest) or request.task_type != task_type:
                raise SelectionError(Code.INVALID_REQUEST, "호출한 업무와 요청 종류가 다릅니다.")
            validate_context(request, session, self.now())

    def _execute(self, request, session, task_type, steps, preferences):
        if not self._lock.acquire(blocking=False):
            return MainReport(OperationStatus(Code.BUSY, "다른 전체 작업 실행 중입니다."),
                              getattr(request, "task_id", ""), task_type, "", "BLOCKED")
        run = None
        begun = False
        try:
            self._authenticate(request, session, task_type, preferences)  # DB 조회/재접수 확인 전에 인증.
            if not self.execution_enabled or self.history is None or self.storage is None:
                raise SelectionError(Code.STATE_UNKNOWN, "메인 실행은 기본 비활성입니다. 기존 실행부·기록부 연결이 필요합니다.")
            if not all(callable(getattr(self.perception, name, None)) for name in ("scan", "slots")):
                raise SelectionError(Code.STATE_UNKNOWN, "인식·빈 슬롯 어댑터 연결이 필요합니다.")
            key = json.dumps([session.session_id, request.task_id])
            fingerprint = json.dumps({"request": asdict(request), "user_id": session.user_id,
                                      "preferences": preferences, "tray": self.tray, "buffer": self.buffer,
                                      "max_blocker_moves": self.max_blocker_moves}, sort_keys=True, allow_nan=False)
            previous = self.history.get(key)
            if previous is not None:
                if previous[0] != fingerprint:
                    raise SelectionError(Code.EVENT_CONFLICT, "동일 작업 ID의 내용을 바꿀 수 없습니다.")
                return _report_from_dict(previous[2], interrupted=previous[1] != "DONE")
            if self.history.blocked() or self._blocked_motion() or self.item_executor.journal.pending_restorations():
                raise SelectionError(Code.STATE_UNKNOWN, "이전 작업의 기록·물품 복원·미확정 상태를 먼저 확인해야 합니다.")
            run = _Run(request, session, task_type, key, self.monotonic() + request.timeout_seconds, preferences)
            self._active = run
            self.history.begin(key, fingerprint, report_dict(self._make_report(run, "RUNNING")))
            begun = True
            for stage, callback in steps:
                self._check_live(run)
                run.stages.append(stage)
                self._checkpoint(run)
                callback(run)
            state = "COMPLETED" if not run.issues else "PARTIAL_FAILURE" if run.completed else "FAILED"
            report = self._make_report(run, state)
            self._persist(run, report, phase="DONE")
            return report
        except Exception as exc:
            code = exc.code if isinstance(exc, SelectionError) else Code.STATE_UNKNOWN
            if run is not None and begun:
                run.issues.append(Issue(code, str(exc)))
                # 미확정·미저장 결과가 있으면 자동 복원·서랍 닫기를 하지 않는다.
                # 물리 상태가 확인되는 실패만 기존 복원·닫기 함수로 정리한다.
                if (not self._blocked_motion() and run.stages[-1:] not in
                        (["RESTORING_ITEMS"], ["CLOSING_DRAWERS"])):
                    self._cleanup_known_state(run)
                recovery = bool(self._blocked_motion() or run.opened or self.item_executor.journal.pending_restorations())
                report = self._make_report(run, "RECOVERY_REQUIRED" if recovery else "FAILED")
                try:
                    self.history.save(run.key, report_dict(report), phase="RECOVERY_REQUIRED" if recovery else "DONE")
                except Exception:
                    # 최초 RUNNING 표식이 남아 재시작 후 새 동작을 차단한다.
                    pass
                return report
            return MainReport(OperationStatus(code, str(exc)), getattr(request, "task_id", ""),
                              task_type, getattr(session, "user_id", ""), "BLOCKED")
        finally:
            self._active = None
            self._lock.release()

    def _blocked_motion(self):
        return bool(self._workflow_faulted or self.item_executor.journal.blockers() or self.item_executor._faulted
                    or self.item_executor.driver._faulted)

    def _check_live(self, run):
        self._authenticate(run.request, run.session, run.task_type, run.preferred_levels)
        if self.monotonic() >= run.deadline:
            raise SelectionError(Code.TIMEOUT, "전체 작업 제한 시간이 지났습니다.")

    def _remaining(self, run):
        self._check_live(run)
        return run.deadline - self.monotonic()

    def _make_report(self, run, state):
        pending = tuple(value["item_result"]["event_id"] for _, value in self.item_executor.journal.pending_records())
        restored = tuple(item["item_id"] for item in self.item_executor.journal.pending_restorations())
        code = Code.OK
        if run.issues:
            code = Code.PARTIAL_FAILURE if run.completed else run.issues[0].code
            if any(i.code == Code.STORAGE_ERROR for i in run.issues):
                code = Code.STORAGE_ERROR
            elif self._blocked_motion():
                code = Code.STATE_UNKNOWN
        return MainReport(
            OperationStatus(code, "전체 작업 완료" if code == Code.OK else "전체 작업에 미완료 항목이 있습니다."),
            run.request.task_id, run.task_type, run.session.user_id, state,
            tuple(run.completed), tuple(i for i in run.target_ids if i not in run.completed),
            tuple(run.results), tuple(run.stages), tuple(run.actions), tuple(run.issues),
            tuple(run.opened), restored, pending,
        )

    def _checkpoint(self, run):
        self._persist(run, self._make_report(run, "RUNNING"), phase="RUNNING")

    def _persist(self, run, report, *, phase):
        try:
            self.history.save(run.key, report_dict(report), phase=phase)
        except Exception as exc:
            self._workflow_faulted = True
            raise SelectionError(Code.STORAGE_ERROR, "메인 작업 상태 저장 실패. 새 동작을 차단합니다.") from exc

    def _do_validate(self, run):
        """첫 동작 전에 하위 실행 활성화와 전체 티칭을 확인한다."""
        executor = self.item_executor
        executor.policy.require_ready()
        executor.driver.settings.require_ready(executor.driver.teaching, executor.driver.policy, gripper=True)
        all_poses = executor.driver.teaching.require(tuple(e.name for e in executor.driver.teaching.entries))
        executor.driver.policy.workspace.validate(executor.driver.teaching, all_poses)
        executor.driver.teaching.require_return_workflow(
            executor.driver.teaching.drawer_locations, tray=self.tray, temporary=self.buffer,
        )

    def _do_select_return_targets(self, run):
        run.plan = select_from_storage(self.storage, run.request, run.session, now=self.now())
        run.target_ids = run.plan.target_item_ids
        if not run.plan.status.success:
            run.target_ids = tuple(dict.fromkeys((*run.target_ids, *run.plan.blocked_item_ids)))
            run.issues.extend(run.plan.issues)
            raise SelectionError(run.plan.status.code, "반환 대상 선정에 미확인 항목이 있습니다.")
        # Reject legacy card-in-drawer records before any motion.
        for item in run.plan.targets:
            if item.kind == "ACCESS_CARD":
                self.card_returns.validate_item(item, self.item_executor.driver.teaching)

    def _do_open_drawers(self, run):
        drawers = self.item_executor.driver.teaching.drawer_locations
        if run.task_type == "STORE":
            preferred = set(run.preferred_levels.values())
            all_explicit = set(run.request.item_ids) <= set(run.preferred_levels)
            locations = tuple(location for location in drawers
                              if not all_explicit or int(location.rsplit(":", 1)[1]) in preferred)
        else:
            locations = tuple(sorted({i.location for i in run.plan.targets if i.kind == "BELONGING"}))
        if any(location not in drawers for location in locations):
            raise SelectionError(Code.INVALID_REQUEST, "명시적으로 설정된 1층·2층 서랍만 열 수 있습니다.")
        for location in locations:
            self._open_drawer(run, location)

    def _do_find_and_return_items(self, run):
        for item in run.plan.targets:
            if item.kind == "ACCESS_CARD":
                self.card_returns.return_card(self, run, item)
                continue
            observation = self._find_item(run, item.item_id)
            if observation is None:
                run.issues.append(Issue(Code.NOT_FOUND, "측면 관측·확인된 가림 후보 수색 후에도 찾지 못했습니다.", item.item_id))
                continue
            source = self._physical_source(item.item_id)
            slot = self._empty_slot(run, self.tray, item.item_id)
            self._return_item(run, item.item_id, source, observation, slot)

    def _find_item(self, run, item_id):
        """기본→측면→기본 복귀→확인된 후보 이동→재관측 순서를 한곳에서 관리한다."""
        location = self._physical_source(item_id)
        is_drawer = location in self.item_executor.driver.teaching.drawer_locations
        if is_drawer:
            self._move_view(run, location, 0)
        observation, candidates = self._scan(run, location, item_id)
        if observation is not None or not is_drawer:
            return observation
        if location not in run.side_checked:
            for angle in (45, 60):
                self._move_view(run, location, angle)
                observation, candidates = self._scan(run, location, item_id)
                if observation is not None:
                    run.side_checked.add(location)
                    return observation
            run.side_checked.add(location)
        self._move_view(run, location, 0)
        observation, candidates = self._scan(run, location, item_id)
        tried = set()
        for _ in range(self.max_blocker_moves):
            if observation is not None:
                return observation
            candidate = next((c for c in candidates if c.observation.item_id not in tried), None)
            if candidate is None:
                break
            blocker = candidate.observation
            tried.add(blocker.item_id)
            self._validate_blocker(run, candidate, item_id, location)
            slot = self._empty_slot(run, self.buffer, blocker.item_id)
            self._move_blocker(run, blocker.item_id, location, blocker, slot)
            self._move_view(run, location, 0)
            observation, candidates = self._scan(run, location, item_id)
        return observation

    def _scan(self, run, location, item_id):
        if location in self.item_executor.driver.teaching.station_locations:
            self._observe_station(run, location)
        query = DetectionQuery(run.session.session_id, run.request.task_id, location, (item_id,), self._remaining(run))
        scan = self.perception.scan(query)
        if not isinstance(scan, SearchScan) or len(scan.detections) != 1 or scan.detections[0][0] != query:
            raise SelectionError(Code.INVALID_REQUEST, "요청 위치·대상과 일치하는 단일 탐색 결과가 필요합니다.")
        check = assess_detection(query, scan.detections[0][1], now=self.now())
        if check.status.code not in (Code.OK, Code.NOT_FOUND):
            raise SelectionError(check.status.code, check.status.message)
        run.actions.append(dict(operation="SCAN", item_id=item_id, location=location,
                                code=check.status.code.name, started=False))
        self._checkpoint(run)
        return (check.usable_observations[0] if check.usable_observations else None), scan.candidates

    def _validate_blocker(self, run, candidate, target, location):
        observation = candidate.observation
        item = self._item(observation.item_id)
        if (candidate.target_item_id != target or candidate.location_id != location
                or item.owner_id != run.session.user_id or observation.item_id == target
                or item.kind != "BELONGING"
                or item.status != "STORED" or self._physical_source(item.item_id) != location
                or self.item_executor.journal.temporary(item.item_id) is not None
                or _pose_problem(observation, self.now())):
            raise SelectionError(Code.POSE_INVALID, "같은 층 본인 물품의 유효한 위쪽 후보만 이동할 수 있습니다.")

    def _do_restore_items(self, run):
        """이번 작업에서 옮긴 물품을 역순 복원한다. 이미 반환한 물품은 제외한다."""
        for item_id in reversed(run.moved):
            temporary = self.item_executor.journal.temporary(item_id)
            if temporary is None:
                continue
            observation, _ = self._scan(run, temporary["current_location"], item_id)
            if observation is None:
                raise SelectionError(Code.NOT_FOUND, "임시 적치한 물품을 다시 확인하지 못했습니다.")
            origin = temporary["origin_pose"]
            preferred = Pose(origin["frame_id"], self.now(), tuple(origin["position"]), tuple(origin["orientation"]))
            slot = self._empty_slot(run, temporary["origin_location"], item_id, preferred_pose=preferred)
            self._restore_item(run, item_id, temporary["current_location"], observation, slot)

    def _do_close_drawers(self, run):
        for location in tuple(reversed(run.opened)):
            self._move_view(run, location, 0)
            self._close_drawer(run, location)

    def _cleanup_known_state(self, run):
        try:
            self._check_live(run)
            self._do_restore_items(run)
            self._do_close_drawers(run)
        except Exception as exc:
            run.issues.append(Issue(exc.code if isinstance(exc, SelectionError) else Code.STATE_UNKNOWN, str(exc)))

    def _do_scan_tray(self, run):
        """수납 요청 물품의 트레이 존재·소유·상태를 서랍 개방 전에 확인한다."""
        request = run.request
        self._observe_station(run, request.source_location)
        query = DetectionQuery(run.session.session_id, request.task_id, request.source_location,
                               tuple(request.item_ids), self._remaining(run))
        scan = self.perception.scan(query)
        if not isinstance(scan, SearchScan) or len(scan.detections) != 1 or scan.detections[0][0] != query:
            raise SelectionError(Code.INVALID_REQUEST, "요청 트레이의 인식 결과가 필요합니다.")
        checked = assess_detection(query, scan.detections[0][1], now=self.now())
        run.target_ids = tuple(request.item_ids)
        if not checked.status.success:
            raise SelectionError(checked.status.code, checked.status.message)
        for item_id in request.item_ids:
            item = self._item(item_id)
            if item.kind != "BELONGING" or item.status != "ON_TRAY" or item.location != request.source_location:
                raise SelectionError(Code.STATE_UNKNOWN, "수납은 요청 트레이에 확인된 본인 소지품만 가능합니다.")
        run.tray_batch = scan.detections[0][1]

    def _do_plan_storage(self, run):
        slots = []
        for location in run.opened:
            self._move_view(run, location, 0)
            slots.extend(self.perception.slots((location,)))
        # 서랍을 여는 동안의 만료에 대비해 트레이 인식도 새로 확보한다.
        self._do_scan_tray(run)
        run.plan = plan_storage(self.storage, run.request, run.session, run.tray_batch, slots,
                                now=self.now(), preferred_levels=run.preferred_levels)
        if not run.plan.ready_for_execution:
            run.issues.extend(run.plan.issues)
            raise SelectionError(run.plan.status.code, "수납 대상 또는 빈 슬롯 확인 실패")

    def _do_store_items(self, run):
        for target in run.plan.targets:
            # 계획 이후 서랍을 여는 동안 관측이 만료될 수 있어 트레이를 재관측한다.
            observation, _ = self._scan(run, run.request.source_location, target.item.item_id)
            if observation is None:
                run.issues.append(Issue(Code.NOT_FOUND, "수납 직전 트레이 물품을 찾지 못했습니다.", target.item.item_id))
                continue
            slot = self._empty_slot(run, target.slot.location_id, target.item.item_id,
                                    preferred_pose=target.slot.place_pose)
            self._store_item(run, target.item.item_id, run.request.source_location, observation, slot)

    # 아래 동작 함수들이 기존 실제 실행부를 호출한다. 가짜 모드도 같은 경로를 쓴다.
    def _open_drawer(self, run, location):
        self._static_action(run, "OPEN_DRAWER", location)
        run.opened.append(location)
        self._checkpoint(run)

    def _close_drawer(self, run, location):
        self._static_action(run, "CLOSE_DRAWER", location)
        run.opened.remove(location)
        self._checkpoint(run)

    def _move_view(self, run, location, angle):
        self._static_action(run, "MOVE_NAMED_POSE", location, named_pose=camera_name(location, angle))
        run.current_views[location] = angle

    def _observe_station(self, run, location):
        """트레이·버퍼의 접근 자세로 이동한다. 관측 가능 여부는 새 영상으로 확인한다."""
        pose = self.item_executor.driver.teaching.station_poses(location)[0]
        self._static_action(run, "MOVE_NAMED_POSE", location, named_pose=pose.name)

    def _static_action(self, run, operation, location, *, named_pose=""):
        timeout = self._remaining(run)
        seconds, nanos = divmod(max(1, int(timeout * 1_000_000_000)), 1_000_000_000)
        goal = SimpleNamespace(session_id=run.session.session_id, task_id=run.request.task_id,
            step_id=self._step_id(run), operation=operation, named_pose=named_pose,
            user_id=run.session.user_id, target_location=location,
            timeout=SimpleNamespace(sec=seconds, nanosec=nanos))
        report = self.item_executor.execute_static(goal)
        run.actions.append(dict(operation=operation, item_id="", location=location,
                                named_pose=named_pose, code=report.status.code.name, started=report.started))
        self._checkpoint(run)
        if not report.status.success:
            raise SelectionError(report.status.code, report.status.message)

    def _return_item(self, run, item_id, source, observation, slot):
        self._transfer(run, "RETURN_ITEM", item_id, source, observation, slot)

    def _store_item(self, run, item_id, source, observation, slot):
        self._transfer(run, "STORE_ITEM", item_id, source, observation, slot)

    def _move_blocker(self, run, item_id, source, observation, slot):
        self._transfer(run, "TEMP_MOVE_ITEM", item_id, source, observation, slot)
        run.moved.append(item_id)
        self._checkpoint(run)

    def _restore_item(self, run, item_id, source, observation, slot):
        self._transfer(run, "RESTORE_ITEM", item_id, source, observation, slot)

    def _transfer(self, run, operation, item_id, source, observation, slot):
        item = self._item(item_id)
        step_id = self._step_id(run)
        event_id = ("workflow:" + str(uuid5(NAMESPACE_URL, run.key + ":" + step_id))
                    if operation in ("RETURN_ITEM", "STORE_ITEM") else "")
        step = TransferStep(run.session.session_id, run.request.task_id, step_id, operation,
            run.session.user_id, item_id, source, slot.location_id, event_id, item.updated_at,
            self._remaining(run), observation.grasp_pose, slot.place_pose,
            min(observation.valid_until, slot.valid_until))
        report = self.item_executor.execute(step)
        if report.item_result is not None:
            run.results.append(report.item_result)
            if report.item_result.outcome == "SUCCESS":
                run.completed.append(item_id)
        run.actions.append(dict(operation=operation, item_id=item_id, location=slot.location_id,
                                code=report.status.code.name, started=report.started))
        self._checkpoint(run)
        if not report.status.success:
            raise SelectionError(report.status.code, report.status.message)

    def _empty_slot(self, run, location, item_id, *, preferred_pose=None):
        self._check_live(run)
        if location in self.item_executor.driver.teaching.drawer_locations:
            self._move_view(run, location, 0)
        else:
            self._observe_station(run, location)
        slots = self.perception.slots((location,), item_id=item_id, preferred_pose=preferred_pose)
        slot = next((s for s in slots if s.location_id == location and s.verified_empty is True), None)
        if slot is None:
            raise SelectionError(Code.NOT_FOUND, "현재 비어 있다고 확인된 적치 위치가 없습니다.")
        if preferred_pose is not None and (
                slot.place_pose.frame_id != preferred_pose.frame_id
                or slot.place_pose.position != preferred_pose.position
                or slot.place_pose.orientation != preferred_pose.orientation):
            raise SelectionError(Code.POSE_INVALID, "계획·복원 위치와 실제 빈 슬롯이 다릅니다.")
        return slot

    def _item(self, item_id):
        row = next((r for r in self.storage.list_items(self._active.session.user_id, stored_only=False)
                    if r["item_id"] == item_id), None)
        if row is None:
            raise SelectionError(Code.NOT_FOUND, "본인에게 등록된 물품이 없습니다.")
        return ItemSnapshot.from_record(row)

    def _physical_source(self, item_id):
        temporary = self.item_executor.journal.temporary(item_id)
        return temporary["current_location"] if temporary is not None else self._item(item_id).location

    @staticmethod
    def _step_id(run):
        return f"main-step-{len(run.actions) + 1:04d}"

    def retry_records(self):
        """기존 기록 복구만 호출한다. 수색·반환·복원·서랍 이동은 호출하지 않는다."""
        if not self._lock.acquire(blocking=False):
            return OperationStatus(Code.BUSY, "전체 작업 실행 중에는 기록 복구를 시작할 수 없습니다.")
        try:
            if self.item_executor is None:
                return OperationStatus(Code.STORAGE_ERROR, "기록 복구 실행부가 없습니다.")
            status = self.item_executor.retry_records()
            if status.success and self.history is not None and self.history.blocked():
                pending = [value["item_result"]["event_id"] for _, value in self.item_executor.journal.pending_records()]
                for key, value in self.history.unfinished():
                    value["pending_record_event_ids"] = pending
                    value["state"] = "RECOVERY_REQUIRED"
                    self.history.save(key, value, phase="RECOVERY_REQUIRED")
                return OperationStatus(Code.STATE_UNKNOWN,
                    "DB 기록은 복구했습니다. 중단된 전체 작업·서랍·물품 상태 확인은 남아 있습니다. 추가 이동은 없습니다.")
            return status
        finally:
            self._lock.release()
