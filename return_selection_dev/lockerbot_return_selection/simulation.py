"""Simulated per-item returns, confined to an isolated database this context creates."""

from dataclasses import asdict, dataclass, replace
from contextlib import closing
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
from uuid import NAMESPACE_URL, uuid5

from .assessment import combine_results
from .perception import DetectionBatch, assess_detection
from .selection import Code, Issue, ItemSnapshot, OperationStatus, SelectionError, require_text, require_time


@dataclass(frozen=True)
class OutcomeOverride:
    item_id: str
    outcome: str
    reason: str = ""


@dataclass(frozen=True)
class SimulationOptions:
    target_location: str = "tray:1"
    outcomes: tuple[OutcomeOverride, ...] = ()


@dataclass(frozen=True)
class SimulatedItemResult:
    # The existing ItemResult/Storage.record_item_result payload, with no new fields.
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
class RecordedSimulationResult:
    result: SimulatedItemResult
    record_status: OperationStatus


@dataclass(frozen=True)
class SimulationReport:
    status: OperationStatus
    started: bool
    blocked: bool
    item_results: tuple[RecordedSimulationResult, ...]
    completed_item_ids: tuple[str, ...]
    unresolved_item_ids: tuple[str, ...]
    issues: tuple[Issue, ...]


@dataclass(frozen=True)
class RetryReport:
    task_id: str
    parent_task_id: str
    status: OperationStatus
    attempt: SimulationReport
    target_item_ids: tuple[str, ...]
    skipped_completed_item_ids: tuple[str, ...]
    completed_item_ids: tuple[str, ...]
    unresolved_item_ids: tuple[str, ...]
    issues: tuple[Issue, ...]


@dataclass(frozen=True)
class RecordFailure:
    item_id: str
    before_save: int = 0
    after_save: int = 0


@dataclass(frozen=True)
class RecordRetryReport:
    request_id: str
    task_id: str
    status: OperationStatus
    record_status: OperationStatus
    updated_attempt: SimulationReport
    item_results: tuple[RecordedSimulationResult, ...]
    skipped_recorded_event_ids: tuple[str, ...]
    pending_event_ids: tuple[str, ...]
    completed_item_ids: tuple[str, ...]
    unresolved_item_ids: tuple[str, ...]
    issues: tuple[Issue, ...]

    @property
    def return_executed(self):
        return False


def _workflow_summary(root, latest, attempt):
    done = tuple(i for i in root.target_item_ids if i in latest
                 and latest[i][1].record_status.success and latest[i][1].result.outcome == "SUCCESS")
    unresolved = tuple(i for i in root.target_item_ids if i not in done)
    issues = [i for i in attempt.issues if not i.item_id or i.item_id in unresolved]
    if attempt.blocked:
        issues = list(attempt.issues)
    for item_id in unresolved:
        if not any(i.item_id == item_id for i in issues):
            previous = latest.get(item_id)
            code = (Code.STATE_UNKNOWN if previous is None else
                    previous[1].record_status.code if not previous[1].record_status.success else
                    Code.STATE_UNKNOWN if previous[1].result.outcome == "UNKNOWN" else Code.EXECUTION_FAILED)
            issues.append(Issue(code, "이전 시도의 미완료 물품입니다.", item_id))
    if not unresolved and not issues:
        status = OperationStatus(Code.OK, "최초 반환·재시도를 합쳐 모든 대상의 임시 반환을 기록했습니다.")
    else:
        code = (attempt.status.code if attempt.status.code in (
            Code.STATE_UNKNOWN, Code.STORAGE_ERROR, Code.STALE_STATE, Code.EVENT_CONFLICT)
                else Code.PARTIAL_FAILURE if done else attempt.status.code)
        status = OperationStatus(code, "미완료 또는 확인이 필요한 물품이 있습니다.")
    return status, done, unresolved, tuple(issues)


def _storage_error_status(exc):
    from lockerbot_storage import (
        EventConflictError, OwnershipError, StaleStateError, UnknownReferenceError,
    )
    code = next((code for cls, code in (
        (EventConflictError, Code.EVENT_CONFLICT), (OwnershipError, Code.OWNERSHIP_ERROR),
        (StaleStateError, Code.STALE_STATE), (UnknownReferenceError, Code.NOT_FOUND),
    ) if isinstance(exc, cls)), Code.STORAGE_ERROR)
    return OperationStatus(code, str(exc))


def _report_after_records(plan, original, records):
    completed = tuple(r.result.item_id for r in records
                      if r.record_status.success and r.result.outcome == "SUCCESS")
    unresolved = tuple(i for i in plan.target_item_ids if i not in completed)
    issues, codes = [], []
    attempted = {r.result.item_id for r in records}
    for recorded in records:
        if not recorded.record_status.success:
            code, message = recorded.record_status.code, recorded.record_status.message
        elif recorded.result.outcome != "SUCCESS":
            code = Code.STATE_UNKNOWN if recorded.result.outcome == "UNKNOWN" else Code.EXECUTION_FAILED
            message = recorded.result.reason
        else:
            continue
        codes.append(code)
        issues.append(Issue(code, message, recorded.result.item_id))
    for item_id in plan.target_item_ids:
        if item_id not in attempted:
            codes.append(Code.STATE_UNKNOWN)
            issues.append(Issue(Code.STATE_UNKNOWN, "이 물품은 반환을 시도하지 않았습니다.", item_id))
    failed_records = [r for r in records if not r.record_status.success]
    if failed_records:
        code = failed_records[0].record_status.code
    elif Code.STATE_UNKNOWN in codes:
        code = Code.STATE_UNKNOWN
    elif unresolved:
        code = Code.PARTIAL_FAILURE if completed else Code.EXECUTION_FAILED
    else:
        code = Code.OK
    status = OperationStatus(code, "DB 기록 재시도 결과를 반영했습니다. 반환 동작은 추가로 실행하지 않았습니다.")
    return SimulationReport(status, original.started, original.blocked, tuple(records),
                            completed, unresolved, tuple(issues))


class SimulatedReturnExecutor:
    """Own a fresh simulation DB; optionally retain a recovery directory.

    Seed users/items via .storage while inside the context. execute() recomputes
    the gate, checks the snapshot, simulates outcomes and records each separately.
    Existing run folders cannot start returns again. Recovery only replays records.
    No robot/network calls or attendance writes are performed.
    """

    def __init__(self, *, recovery_dir=None):
        self._directory = None
        self._storage = None
        self._recovery_dir = recovery_dir
        self._journal = None
        self._return_result_observer = None
        self._observed_result_ids = set()
        self._completed = {}
        self._retry_links = {}
        self._retry_commands = {}
        self._record_retry_commands = {}
        self._record_failures = {}
        self._return_counts = {}
        self._record_counts = {}

    def __enter__(self):
        from lockerbot_storage import Storage

        if self._storage is not None or self._journal is not None:
            raise RuntimeError("이미 실행 중인 시뮬레이션 컨텍스트입니다.")
        if self._recovery_dir is None:
            self._directory = TemporaryDirectory(prefix="lockerbot-simulated-return-")
            self._expected_path = Path(self._directory.name).resolve() / "simulation.sqlite3"
        else:
            from .recovery import RecoveryStore
            self._journal = RecoveryStore(self._recovery_dir, create=True)
            self._expected_path = self._journal.db_path
        try:
            self._storage = Storage(self._expected_path)
            self._storage.initialize()
        except BaseException:
            self.__exit__(None, None, None)
            raise
        self._completed = {}
        self._retry_links = {}
        self._retry_commands = {}
        self._record_retry_commands = {}
        self._record_failures = {}
        self._return_counts = {}
        self._record_counts = {}
        self._return_result_observer = None
        self._observed_result_ids = set()
        return self

    def __exit__(self, exc_type, exc, traceback):
        directory = self._directory
        journal = self._journal
        self._journal = None
        self._directory = self._storage = None
        self._completed = {}
        self._retry_links = {}
        self._retry_commands = {}
        self._record_retry_commands = {}
        self._record_failures = {}
        self._return_counts = {}
        self._record_counts = {}
        self._return_result_observer = None
        self._observed_result_ids = set()
        if journal is not None:
            journal.close()
        if directory is not None:
            directory.cleanup()

    @property
    def storage(self):
        if self._storage is None:
            raise RuntimeError("with SimulatedReturnExecutor() 안에서만 사용할 수 있습니다.")
        if self._storage.db_path.resolve() != self._expected_path:
            raise SelectionError(Code.INVALID_REQUEST, "실행부가 생성한 임시 DB 외에는 기록할 수 없습니다.")
        return self._storage

    @property
    def simulated_return_counts(self):
        _ = self.storage
        return dict(self._return_counts)

    @property
    def record_attempt_counts(self):
        _ = self.storage
        return dict(self._record_counts)

    @property
    def pending_record_item_ids(self):
        """Unacknowledged outcomes must be saved before another physical attempt."""
        _ = self.storage
        return tuple(dict.fromkeys(r.result.item_id for _, report in self._completed.values()
                                   for r in report.item_results if not r.record_status.success))

    @property
    def recovery_summary(self):
        _ = self.storage
        return {"enabled": False} if self._journal is None else {"enabled": True, **self._journal.summary()}

    def set_return_result_observer(self, callback):
        """Attach an idempotent position-record writer, never a motion driver."""
        if self._completed or not callable(callback):
            raise SelectionError(Code.INVALID_REQUEST, "위치 기록 연결은 최초 실행 전에 지정해야 합니다.")
        self._return_result_observer = callback

    def configure_record_failures(self, failures):
        """Deterministic temporary-DB faults for the demo; never a real driver."""
        _ = self.storage
        if self._completed:
            raise SelectionError(Code.INVALID_REQUEST, "저장 실패 설정은 최초 실행 전에 지정해야 합니다.")
        configured = {}
        for failure in failures:
            require_text(failure.item_id, "item_id")
            if failure.item_id in configured or any(type(n) is not int or n < 0
                                                  for n in (failure.before_save, failure.after_save)):
                raise SelectionError(Code.INVALID_REQUEST, "저장 실패 횟수는 중복 ID 없이 0 이상의 정수여야 합니다.")
            configured[failure.item_id] = [failure.before_save, failure.after_save]
        self._record_failures = configured

    def _record_payload(self, payload):
        storage = self.storage
        if self._journal is not None:
            self._journal.ready(asdict(payload))
        self._record_counts[payload.event_id] = self._record_counts.get(payload.event_id, 0) + 1
        if self._return_result_observer is not None and payload.event_id not in self._observed_result_ids:
            self._return_result_observer(payload)
            self._observed_result_ids.add(payload.event_id)
        failures = self._record_failures.get(payload.item_id)
        if failures and failures[0]:
            failures[0] -= 1
            raise sqlite3.OperationalError("임시 저장 전 오류: 결과는 아직 DB에 확정되지 않았습니다.")
        event = storage.record_item_result(**asdict(payload))
        if failures and failures[1]:
            failures[1] -= 1
            raise sqlite3.OperationalError("임시 저장 후 응답 유실: DB 기록 여부를 재확인해야 합니다.")
        if self._journal is not None:
            self._journal.recorded(payload.event_id)
        return event

    def execute(self, plan, detection_results, *, now, options=SimulationOptions(), physical_plan=None):
        storage = self.storage
        require_time(now, "now")
        detection_results = tuple(detection_results)
        signature = (plan, detection_results, options, physical_plan)
        key = (plan.request.session_id, plan.request.task_id)
        if key in self._retry_commands and key not in self._completed:
            raise SelectionError(Code.EVENT_CONFLICT, "이미 사용한 재시도 ID입니다.")
        if key in self._completed:
            previous_signature, report = self._completed[key]
            if previous_signature != signature:
                raise SelectionError(Code.EVENT_CONFLICT, "이미 시도한 작업 ID의 내용을 바꿀 수 없습니다.")
            return report  # Preserve event IDs/times; never simulate the return twice.
        pending = set(plan.target_item_ids) & set(self.pending_record_item_ids)
        if pending:
            status = OperationStatus(Code.STORAGE_ERROR, "미저장 반환 결과가 있어 새 반환 대신 기록을 먼저 재시도해야 합니다.")
            return SimulationReport(status, False, True, (), (), plan.target_item_ids,
                                    tuple(Issue(status.code, status.message, i) for i in plan.target_item_ids if i in pending))
        observation_plan = physical_plan if physical_plan is not None else plan
        if physical_plan is not None:
            # Only this executor's own position journal can authorize a changed
            # observation location. Business snapshots/version tokens stay intact.
            if (replace(physical_plan, targets=plan.targets) != plan
                    or len(physical_plan.targets) != len(plan.targets)):
                raise SelectionError(Code.INVALID_REQUEST, "인식 위치 외의 선정 정보를 바꿀 수 없습니다.")
            with closing(sqlite3.connect(storage.db_path)) as db:
                for original, physical in zip(plan.targets, physical_plan.targets):
                    if replace(physical, location=original.location) != original:
                        raise SelectionError(Code.INVALID_REQUEST, "반환 대상·버전은 원래 선정과 같아야 합니다.")
                    row = db.execute("SELECT current_location,needs_restore,restore_location FROM drawer_physical_positions WHERE item_id=?",
                                     (original.item_id,)).fetchone()
                    if (row is None or row[0] != physical.location
                            or (physical.location != original.location and (row[1] != 1 or row[2] != original.location))):
                        raise SelectionError(Code.STALE_STATE, "인식 위치가 임시 이동 기록과 다릅니다.")
        gate = combine_results(observation_plan, detection_results)
        if gate.status.success:
            # Check again at the attempted execution time, not just at scan time.
            gate = combine_results(observation_plan, (
                (query, assess_detection(query, DetectionBatch(check.status, check.usable_observations), now=now))
                for query, check in detection_results
            ))
        if not gate.status.success:
            status = OperationStatus(gate.status.code,
                                     "통합 판정 실패로 임시 반환·결과 기록을 생략했습니다. " + gate.status.message)
            pending = tuple(dict.fromkeys((*plan.target_item_ids, *gate.unresolved_item_ids)))
            return SimulationReport(status, False, True, (), (), pending, gate.issues)

        require_text(options.target_location, "target_location")
        overrides = {}
        for override in options.outcomes:
            if override.item_id not in plan.target_item_ids or override.item_id in overrides:
                raise SelectionError(Code.INVALID_REQUEST, "실행 결과 설정에 대상 외 ID 또는 중복 ID가 있습니다.")
            if override.outcome not in ("SUCCESS", "FAILED_UNCHANGED", "UNKNOWN"):
                raise SelectionError(Code.INVALID_REQUEST, "지원하지 않는 시뮬레이션 결과입니다.")
            if not isinstance(override.reason, str):
                raise SelectionError(Code.INVALID_REQUEST, "실패 사유는 문자열이어야 합니다.")
            if override.outcome != "SUCCESS":
                require_text(override.reason, "reason")
            overrides[override.item_id] = override

        from lockerbot_storage import StorageError

        try:
            current = {i["item_id"]: i for i in storage.list_items(plan.user_id, stored_only=False)}
        except (StorageError, sqlite3.Error) as exc:
            status = _storage_error_status(exc)
            return SimulationReport(status, False, True, (), (), plan.target_item_ids,
                                    (Issue(status.code, status.message),))
        for item in plan.targets:
            row = current.get(item.item_id)
            if (row is None or row["owner_id"] != plan.user_id or row["status"] != "STORED"
                    or row["location"] != item.location or row["updated_at"] != item.updated_at):
                status = OperationStatus(Code.STALE_STATE, "선정 후 물품 상태가 바뀌어 임시 반환을 보류했습니다.")
                return SimulationReport(status, False, True, (), (), plan.target_item_ids,
                                        (Issue(status.code, status.message, item.item_id),))
            if datetime.fromisoformat(item.updated_at) > now:
                raise SelectionError(Code.STALE_STATE, "실행 시각이 물품 관측 시각보다 이전입니다.")

        recorded, issues = [], []
        stop_code = None
        for index, item in enumerate(plan.targets):
            override = overrides.get(item.item_id, OutcomeOverride(item.item_id, "SUCCESS"))
            identity = json.dumps([plan.request.session_id, plan.request.task_id,
                                   plan.user_id, item.item_id], ensure_ascii=False)
            event_id = "sim-return-" + uuid5(NAMESPACE_URL, identity).hex
            if self._journal is not None:
                self._journal.begin(event_id=event_id, user_id=plan.user_id, item_id=item.item_id,
                                    task_id=plan.request.task_id)
            self._return_counts[item.item_id] = self._return_counts.get(item.item_id, 0) + 1
            payload = SimulatedItemResult(
                event_id,
                plan.user_id, item.item_id, "RETURN", override.outcome, options.target_location,
                now.astimezone(timezone.utc) + timedelta(microseconds=index + 1),
                item.updated_at, override.reason,
            )
            if self._journal is not None:
                self._journal.ready(asdict(payload))
            try:
                self._record_payload(payload)
                record_status = OperationStatus(Code.OK, "임시 DB에 물품별 결과를 기록했습니다.")
            except (StorageError, sqlite3.Error) as exc:
                record_status = _storage_error_status(exc)
            recorded.append(RecordedSimulationResult(payload, record_status))
            if not record_status.success:
                issues.append(Issue(record_status.code, record_status.message, item.item_id))
                stop_code = record_status.code
                break  # A persistence error must never trigger another simulated movement.
            if payload.outcome != "SUCCESS":
                code = Code.STATE_UNKNOWN if payload.outcome == "UNKNOWN" else Code.EXECUTION_FAILED
                issues.append(Issue(code, payload.reason, item.item_id))
            if payload.outcome == "UNKNOWN":
                stop_code = Code.STATE_UNKNOWN
                break  # Keep earlier successes; do not act on remaining items after uncertainty.

        completed = tuple(r.result.item_id for r in recorded
                          if r.record_status.success and r.result.outcome == "SUCCESS")
        unresolved = tuple(i for i in plan.target_item_ids if i not in completed)
        attempted = {r.result.item_id for r in recorded}
        for item_id in unresolved:
            if item_id not in attempted:
                issues.append(Issue(stop_code or Code.STATE_UNKNOWN,
                                    "앞선 결과로 후속 임시 반환을 보류했습니다.", item_id))
        if stop_code is not None:
            code = stop_code
        elif unresolved:
            code = Code.PARTIAL_FAILURE if completed else Code.EXECUTION_FAILED
        else:
            code = Code.OK
        message = ("임시 반환 및 물품별 DB 기록을 완료했습니다." if code == Code.OK
                   else "임시 반환 또는 결과 기록을 완료하지 못한 물품이 있습니다.")
        if plan.request.task_type == "CHECK_OUT" and any(
                i.kind == "ACCESS_CARD" and i.item_id in unresolved for i in plan.targets):
            message += " 필수 출입증 반환이 미완료입니다."
        report = SimulationReport(OperationStatus(code, message), bool(recorded), False,
                                  tuple(recorded), completed, unresolved, tuple(issues))
        if recorded:
            self._completed[key] = (signature, report)
        return report

    def _lineage(self, key):
        """Recover the original target set and latest recorded attempt per item."""
        chain = []
        while True:
            if key not in self._completed and key not in self._retry_commands:
                raise SelectionError(Code.NOT_FOUND, "같은 임시 실행부에서 수행한 작업을 찾지 못했습니다.")
            chain.append(key)
            if key not in self._retry_links:
                break
            key = self._retry_links[key]
        root_plan = self._completed[chain[-1]][0][0]
        latest = {}
        for attempt_key in reversed(chain):
            if attempt_key in self._completed:
                plan = self._completed[attempt_key][0][0]
                report = self._completed[attempt_key][1]
                for result in report.item_results:
                    latest[result.result.item_id] = (plan, result)
        return root_plan, latest

    def retry(self, session_id, parent_task_id, *, retry_task_id, observe, now,
              options=SimulationOptions()):
        """Retry only persisted FAILED_UNCHANGED outcomes, with fresh observations.

        observe(retry_plan) returns new (DetectionQuery, DetectionCheck) pairs.
        The root target set comes from this executor's recorded attempt, never
        from a caller-supplied list or report. Replay of a retry ID is a no-op.
        """
        storage = self.storage
        require_time(now, "now")
        for field, value in (("session_id", session_id), ("parent_task_id", parent_task_id),
                             ("retry_task_id", retry_task_id)):
            require_text(value, field)
        parent_key, key = (session_id, parent_task_id), (session_id, retry_task_id)
        command = (parent_key, options)
        if key in self._retry_commands:
            previous_command, report = self._retry_commands[key]
            if previous_command != command:
                raise SelectionError(Code.EVENT_CONFLICT, "같은 재시도 ID의 부모 작업·결과 설정이 다릅니다.")
            return report
        if key in self._completed or key == parent_key:
            raise SelectionError(Code.EVENT_CONFLICT, "새 재시도에는 새로운 작업 ID가 필요합니다.")
        root, latest = self._lineage(parent_key)
        completed = tuple(i for i in root.target_item_ids if i in latest
                          and latest[i][1].record_status.success
                          and latest[i][1].result.outcome == "SUCCESS")
        pending = tuple(i for i in root.target_item_ids if i not in completed)

        def finish(attempt, targets=()):
            merged = dict(latest)
            for item in attempt.item_results:
                merged[item.result.item_id] = (root, item)
            status, done, unresolved, issues = _workflow_summary(root, merged, attempt)
            report = RetryReport(retry_task_id, parent_task_id, status, attempt, tuple(targets),
                                 completed, done, unresolved, tuple(issues))
            self._retry_links[key] = parent_key
            self._retry_commands[key] = (command, report)
            return report

        from lockerbot_storage import StorageError

        try:
            current = {i["item_id"]: i for i in storage.list_items(root.user_id, stored_only=False)}
        except (StorageError, sqlite3.Error) as exc:
            status = _storage_error_status(exc)
            return finish(SimulationReport(status, False, True, (), (), pending,
                                           (Issue(status.code, status.message),)))
        for item_id in completed:
            payload = latest[item_id][1].result
            row = current.get(item_id)
            if (row is None or row["status"] != "ON_TRAY" or row["owner_id"] != root.user_id
                    or row["location"] != payload.target_location
                    or row["updated_at"] != payload.occurred_at.isoformat(timespec="microseconds")):
                status = OperationStatus(Code.STALE_STATE, "이미 성공한 물품의 DB 상태가 바뀌어 재시도를 보류했습니다.")
                return finish(SimulationReport(status, False, True, (), (), pending,
                                               (Issue(status.code, status.message, item_id),)))
        if not pending:
            status = OperationStatus(Code.OK, "모든 대상이 이미 성공하여 재시도하지 않았습니다.")
            return finish(SimulationReport(status, False, False, (), (), (), ()))
        for item_id in pending:
            previous = latest.get(item_id)
            if previous is None or not previous[1].record_status.success or previous[1].result.outcome != "FAILED_UNCHANGED":
                code = (previous[1].record_status.code if previous and not previous[1].record_status.success
                        else Code.STATE_UNKNOWN)
                status = OperationStatus(code, "위치 불명·미시도·저장 미확인 결과는 자동 재시도하지 않습니다.")
                return finish(SimulationReport(status, False, True, (), (), pending,
                                               (Issue(code, status.message, item_id),)))
            old_plan, recorded = previous
            old_item = next(i for i in old_plan.targets if i.item_id == item_id)
            row = current.get(item_id)
            if (row is None or row["owner_id"] != root.user_id or row["status"] != "STORED"
                    or row["location"] != old_item.location or row["updated_at"] != old_item.updated_at):
                status = OperationStatus(Code.STALE_STATE, "실패 후 물품 상태가 바뀌어 재선정이 필요합니다.")
                return finish(SimulationReport(status, False, True, (), (), pending,
                                               (Issue(status.code, status.message, item_id),)))
            try:
                history = storage.item_history(item_id)
            except (StorageError, sqlite3.Error) as exc:
                status = _storage_error_status(exc)
                return finish(SimulationReport(status, False, True, (), (), pending,
                                               (Issue(status.code, status.message, item_id),)))
            if not history or history[-1]["event_id"] != recorded.result.event_id:
                status = OperationStatus(Code.STALE_STATE, "실패 이후의 새로운 결과 이력이 있어 재선정이 필요합니다.")
                return finish(SimulationReport(status, False, True, (), (), pending,
                                               (Issue(status.code, status.message, item_id),)))
            if now <= recorded.result.occurred_at:
                raise SelectionError(Code.STALE_STATE, "재시도 시각은 이전 결과 시각보다 늦어야 합니다.")
        if any(override.item_id not in pending for override in options.outcomes):
            raise SelectionError(Code.INVALID_REQUEST, "재시도 결과 설정에는 실패한 물품만 지정할 수 있습니다.")
        request = replace(root.request, task_id=retry_task_id, include_item_ids=(), exclude_item_ids=())
        retry_plan = replace(root, request=request, planned_at=now,
                             targets=tuple(ItemSnapshot.from_record(current[i]) for i in pending),
                             skipped=(), issues=())
        checks = tuple(observe(retry_plan))
        for query, check in checks:
            for item in check.usable_observations:
                if item.item_id in pending and item.grasp_pose.observed_at <= latest[item.item_id][1].result.occurred_at:
                    raise SelectionError(Code.STALE_STATE, "재시도에는 이전 실행 결과 이후의 새 관측이 필요합니다.")
        attempt = self.execute(retry_plan, checks, now=now, options=options)
        return finish(attempt, pending)

    def retry_records(self, session_id, task_id, *, request_id):
        """Resend only unacknowledged original payloads; never call execute/retry.

        Keep event_id, occurred_at, expected_updated_at and all other fields
        unchanged. A committed record whose response was lost is deduplicated by
        the existing Storage API before its current-state/token validation.
        """
        _ = self.storage
        for field, value in (("session_id", session_id), ("task_id", task_id), ("request_id", request_id)):
            require_text(value, field)
        key, command_key = (session_id, task_id), (session_id, request_id)
        if command_key in self._record_retry_commands:
            previous_key, report = self._record_retry_commands[command_key]
            if previous_key != key:
                raise SelectionError(Code.EVENT_CONFLICT, "같은 기록 재시도 요청 ID에 다른 작업을 지정할 수 없습니다.")
            return report
        if key not in self._completed:
            raise SelectionError(Code.NOT_FOUND, "보존된 반환 결과가 있는 작업을 찾지 못했습니다.")
        signature, original = self._completed[key]
        plan = signature[0]
        records, retried = [], []
        skipped = tuple(r.result.event_id for r in original.item_results if r.record_status.success)
        from lockerbot_storage import StorageError

        for previous in original.item_results:
            if previous.record_status.success:
                records.append(previous)
                continue
            try:
                self._record_payload(previous.result)
                status = OperationStatus(Code.OK, "원본 결과를 그대로 재전송하여 DB 기록을 확인했습니다.")
            except (StorageError, sqlite3.Error) as exc:
                status = _storage_error_status(exc)
            recorded = RecordedSimulationResult(previous.result, status)
            records.append(recorded)
            retried.append(recorded)
        updated = _report_after_records(plan, original, records) if retried else original
        self._completed[key] = (signature, updated)
        # Cached movement-retry replies must reflect a subsequently acknowledged result.
        for retry_key, (command, old_report) in list(self._retry_commands.items()):
            root, latest = self._lineage(retry_key)
            attempt = self._completed[retry_key][1] if retry_key in self._completed else old_report.attempt
            status, done, unresolved, issues = _workflow_summary(root, latest, attempt)
            self._retry_commands[retry_key] = (command, replace(old_report, status=status, attempt=attempt,
                                                              completed_item_ids=done,
                                                              unresolved_item_ids=unresolved, issues=issues))
        root, latest = self._lineage(key)
        workflow_status, done, unresolved, issues = _workflow_summary(root, latest, updated)
        pending = tuple(r.result.event_id for r in records if not r.record_status.success)
        if not pending:
            record_status = OperationStatus(Code.OK, "해당 시도의 모든 결과 기록을 확인했습니다.")
        else:
            successful_retries = any(r.record_status.success for r in retried)
            code = Code.PARTIAL_FAILURE if successful_retries else next(
                r.record_status.code for r in records if not r.record_status.success)
            record_status = OperationStatus(code, "아직 저장을 확인하지 못한 원본 결과가 있습니다.")
        # Acknowledging an old event is not proof that no later external change occurred.
        try:
            current = {i["item_id"]: i for i in self.storage.list_items(root.user_id, stored_only=False)}
            changed = tuple(i for i in done if i not in current or current[i]["status"] != "ON_TRAY"
                            or current[i]["location"] != latest[i][1].result.target_location
                            or current[i]["updated_at"] != latest[i][1].result.occurred_at.isoformat(timespec="microseconds"))
            if changed:
                workflow_status = OperationStatus(Code.STALE_STATE, "기록은 확인했지만 이후 물품 상태가 바뀌었습니다.")
                issues = (*issues, *(Issue(Code.STALE_STATE, workflow_status.message, i) for i in changed))
        except (StorageError, sqlite3.Error) as exc:
            workflow_status = _storage_error_status(exc)
            issues = (*issues, Issue(workflow_status.code, workflow_status.message))
        report = RecordRetryReport(request_id, task_id, workflow_status, record_status, updated,
                                   tuple(retried), skipped, pending, done, unresolved, tuple(issues))
        self._record_retry_commands[command_key] = (key, report)
        return report
