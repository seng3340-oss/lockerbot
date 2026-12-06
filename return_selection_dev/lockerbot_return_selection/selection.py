"""Select GO_OUT/CHECK_OUT targets using the existing ItemState contract.

An OK plan means selection succeeded, never that a physical return completed.
The verified identity is supplied by the task manager, not by ExecuteTask.Goal.
"""

from dataclasses import dataclass
from datetime import datetime
from enum import IntEnum
import math
from typing import Mapping


class Code(IntEnum):
    # lockerbot_interfaces/msg/OperationStatus.msg
    OK = 0
    INVALID_REQUEST = 1
    BUSY = 2
    SESSION_EXPIRED = 3
    QUESTION_EXPIRED = 4
    NOT_RECOGNIZED = 5
    IDENTITY_MISMATCH = 6
    NOT_FOUND = 7
    POSE_INVALID = 8
    TIMEOUT = 9
    CANCELLED = 10
    PARTIAL_FAILURE = 11
    EXECUTION_FAILED = 12
    STATE_UNKNOWN = 13
    EVENT_CONFLICT = 14
    STALE_STATE = 15
    STORAGE_ERROR = 16
    OWNERSHIP_ERROR = 17


@dataclass(frozen=True)
class OperationStatus:
    code: Code = Code.OK
    message: str = "반환 대상 선정을 마쳤습니다. 실제 반환 완료는 아닙니다."

    @property
    def success(self):
        return self.code == Code.OK


class SelectionError(ValueError):
    def __init__(self, code, message):
        self.code = Code(code)
        super().__init__(message)


def require_text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise SelectionError(Code.INVALID_REQUEST, f"{field}: 빈 문자열은 사용할 수 없습니다.")


def require_time(value, field):
    if not isinstance(value, datetime) or value.utcoffset() is None:
        raise SelectionError(Code.INVALID_REQUEST, f"{field}: 시간대가 있는 datetime이 필요합니다.")


@dataclass(frozen=True)
class AuthenticatedSession:
    session_id: str
    user_id: str
    expires_at: datetime
    verified: bool = False


@dataclass(frozen=True)
class ReturnRequest:
    session_id: str
    task_id: str
    task_type: str
    include_item_ids: tuple[str, ...] = ()
    exclude_item_ids: tuple[str, ...] = ()
    return_access_card: bool = False
    timeout_seconds: float = 30.0


@dataclass(frozen=True)
class ItemSnapshot:
    item_id: str
    owner_id: str
    name: str
    kind: str
    status: str
    location: str | None
    updated_at: str
    last_confirmed_status: str | None = None
    last_confirmed_location: str | None = None
    last_confirmed_at: str | None = None

    @classmethod
    def from_record(cls, record: Mapping):
        """Preserve updated_at verbatim for later expected_updated_at use."""
        return cls(**{key: record[key] for key in cls.__dataclass_fields__})


@dataclass(frozen=True)
class Issue:
    code: Code
    message: str
    item_id: str = ""


@dataclass(frozen=True)
class SkippedItem:
    item_id: str
    reason: str


@dataclass(frozen=True)
class ReturnPlan:
    request: ReturnRequest
    user_id: str
    planned_at: datetime
    targets: tuple[ItemSnapshot, ...]
    skipped: tuple[SkippedItem, ...]
    issues: tuple[Issue, ...]

    @property
    def target_item_ids(self):
        return tuple(item.item_id for item in self.targets)

    @property
    def blocked_item_ids(self):
        return tuple(issue.item_id for issue in self.issues if issue.item_id)

    @property
    def status(self):
        if not self.issues:
            return OperationStatus()
        codes = {issue.code for issue in self.issues}
        code = (next(iter(codes)) if len(codes) == 1 and not self.targets
                else Code.PARTIAL_FAILURE)
        return OperationStatus(code, "일부 반환 대상을 확인해야 합니다. 실제 반환은 수행하지 않았습니다.")


def validate_session(request, session, now):
    require_time(now, "now")
    require_time(session.expires_at, "session.expires_at")
    for field, value in (("session_id", request.session_id), ("task_id", request.task_id),
                         ("authenticated user_id", session.user_id)):
        require_text(value, field)
    if request.session_id != session.session_id:
        raise SelectionError(Code.IDENTITY_MISMATCH, "인증된 세션과 요청 세션이 다릅니다.")
    if session.verified is not True:
        raise SelectionError(Code.NOT_RECOGNIZED, "사용자 인증이 완료되지 않았습니다.")
    if now >= session.expires_at:
        raise SelectionError(Code.SESSION_EXPIRED, "인증 세션이 만료되었습니다.")


def validate_context(request, session, now):
    validate_session(request, session, now)
    if request.task_type not in ("GO_OUT", "CHECK_OUT", "RETRIEVE_ITEMS"):
        raise SelectionError(Code.INVALID_REQUEST, "외출(GO_OUT)·퇴근(CHECK_OUT)·물품 반환(RETRIEVE_ITEMS)만 지원합니다.")
    if type(request.return_access_card) is not bool:
        raise SelectionError(Code.INVALID_REQUEST, "return_access_card는 bool이어야 합니다.")
    if (isinstance(request.timeout_seconds, bool)
            or not isinstance(request.timeout_seconds, (int, float))
            or not math.isfinite(request.timeout_seconds) or request.timeout_seconds <= 0):
        raise SelectionError(Code.INVALID_REQUEST, "제한 시간은 유한한 양수여야 합니다.")
    for field in ("include_item_ids", "exclude_item_ids"):
        values = getattr(request, field)
        if not isinstance(values, (tuple, list)):
            raise SelectionError(Code.INVALID_REQUEST, f"{field}: ID 배열이 필요합니다.")
        for value in values:
            require_text(value, field)
        if len(set(values)) != len(values):
            raise SelectionError(Code.INVALID_REQUEST, f"{field}: 중복 ID가 있습니다.")
    if set(request.include_item_ids) & set(request.exclude_item_ids):
        raise SelectionError(Code.INVALID_REQUEST, "동일한 물품을 포함·제외할 수 없습니다.")


def select_return_targets(request, session, items, *, now):
    """Use a complete own-user snapshot (GetItems.stored_only must be false).

    UNKNOWN is a blocker when in scope. Non-stored required cards require review,
    including ON_TRAY: selecting targets does not confirm the user's receipt.
    Multiple registered cards are all selected; no arbitrary card is chosen.
    """
    validate_context(request, session, now)
    by_id = {}
    for item in items:
        for field in ("item_id", "owner_id", "name", "updated_at"):
            require_text(getattr(item, field), field)
        if item.owner_id != session.user_id:
            raise SelectionError(Code.OWNERSHIP_ERROR, "다른 사용자 소유의 물품이 포함되어 있습니다.")
        if item.item_id in by_id:
            raise SelectionError(Code.INVALID_REQUEST, "조회 결과에 중복 물품 ID가 있습니다.")
        if item.kind not in ("BELONGING", "ACCESS_CARD") or item.status not in (
                "STORED", "WITH_USER", "ON_TRAY", "UNKNOWN"):
            raise SelectionError(Code.INVALID_REQUEST, "지원하지 않는 물품 종류·상태입니다.")
        if item.status == "UNKNOWN":
            if item.location is not None:
                raise SelectionError(Code.INVALID_REQUEST, "UNKNOWN의 현재 위치는 NULL이어야 합니다.")
        else:
            require_text(item.location, "location")
        by_id[item.item_id] = item

    for item_id in (*request.include_item_ids, *request.exclude_item_ids):
        if item_id not in by_id:
            # The own-user API intentionally does not enumerate other users' IDs.
            raise SelectionError(Code.NOT_FOUND, f"본인 물품 목록에 없는 ID입니다: {item_id}")
        if by_id[item_id].kind == "ACCESS_CARD":
            raise SelectionError(Code.INVALID_REQUEST,
                                 "출입증은 포함·제외 배열이 아닌 별도 반환 정책으로 처리합니다.")

    include, exclude = set(request.include_item_ids), set(request.exclude_item_ids)
    needs_card = request.task_type == "CHECK_OUT" or (request.task_type != "RETRIEVE_ITEMS" and request.return_access_card)
    targets, skipped, issues = [], [], []
    if needs_card and not any(i.kind == "ACCESS_CARD" for i in by_id.values()):
        issues.append(Issue(Code.NOT_FOUND, "반환할 출입증 등록 정보를 찾지 못했습니다."))
    for item in sorted(by_id.values(), key=lambda i: i.item_id):
        card = item.kind == "ACCESS_CARD"
        if card and not needs_card:
            skipped.append(SkippedItem(
                item.item_id,
                "물품 반환 시 출입증 보관 유지" if request.task_type == "RETRIEVE_ITEMS" else "외출 시 출입증 보관 유지",
            ))
            continue
        if not card and (item.item_id in exclude or (include and item.item_id not in include)):
            skipped.append(SkippedItem(item.item_id, "사용자의 포함·제외 조건"))
            continue
        if item.status == "STORED":
            targets.append(item)
        elif item.status == "UNKNOWN" or card:
            issues.append(Issue(Code.STATE_UNKNOWN,
                                f"현재 상태({item.status})에서 반환 위치를 다시 확인해야 합니다.",
                                item.item_id))
        else:
            skipped.append(SkippedItem(item.item_id, f"보관 중이 아닌 물품: {item.status}"))
    return ReturnPlan(request, session.user_id, now, tuple(targets), tuple(skipped), tuple(issues))
