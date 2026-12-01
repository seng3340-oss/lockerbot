"""Inputs that the dialogue and Task Manager share for entry workflows."""

from dataclasses import dataclass
import math

from .selection import Code, SelectionError, require_text, validate_session
from .store_planning import StoreRequest, _validate as validate_store


BADGE_HANDOVER = "badge-handover:1"
ENTRY_TYPES = ("CHECK_IN", "RETURN")


def is_badge_slot(location):
    return isinstance(location, str) and location.startswith("badge-slot:")


@dataclass(frozen=True)
class EntryRequest:
    session_id: str
    task_id: str
    task_type: str
    item_ids: tuple[str, ...] = ()
    badge_item_id: str = ""
    badge_owner_id: str = ""
    capture_approved: bool = False
    timeout_seconds: float = 30.0

    def store_request(self, tray, item_ids=None):
        items = self.item_ids if item_ids is None else item_ids
        return StoreRequest(self.session_id, self.task_id, items, tray, self.timeout_seconds)


def validate_entry(request, session, now, preferences, tray):
    validate_session(request, session, now)
    if request.task_type not in ENTRY_TYPES:
        raise SelectionError(Code.INVALID_REQUEST, "출근 또는 복귀 요청이 필요합니다.")
    if not isinstance(request.item_ids, (list, tuple)):
        raise SelectionError(Code.INVALID_REQUEST, "트레이의 물품 ID 목록이 필요합니다.")
    if (type(request.timeout_seconds) not in (int, float)
            or not math.isfinite(request.timeout_seconds) or request.timeout_seconds <= 0):
        raise SelectionError(Code.INVALID_REQUEST, "제한 시간은 유한한 양수여야 합니다.")
    if request.item_ids or preferences:
        # Placement preferences may be supplied before the first tray scan.
        # They are applied only to items actually found in the tray.
        validate_store(request.store_request(tray, request.item_ids or tuple(preferences)),
                       session, now, preferences)
    if request.task_type == "CHECK_IN":
        require_text(request.badge_item_id, "badge_item_id")
        require_text(request.badge_owner_id, "badge_owner_id")
        if request.badge_owner_id != session.user_id:
            raise SelectionError(Code.IDENTITY_MISMATCH, "얼굴과 출입증 소유자가 일치하지 않습니다.")
        if request.capture_approved is not True:
            raise SelectionError(Code.INVALID_REQUEST, "출입증 수납 동의가 필요합니다.")
    elif request.badge_item_id or request.badge_owner_id or request.capture_approved:
        raise SelectionError(Code.INVALID_REQUEST, "복귀 요청에는 카드 인수 정보가 필요하지 않습니다.")
