"""Read-only storage preparation for registered belongings confirmed on a tray.

No STORE result, reservation, robot motion or database mutation is produced here.
Empty placement slots and tray observations are supplied by a replaceable caller.
"""

from contextlib import closing
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import sqlite3

from .locations import drawer_details
from .perception import DetectionQuery, Observation, Pose, assess_detection, _pose_problem
from .selection import Code, Issue, ItemSnapshot, OperationStatus, SelectionError, require_text, require_time


@dataclass(frozen=True)
class StoreRequest:
    session_id: str
    task_id: str
    item_ids: tuple[str, ...]
    source_location: str = "tray:1"
    timeout_seconds: float = 30.0


@dataclass(frozen=True)
class PlacementSlot:
    slot_id: str
    location_id: str
    place_pose: Pose
    verified_empty: bool
    valid_until: datetime


@dataclass(frozen=True)
class StoreTarget:
    item: ItemSnapshot
    observation: Observation
    slot: PlacementSlot


@dataclass(frozen=True)
class StorePlan:
    request: StoreRequest
    user_id: str
    planned_at: datetime
    targets: tuple[StoreTarget, ...]
    issues: tuple[Issue, ...]

    @property
    def status(self):
        if not self.issues:
            return OperationStatus(Code.OK, "수납 준비 확인 통과. 실제 수납·DB 상태 변경은 수행하지 않았습니다.")
        codes = {i.code for i in self.issues}
        code = next(iter(codes)) if len(codes) == 1 else Code.PARTIAL_FAILURE
        return OperationStatus(code, "수납 준비에 미확인 항목이 있어 실행할 수 없습니다.")

    @property
    def ready_for_execution(self):
        return self.status.success and len(self.targets) == len(self.request.item_ids)

    def planned_steps(self):
        """Only a complete plan may describe motion; this never executes it."""
        if not self.ready_for_execution:
            return ()
        steps = []
        for location in sorted({t.slot.location_id for t in self.targets}):
            steps.append({"operation":"OPEN_DRAWER", "location":location, **drawer_details(location)})
            for target in self.targets:
                if target.slot.location_id != location:
                    continue
                steps.append({"operation":"STORE_ITEM", "item_id":target.item.item_id,
                              "source_location":self.request.source_location, "target_location":location,
                              "slot_id":target.slot.slot_id, "pick_pose":target.observation.grasp_pose,
                              "place_pose":target.slot.place_pose,
                              "observation_valid_until":min(target.observation.valid_until,target.slot.valid_until),
                              "expected_updated_at":target.item.updated_at})
            steps.append({"operation":"CLOSE_DRAWER", "location":location, **drawer_details(location)})
        return tuple(steps)


def _validate(request, session, now, preferred_levels):
    require_time(now,"now")
    require_time(session.expires_at,"session.expires_at")
    for name,value in (("session_id",request.session_id),("task_id",request.task_id),
                       ("user_id",session.user_id),("source_location",request.source_location)):
        require_text(value,name)
    if request.session_id != session.session_id:
        raise SelectionError(Code.IDENTITY_MISMATCH,"인증 세션과 수납 요청 세션이 다릅니다.")
    if session.verified is not True:
        raise SelectionError(Code.NOT_RECOGNIZED,"사용자 인증이 필요합니다.")
    if now >= session.expires_at:
        raise SelectionError(Code.SESSION_EXPIRED,"인증 세션이 만료되었습니다.")
    if not request.source_location.startswith("tray:"):
        raise SelectionError(Code.INVALID_REQUEST,"현재 수납 준비는 확인된 트레이 물품만 지원합니다.")
    if (not isinstance(request.item_ids,(tuple,list)) or not request.item_ids
            or any(not isinstance(i,str) or not i.strip() for i in request.item_ids)
            or len(set(request.item_ids)) != len(request.item_ids)):
        raise SelectionError(Code.INVALID_REQUEST,"수납할 개별 물품 ID를 중복 없이 지정하세요.")
    if (isinstance(request.timeout_seconds,bool) or not isinstance(request.timeout_seconds,(int,float))
            or not math.isfinite(request.timeout_seconds) or request.timeout_seconds <= 0):
        raise SelectionError(Code.INVALID_REQUEST,"수납 제한 시간은 유한한 양수여야 합니다.")
    if (not isinstance(preferred_levels,dict) or not set(preferred_levels) <= set(request.item_ids)
            or any(type(level) is not int or level not in (1,2) for level in preferred_levels.values())):
        raise SelectionError(Code.INVALID_REQUEST,"희망 층은 요청 물품 ID별 1 또는 2로 지정하세요.")


def plan_storage(storage, request, session, tray_batch, slots, *, now, preferred_levels=None):
    """Check identity/state/observations, then choose distinct confirmed empty slots.

    Slot clearance is caller-supplied evidence, not inferred from an empty DB or
    absent detections. Placement feasibility, TF and robot execution remain separate.
    """
    preferred_levels = {} if preferred_levels is None else preferred_levels
    _validate(request,session,now,preferred_levels)  # Before any DB lookup.
    from lockerbot_storage import StorageError, UnknownReferenceError
    try:
        rows = {r["item_id"]:r for r in storage.list_items(session.user_id,stored_only=False)}
        physical = {}
        path = getattr(storage,"db_path",None)
        if isinstance(path,Path):
            with closing(sqlite3.connect(path.as_uri()+"?mode=ro",uri=True)) as db:
                if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='drawer_physical_positions'").fetchone():
                    physical = {r[0]:(r[1],r[2]) for r in db.execute(
                        "SELECT item_id,current_location,needs_restore FROM drawer_physical_positions")}
    except UnknownReferenceError as exc:
        raise SelectionError(Code.NOT_FOUND,str(exc)) from exc
    except (StorageError,sqlite3.Error) as exc:
        raise SelectionError(Code.STORAGE_ERROR,str(exc)) from exc

    query = DetectionQuery(request.session_id,request.task_id,request.source_location,
                           tuple(request.item_ids),request.timeout_seconds)
    checked = assess_detection(query,tray_batch,now=now)
    issues = list(checked.issues)
    observations = {o.item_id:o for o in checked.usable_observations}
    eligible = []
    for item_id in request.item_ids:
        row = rows.get(item_id)
        if row is None:
            issues.append(Issue(Code.NOT_FOUND,"본인에게 등록된 물품을 확인하지 못했습니다.",item_id))
            continue
        position = physical.get(item_id)
        if position and (position[1] or position[0] != row["location"]):
            issues.append(Issue(Code.STATE_UNKNOWN,"물리 위치와 최종 기록이 달라 먼저 복구·확인이 필요합니다.",item_id))
        elif row["kind"] != "BELONGING":
            issues.append(Issue(Code.INVALID_REQUEST,"출입증은 별도 보관 흐름에서 처리해야 합니다.",item_id))
        elif row["status"] != "ON_TRAY" or row["location"] != request.source_location:
            issues.append(Issue(Code.STATE_UNKNOWN,"요청 트레이에 놓인 물품인지 확인해야 합니다.",item_id))
        elif item_id in observations:
            if observations[item_id].grasp_pose.observed_at < datetime.fromisoformat(row["updated_at"]):
                issues.append(Issue(Code.STALE_STATE,"트레이 상태 갱신 이후의 새 관측이 필요합니다.",item_id))
            else:
                eligible.append(item_id)

    available, seen_ids, seen_positions = [], set(), set()
    for slot in slots:
        require_text(slot.slot_id,"slot_id")
        details = drawer_details(slot.location_id)
        if details["drawer_level"] is None or type(slot.verified_empty) is not bool:
            raise SelectionError(Code.INVALID_REQUEST,"수납 위치에는 명시적인 서랍 층과 빈 위치 확인 여부가 필요합니다.")
        if slot.slot_id in seen_ids:
            raise SelectionError(Code.INVALID_REQUEST,"수납 위치 ID가 중복되었습니다.")
        seen_ids.add(slot.slot_id)
        observation = Observation("slot:"+slot.slot_id,slot.slot_id,"placement",1.0,
                                  slot.place_pose,True,slot.valid_until)
        problem = _pose_problem(observation,now)
        if problem:
            issues.append(Issue(Code.POSE_INVALID,f"수납 위치 {slot.slot_id}: {problem}"))
            continue
        key = (slot.location_id,slot.place_pose.frame_id,tuple(slot.place_pose.position))
        if key in seen_positions:
            raise SelectionError(Code.INVALID_REQUEST,"서로 다른 수납 위치의 좌표가 중복되었습니다.")
        seen_positions.add(key)
        if slot.verified_empty:
            available.append(slot)

    available.sort(key=lambda s:(s.location_id,s.slot_id))
    assigned = {}
    # Honor explicit floor requirements first; default items use the remaining slots.
    for item_id in sorted(eligible,key=lambda i:(i not in preferred_levels,request.item_ids.index(i))):
        level = preferred_levels.get(item_id)
        slot = next((s for s in available if level is None or drawer_details(s.location_id)["drawer_level"] == level),None)
        if slot is None:
            issues.append(Issue(Code.NOT_FOUND,"요청 층에 확인된 빈 수납 위치가 부족합니다.",item_id))
            continue
        available.remove(slot)
        assigned[item_id] = StoreTarget(ItemSnapshot.from_record(rows[item_id]),observations[item_id],slot)
    return StorePlan(request,session.user_id,now,tuple(assigned[i] for i in request.item_ids if i in assigned),tuple(issues))
