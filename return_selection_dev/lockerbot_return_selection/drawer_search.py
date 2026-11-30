"""Two-level drawer search simulation with temporary moves and exact restoration.

The existing items/item_events remain final business records. The small local
physical-position table tracks actual simulated placement during temporary moves.
TEMP_MOVE_ITEM/RESTORE_ITEM never create fake STORE/RETURN business events.
"""

from dataclasses import dataclass, replace
from contextlib import contextmanager
from datetime import timedelta
import json
import sqlite3

from .assessment import combine_results
from .locations import drawer_details
from .perception import assess_detection, DetectionBatch, DetectionQuery
from .search_input import MockSearchInput, validate_search_views
from .selection import Code, OperationStatus, SelectionError
from .simulation import SimulationOptions
from .teaching import RobotTeaching, camera_name


@dataclass(frozen=True)
class DrawerSearchReport:
    status: OperationStatus
    execution: object
    steps: tuple[dict, ...]
    restore_required_item_ids: tuple[str, ...]
    positions: tuple[dict, ...]
    position_record_pending_item_ids: tuple[str, ...] = ()
    view_restore_required_locations: tuple[str, ...] = ()


class DrawerSearch:
    def __init__(self, executor, user_id, *, search_input=None, clock=None, teaching=None):
        input_teaching = getattr(search_input,"teaching",None)
        if teaching is None:
            teaching = input_teaching
        if teaching is not None and not isinstance(teaching,RobotTeaching):
            raise SelectionError(Code.INVALID_REQUEST,"검증된 RobotTeaching 설정이 필요합니다.")
        if input_teaching is not None and input_teaching != teaching:
            raise SelectionError(Code.INVALID_REQUEST,"수색과 카메라의 티칭 설정이 다릅니다.")
        self.teaching = teaching
        self.executor, self.user_id = executor, user_id
        self.search_input = search_input
        self.clock = clock
        self._view_restore_required_locations = ()
        self.steps = []
        with self.connection() as db:
            db.execute("""CREATE TABLE IF NOT EXISTS drawer_physical_positions (
                item_id TEXT PRIMARY KEY REFERENCES items(item_id),
                current_location TEXT, drawer_level INTEGER CHECK(drawer_level IN (1,2)),
                pose_json TEXT, needs_restore INTEGER NOT NULL DEFAULT 0 CHECK(needs_restore IN (0,1)),
                restore_location TEXT, restore_pose_json TEXT)""")
            for index, item in enumerate(executor.storage.list_items(user_id)):
                level = drawer_details(item["location"])["drawer_level"]
                pose = ({"frame_id": "mock_robot_base", "position": [0.20 + index * 0.04, 0.10, 0.15 * (level or 1)],
                         "orientation": [0.0, 0.0, 0.0, 1.0]} if item["location"] else None)
                db.execute("INSERT OR IGNORE INTO drawer_physical_positions(item_id,current_location,drawer_level,pose_json) VALUES(?,?,?,?)",
                           (item["item_id"], item["location"], level, json.dumps(pose)))
        executor.set_return_result_observer(self.note_return)

    @contextmanager
    def connection(self):
        db = sqlite3.connect(self.executor.storage.db_path)
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA foreign_keys=ON")
        try:
            with db:
                yield db
        finally:
            db.close()

    def positions(self):
        with self.connection() as db:
            return tuple({**dict(row), "in_drawer": (None if row["current_location"] is None else
                                                       row["current_location"].startswith("drawer:")),
                          "pose": json.loads(row["pose_json"]) if row["pose_json"] else None}
                         for row in db.execute("""SELECT p.* FROM drawer_physical_positions p
                             JOIN items i ON i.item_id=p.item_id
                             WHERE i.owner_id=? ORDER BY p.item_id""", (self.user_id,)))

    def note_return(self, result):
        if not any(step.get("event_id") == result.event_id for step in self.steps):
            self.steps.append({"operation": "RETURN_ITEM", "item_id": result.item_id,
                               "event_id": result.event_id,
                               "target_location": result.target_location, "outcome": result.outcome})
        if result.outcome == "FAILED_UNCHANGED":
            return
        with self.connection() as db:
            db.execute("UPDATE drawer_physical_positions SET current_location=?,drawer_level=NULL,pose_json=NULL WHERE item_id=?",
                       (result.target_location if result.outcome == "SUCCESS" else None, result.item_id))
            if result.outcome == "SUCCESS":
                db.execute("UPDATE drawer_physical_positions SET needs_restore=0,restore_location=NULL,restore_pose_json=NULL WHERE item_id=?",
                           (result.item_id,))

    def pending_position_records(self, execution):
        rows = {r["item_id"]:r for r in self.positions()}
        return tuple(r.result.item_id for r in execution.item_results if r.result.outcome == "SUCCESS"
                     and (rows[r.result.item_id]["current_location"] != r.result.target_location
                          or rows[r.result.item_id]["needs_restore"])) if execution is not None else ()

    def run(self, plan, search, *, now, options=SimulationOptions()):
        self.steps = []
        if plan.user_id != self.user_id:
            raise SelectionError(Code.OWNERSHIP_ERROR, "인증 사용자와 서랍 물품 소유자가 다릅니다.")
        if not plan.status.success:
            return DrawerSearchReport(plan.status, None, (), (), self.positions())
        if self._view_restore_required_locations:
            raise SelectionError(Code.STATE_UNKNOWN, "기본 카메라 관측 자세를 복구·확인하기 전에는 새 수색을 시작할 수 없습니다.")
        rows = {row["item_id"]: row for row in self.positions()}
        if set(rows) & set(self.executor.pending_record_item_ids):
            raise SelectionError(Code.STORAGE_ERROR, "새 수색 전에 미저장 반환 결과의 기록부터 재시도해야 합니다.")
        if any(row["needs_restore"] for row in rows.values()):
            raise SelectionError(Code.STATE_UNKNOWN, "먼저 원위치 복구가 필요한 물품을 확인해야 합니다.")
        blockers = search.get("blockers", {})
        view_angles = validate_search_views(search, plan.target_item_ids)
        if any(rows[i]["drawer_level"] is None for i in search.get("side_visible_at_degrees", {})):
            raise SelectionError(Code.INVALID_REQUEST, "측면 관측 대상은 층이 확인된 서랍 물품이어야 합니다.")
        if not set(search.get("missing_after_clear", [])) <= set(plan.target_item_ids):
            raise SelectionError(Code.INVALID_REQUEST, "재탐색 누락 ID는 반환 대상이어야 합니다.")
        for target_id, ids in blockers.items():
            if target_id not in plan.target_item_ids or rows[target_id]["drawer_level"] is None:
                raise SelectionError(Code.INVALID_REQUEST, "가림 대상은 층이 확인된 반환 대상이어야 합니다.")
            if len(set(ids)) != len(ids):
                raise SelectionError(Code.INVALID_REQUEST, "가림 후보가 중복되었습니다.")
            for item_id in ids:
                if (item_id not in rows or item_id == target_id
                        or rows[item_id]["current_location"] != rows[target_id]["current_location"]):
                    raise SelectionError(Code.INVALID_REQUEST, "가리는 물품은 같은 층의 다른 물품이어야 합니다.")
        def check_cycle(item_id, path):
            if item_id in path:
                raise SelectionError(Code.INVALID_REQUEST, "가림 관계가 순환합니다.")
            for blocker in blockers.get(item_id, []):
                check_cycle(blocker, path | {item_id})
        for item_id in blockers:
            check_cycle(item_id, set())
        for target in plan.targets:
            if rows[target.item_id]["current_location"] != target.location:
                raise SelectionError(Code.STALE_STATE, "현재 물품 위치가 선정 시점과 다릅니다.")
        temporary = search.get("temporary_location", "buffer:1")
        if temporary == options.target_location or temporary in {r["current_location"] for r in rows.values()}:
            raise SelectionError(Code.INVALID_REQUEST, "임시 위치는 기존 보관 위치·반환 트레이와 달라야 합니다.")
        opened = sorted({r["current_location"] for i, r in rows.items()
                         if i in plan.target_item_ids and r["drawer_level"] is not None})
        if self.teaching is not None:
            self.teaching.require(tuple(entry.name for entry in self.teaching.entries))
            self.teaching.require_return_workflow(opened,tray=options.target_location,
                                                 temporary=temporary,angles=view_angles)
        for location in opened:
            self.steps.append({"operation": "OPEN_DRAWER", "location": location, **drawer_details(location)})
        moved, execution = [], None
        status = OperationStatus(Code.OK, "수색 준비 완료")
        scanner = self.search_input if self.search_input is not None else MockSearchInput(search)
        current_views, tried_views = {}, set()
        scan_time = now

        def select_view(location, angle):
            select = getattr(scanner, "select_view", None)
            if not callable(select):
                return OperationStatus(Code.STATE_UNKNOWN, "측면 관측 select_view 연결이 없어 물품 이동 수색을 보류합니다.")
            # Even a failed camera move may have changed the view: require reset.
            current_views[location] = angle or current_views.get(location, 0)
            details = drawer_details(location)
            try:
                result = select(location, angle, now=scan_time)
            except (OSError, RuntimeError) as exc:
                result = OperationStatus(Code.STATE_UNKNOWN, f"카메라 관측 자세 이동 응답을 확인하지 못했습니다: {exc}")
            if not isinstance(result, OperationStatus):
                raise SelectionError(Code.INVALID_REQUEST, "관측 자세 이동은 OperationStatus를 반환해야 합니다.")
            self.steps.append({"operation": "MOVE_NAMED_POSE", "purpose": "CAMERA_VIEW",
                               "location": location, **details, "angle_degrees": angle,
                               "pose_name": camera_name(location,angle),
                               "simulated": True, "success": result.success, "status": result.code.name})
            if result.success:
                current_views[location] = angle
            return result

        try:
            # Two side scans per drawer, one reset scan, then one scan per item move.
            for index in range(len(rows) + len(opened) * (len(view_angles) + 1) + 2):
                scan_time = self.clock() if self.clock is not None else now + timedelta(microseconds=index)
                if scan_time >= now + timedelta(seconds=plan.request.timeout_seconds):
                    status = OperationStatus(Code.TIMEOUT, "서랍 수색 제한 시간을 초과했습니다.")
                    break
                current = {r["item_id"]: r for r in self.positions()}
                physical_plan = replace(plan, targets=tuple(
                    replace(t, location=current[t.item_id]["current_location"]) for t in plan.targets))
                scan = scanner.scan(physical_plan, tuple(current.values()), now=scan_time,
                                    moved_item_ids=tuple(moved))
                checked_at = self.clock() if self.clock is not None else scan_time
                if checked_at >= now + timedelta(seconds=plan.request.timeout_seconds):
                    status = OperationStatus(Code.TIMEOUT, "인식 응답 대기 중 수색 제한 시간을 초과했습니다.")
                    break
                checks = tuple((q, assess_detection(q, batch, now=checked_at)) for q, batch in scan.detections)
                gate = combine_results(physical_plan, checks)
                self.steps.append({"operation": "FIND_ITEMS", "stage": "SIDE_VIEW" if any(current_views.values()) else
                                   "BEFORE_CLEAR" if not moved else "AFTER_MOVE",
                                   "scope": "FULL_DRAWER_AND_TEMPORARY_POSITIONS", "scan_number": index + 1,
                                   "view_angles_degrees": dict(current_views),
                                   "occluded_item_ids": list(gate.unresolved_item_ids),
                                   "observed_at": scan_time.isoformat()})
                status = gate.status
                if any(o.grasp_pose.observed_at < scan_time for _, check in checks
                       for o in check.usable_observations):
                    status = OperationStatus(Code.STATE_UNKNOWN, "이동 이후 새로 관측한 대상 좌표가 필요합니다.")
                    break
                if status.success:
                    execution = self.executor.execute(plan, checks, now=checked_at, options=options,
                                                      physical_plan=physical_plan)
                    status = execution.status
                    break
                occluded = {o.item_id for _, batch in scan.detections for o in batch.items if o.occluded}
                # Missing/occluded targets may benefit from another view. Other
                # perception errors never authorize speculative object movement.
                if any(issue.code != Code.NOT_FOUND and not
                       (issue.code == Code.POSE_INVALID and issue.item_id in occluded) for issue in gate.issues):
                    break
                locations = sorted({current[i]["current_location"] for i in gate.unresolved_item_ids
                                    if i in current and current[i]["drawer_level"] is not None})
                next_view = next(((location, angle) for location in locations for angle in view_angles
                                  if (location, angle) not in tried_views), None)
                if next_view is not None:
                    tried_views.add(next_view)
                    status = select_view(*next_view)
                    if not status.success:
                        break
                    continue  # A successful camera move must be followed by a fresh scan.
                if any(current_views.values()):
                    for location in sorted(current_views):
                        if current_views[location]:
                            status = select_view(location, 0)
                            if not status.success:
                                break
                    if not status.success:
                        break
                    continue  # Never pick a blocker using a pre-camera-move observation.
                candidates = [c for c in scan.candidates if c.target_item_id in gate.unresolved_item_ids]
                if not candidates:
                    break
                candidate = candidates[0]
                item_id = candidate.observation.item_id
                original = current.get(item_id)
                target_location = rows[candidate.target_item_id]["current_location"]
                if (original is None or item_id in moved or item_id == candidate.target_item_id
                        or original["drawer_level"] is None or candidate.location_id != target_location
                        or original["current_location"] != candidate.location_id):
                    raise SelectionError(Code.INVALID_REQUEST, "수색 후보는 같은 서랍에서 현재 보이는 미이동 물품이어야 합니다.")
                query = DetectionQuery(plan.request.session_id, plan.request.task_id, candidate.location_id,
                                       (item_id,), plan.request.timeout_seconds)
                checked = assess_detection(query, DetectionBatch(OperationStatus(Code.OK, "수색 후보"),
                                                                (candidate.observation,)), now=checked_at)
                if not checked.status.success or candidate.observation.grasp_pose.observed_at < scan_time:
                    status = OperationStatus(Code.POSE_INVALID, "현재 수색에서 확인된 가림 물품의 집기 자세가 필요합니다.")
                    break
                if item_id in search.get("fail_temp_move_ids", []):
                    self.steps.append({"operation": "TEMP_MOVE_ITEM", "item_id": item_id, "success": False})
                    status = OperationStatus(Code.EXECUTION_FAILED, "가리는 물품의 임시 이동에 실패했습니다.")
                    break
                observed = candidate.observation.grasp_pose
                original_pose = {"frame_id": observed.frame_id, "position": list(observed.position),
                                 "orientation": list(observed.orientation)}
                # Restore the position measured immediately before picking, not a DB guess.
                rows[item_id] = {**original, "pose": original_pose, "pose_json": json.dumps(original_pose)}
                # Persist the restoration obligation before the simulated move starts.
                with self.connection() as db:
                    db.execute("UPDATE drawer_physical_positions SET needs_restore=1,restore_location=current_location,restore_pose_json=?,current_location=NULL,drawer_level=NULL WHERE item_id=?",
                               (json.dumps(original_pose), item_id))
                moved.append(item_id)
                temporary_pose = {"frame_id": "mock_robot_base", "position": [0.60 + index * 0.05, 0.2, 0.05],
                                  "orientation": [0.0, 0.0, 0.0, 1.0]}
                with self.connection() as db:
                    db.execute("UPDATE drawer_physical_positions SET current_location=?,pose_json=? WHERE item_id=?",
                               (temporary, json.dumps(temporary_pose), item_id))
                self.steps.append({"operation": "TEMP_MOVE_ITEM", "item_id": item_id, "success": True,
                                   "source_location": original["current_location"], "target_location": temporary,
                                   "original_pose": original_pose, "place_pose": temporary_pose})
        finally:
            for location in sorted(current_views):
                if current_views[location]:
                    select_view(location, 0)
            view_pending = tuple(location for location in sorted(current_views) if current_views[location])
            self._view_restore_required_locations = view_pending
            uncertain_return = bool(view_pending) or (execution is not None and
                               any(r.result.outcome == "UNKNOWN" for r in execution.item_results))
            returned = ({r.result.item_id for r in execution.item_results if r.result.outcome == "SUCCESS"}
                        if execution is not None else set())
            for item_id in reversed(moved):
                if item_id in returned:
                    continue  # A position-write failure cannot undo a confirmed return.
                if not next(r for r in self.positions() if r["item_id"] == item_id)["needs_restore"]:
                    continue  # It was also requested and has already been returned.
                original = rows[item_id]
                success = not uncertain_return and item_id not in search.get("fail_restore_ids", [])
                self.steps.append({"operation": "RESTORE_ITEM", "item_id": item_id, "success": success,
                                   "target_location": original["current_location"], "place_pose": original["pose"]})
                if success:
                    with self.connection() as db:
                        db.execute("UPDATE drawer_physical_positions SET current_location=?,drawer_level=?,pose_json=?,needs_restore=0,restore_location=NULL,restore_pose_json=NULL WHERE item_id=?",
                                   (original["current_location"], original["drawer_level"], original["pose_json"], item_id))
        positions = self.positions()
        position_pending = self.pending_position_records(execution)
        pending = tuple(r["item_id"] for r in positions if r["needs_restore"] and r["item_id"] not in returned)
        if view_pending:
            status = OperationStatus(Code.PARTIAL_FAILURE if execution is not None else Code.STATE_UNKNOWN,
                                     "기본 카메라 관측 자세 복구가 미완료여서 전체 성공·후속 동작을 보류합니다.")
        elif position_pending and not pending:
            status = OperationStatus(Code.STORAGE_ERROR, "반환은 끝났지만 위치 기록이 미완료입니다. 물품을 원복하지 말고 기록만 재시도하세요.")
        elif pending:
            status = OperationStatus(Code.STATE_UNKNOWN if status.code == Code.STATE_UNKNOWN else Code.PARTIAL_FAILURE,
                                     "원위치 복구가 미완료여서 전체 성공으로 처리하지 않습니다.")
        else:
            for location in reversed(opened):
                self.steps.append({"operation": "CLOSE_DRAWER", "location": location, **drawer_details(location)})
        return DrawerSearchReport(status, execution, tuple(self.steps), pending, positions, position_pending, view_pending)
