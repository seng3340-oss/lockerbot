"""Replaceable input for drawer search. No ROS node, speech or CV implementation.

An integration adapter implements scan() and returns fresh DetectionBatch values
plus currently visible top-object candidates. DB positions are search hints only.
"""

from dataclasses import dataclass, replace
from typing import Protocol

from .perception import Observation, Pose, detection_queries, mock_detection, DetectionQuery
from .selection import Code, OperationStatus, SelectionError


def validate_search_views(search, known_item_ids):
    angles = search.get("view_angles_degrees", [45, 60])
    if (not isinstance(angles, list) or not angles
            or any(type(a) is not int or a not in (45, 60) for a in angles)
            or len(set(angles)) != len(angles)):
        raise SelectionError(Code.INVALID_REQUEST, "view_angles_degrees는 45·60 중 중복 없는 비어 있지 않은 배열이어야 합니다.")
    failures = search.get("fail_view_angles_degrees", [])
    if (not isinstance(failures, list)
            or any(type(a) is not int or a not in (0, *angles) for a in failures)
            or len(set(failures)) != len(failures)):
        raise SelectionError(Code.INVALID_REQUEST, "fail_view_angles_degrees는 설정한 측면 각도 또는 원래 관측 자세(0)여야 합니다.")
    visible = search.get("side_visible_at_degrees", {})
    if (not isinstance(visible, dict) or not set(visible) <= set(known_item_ids)
            or any(type(a) is not int or a not in (45, 60) for a in visible.values())):
        raise SelectionError(Code.INVALID_REQUEST, "side_visible_at_degrees는 대상 물품 ID와 45·60 각도의 매핑이어야 합니다.")
    return tuple(angles)


@dataclass(frozen=True)
class SearchCandidate:
    target_item_id: str
    location_id: str
    observation: Observation


@dataclass(frozen=True)
class SearchScan:
    detections: tuple  # (DetectionQuery, DetectionBatch) pairs for ALL plan targets
    candidates: tuple[SearchCandidate, ...] = ()


class SearchInput(Protocol):
    def select_view(self, location_id, angle_degrees, *, now) -> OperationStatus:
        """Await a calibrated camera viewpoint; 0 restores the default view.

        Integration may delegate to the robot's existing MOVE_NAMED_POSE action.
        An angle is a viewpoint label, never a raw robot joint command.
        """
        ...

    def scan(self, plan, positions, *, now, moved_item_ids) -> SearchScan:
        """Rescan the open drawers and any temporary positions in the plan."""
        ...


class MockSearchInput:
    """JSON-only replacement; blockers are ordered search candidates, not CV."""

    def __init__(self, search):
        self.search = search
        self.view_angles = {}

    def select_view(self, location_id, angle_degrees, *, now):
        if angle_degrees in self.search.get("fail_view_angles_degrees", []):
            return OperationStatus(Code.EXECUTION_FAILED, "임시 카메라 관측 자세 이동 실패")
        self.view_angles[location_id] = angle_degrees
        return OperationStatus(Code.OK, "임시 카메라 관측 자세 이동 완료")

    @staticmethod
    def _pose(observation, row, now):
        pose = row["pose"]
        if pose is None:
            return replace(observation, pose_valid=False)
        return replace(observation, grasp_pose=Pose(pose["frame_id"], now,
                       tuple(pose["position"]), tuple(pose["orientation"])))

    def scan(self, plan, positions, *, now, moved_item_ids):
        rows = {r["item_id"]: r for r in positions}
        moved = set(moved_item_ids)
        blockers = self.search.get("blockers", {})
        remaining = {target: [i for i in ids if i not in moved] for target, ids in blockers.items()}
        missing = set(self.search.get("missing_after_clear", []))
        for item_id, ids in remaining.items():
            reveal_angle = self.search.get("side_visible_at_degrees", {}).get(item_id)
            angle = self.view_angles.get(rows[item_id]["current_location"], 0)
            if ids and (reveal_angle is None or angle < reveal_angle):
                missing.add(item_id)
        detections = []
        for query in detection_queries(plan):
            batch = mock_detection(query, now=now,
                                   missing_item_ids=tuple(i for i in query.target_item_ids if i in missing))
            batch = replace(batch, items=tuple(self._pose(o, rows[o.item_id], now) for o in batch.items))
            detections.append((query, batch))
        candidates = []
        for target in plan.target_item_ids:
            ids = remaining.get(target, [])
            if not ids:
                continue
            item_id = ids[0]
            # A hidden object cannot itself be picked as a visible top object.
            if remaining.get(item_id):
                continue
            location = rows[item_id]["current_location"]
            query = DetectionQuery(plan.request.session_id, plan.request.task_id, location,
                                   (item_id,), plan.request.timeout_seconds)
            observation = self._pose(mock_detection(query, now=now).items[0], rows[item_id], now)
            candidates.append(SearchCandidate(target, location, observation))
        return SearchScan(tuple(detections), tuple(candidates))
