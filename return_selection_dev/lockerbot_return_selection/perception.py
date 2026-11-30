"""FIND_ITEMS request planning and fake perception; no robot or DB writes."""

from dataclasses import dataclass
from datetime import datetime, timedelta
import math

from .selection import Code, Issue, OperationStatus, SelectionError, require_time


@dataclass(frozen=True)
class DetectionQuery:
    session_id: str
    task_id: str
    location_id: str
    target_item_ids: tuple[str, ...]
    timeout_seconds: float
    mode: str = "FIND_ITEMS"


@dataclass(frozen=True)
class Pose:
    frame_id: str
    observed_at: datetime
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]


@dataclass(frozen=True)
class Observation:
    detection_id: str
    item_id: str
    label: str
    confidence: float
    grasp_pose: Pose
    pose_valid: bool
    valid_until: datetime
    occluded: bool = False


@dataclass(frozen=True)
class DetectionBatch:
    status: OperationStatus
    items: tuple[Observation, ...] = ()
    missing_item_ids: tuple[str, ...] = ()


@dataclass(frozen=True)
class DetectionCheck:
    status: OperationStatus
    usable_observations: tuple[Observation, ...]
    issues: tuple[Issue, ...]
    missing_item_ids: tuple[str, ...]


def detection_queries(plan):
    """Group confirmed stored targets by opaque DB location ID.

    No guessing from last_confirmed_location; no FIND_ITEMS with empty targets.
    Caller opens the drawer/moves the camera before requesting actual perception.
    """
    groups = {}
    for item in plan.targets:
        groups.setdefault(item.location, []).append(item.item_id)
    return tuple(DetectionQuery(plan.request.session_id, plan.request.task_id, location,
                                tuple(ids), plan.request.timeout_seconds)
                 for location, ids in groups.items())


def mock_detection(query, *, now, missing_item_ids=(), failure_code=None):
    """Return synthetic poses in metres. This function never executes a motion."""
    require_time(now, "now")
    if query.mode != "FIND_ITEMS" or not query.target_item_ids:
        raise SelectionError(Code.INVALID_REQUEST, "FIND_ITEMS의 대상 ID가 필요합니다.")
    if not set(missing_item_ids) <= set(query.target_item_ids):
        raise SelectionError(Code.INVALID_REQUEST, "누락 ID는 요청 대상에 포함되어야 합니다.")
    if failure_code is not None:
        code = Code(failure_code)
        if code in (Code.OK, Code.PARTIAL_FAILURE, Code.NOT_FOUND):
            raise SelectionError(Code.INVALID_REQUEST, "failure_code는 전체 인식 실패 코드여야 합니다.")
        return DetectionBatch(OperationStatus(code, "임시 데이터: 인식 실패"), (),
                              query.target_item_ids)
    missing = tuple(i for i in query.target_item_ids if i in missing_item_ids)
    observations = tuple(
        Observation(f"mock:{query.task_id}:{item_id}", item_id, "mock_item", 0.99,
                    Pose("mock_camera_frame", now, (0.10 + index * 0.05, 0.0, 0.30),
                         (0.0, 0.0, 0.0, 1.0)),
                    True, now + timedelta(seconds=5))
        for index, item_id in enumerate(query.target_item_ids) if item_id not in missing
    )
    code = (Code.OK if not missing else
            Code.PARTIAL_FAILURE if observations else Code.NOT_FOUND)
    return DetectionBatch(OperationStatus(code, "임시 데이터: 물품 탐색 결과"), observations, missing)


def _pose_problem(item, now):
    pose = item.grasp_pose
    if item.pose_valid is not True or item.occluded is not False:
        return "유효한 비중첩 집기 자세가 필요합니다."
    if not isinstance(pose.frame_id, str) or not pose.frame_id.strip():
        return "관측 좌표계가 없습니다."
    try:
        require_time(pose.observed_at, "observed_at")
        require_time(item.valid_until, "valid_until")
    except SelectionError as exc:
        return str(exc)
    if (pose.observed_at.timestamp() <= 0 or pose.observed_at > now
            or now >= item.valid_until or item.valid_until <= pose.observed_at):
        return "관측 시각이 잘못되었거나 관측 유효 기간이 지났습니다."
    if len(pose.position) != 3 or len(pose.orientation) != 4:
        return "위치·자세의 차원이 잘못되었습니다."
    numbers = (*pose.position, *pose.orientation, item.confidence)
    if not all(isinstance(n, (int, float)) and not isinstance(n, bool) and math.isfinite(n)
               for n in numbers):
        return "관측에 유한하지 않은 수치가 있습니다."
    if not 0 <= item.confidence <= 1:
        return "인식 신뢰도는 0~1이어야 합니다."
    if not math.isclose(sum(n*n for n in pose.orientation), 1.0, abs_tol=1e-5):
        return "단위 쿼터니언이 필요합니다."
    return ""


def assess_detection(query, batch, *, now):
    """Check item association and observation freshness, not TF/IK/reachability.

    Even OK is only a perception check; no ExecuteTask.Result/ItemResult is made.
    """
    require_time(now, "now")
    expected = set(query.target_item_ids)
    if (query.mode != "FIND_ITEMS" or not expected
            or len(expected) != len(query.target_item_ids)):
        raise SelectionError(Code.INVALID_REQUEST, "잘못된 FIND_ITEMS 요청입니다.")
    if len(set(batch.missing_item_ids)) != len(batch.missing_item_ids):
        raise SelectionError(Code.INVALID_REQUEST, "누락 ID가 중복되었습니다.")
    if not set(batch.missing_item_ids) <= expected:
        raise SelectionError(Code.INVALID_REQUEST, "다른 요청의 누락 ID가 포함되어 있습니다.")
    if batch.status.code not in (Code.OK, Code.NOT_FOUND, Code.PARTIAL_FAILURE):
        return DetectionCheck(batch.status, (),
                              tuple(Issue(batch.status.code, batch.status.message, i)
                                    for i in query.target_item_ids), query.target_item_ids)
    associated, detection_ids = {}, set()
    for item in batch.items:
        if not item.detection_id or item.detection_id in detection_ids:
            raise SelectionError(Code.INVALID_REQUEST, "관측 ID가 없거나 중복되었습니다.")
        detection_ids.add(item.detection_id)
        if not item.item_id:
            continue  # A label alone is never an individual DB identity.
        if item.item_id not in expected:
            raise SelectionError(Code.INVALID_REQUEST, "요청하지 않은 물품의 관측 결과입니다.")
        if item.item_id in associated:
            raise SelectionError(Code.INVALID_REQUEST, "하나의 물품 ID에 관측이 중복 연결되었습니다.")
        associated[item.item_id] = item
    missing = tuple(i for i in query.target_item_ids if i not in associated)
    if set(missing) != set(batch.missing_item_ids):
        raise SelectionError(Code.INVALID_REQUEST, "관측 목록과 missing_item_ids가 일치하지 않습니다.")
    if ((batch.status.code == Code.OK and missing)
            or (batch.status.code == Code.NOT_FOUND and associated)
            or (batch.status.code == Code.NOT_FOUND and not missing)):
        raise SelectionError(Code.INVALID_REQUEST, "탐색 상태 코드와 관측·누락 목록이 모순됩니다.")
    issues, usable = [], []
    for item_id in query.target_item_ids:
        if item_id in missing:
            issues.append(Issue(Code.NOT_FOUND, "현재 영상에서 대상 물품을 찾지 못했습니다.", item_id))
            continue
        item = associated[item_id]
        problem = _pose_problem(item, now)
        if problem:
            issues.append(Issue(Code.POSE_INVALID, problem, item_id))
        else:
            usable.append(item)
    if not issues and batch.status.code != Code.OK:
        # Upstream can report a partial failure even when all IDs are associated.
        # Preserve that failure rather than silently upgrading it to OK.
        issues.append(Issue(batch.status.code, batch.status.message))
    if not issues:
        status = OperationStatus(Code.OK, "관측 확인 완료. TF·작업 범위·실물 반환 확인은 별도입니다.")
    else:
        codes = {issue.code for issue in issues}
        code = next(iter(codes)) if len(codes) == 1 and not usable else Code.PARTIAL_FAILURE
        status = OperationStatus(code, "일부 관측을 사용할 수 없습니다.")
    return DetectionCheck(status, tuple(usable), tuple(issues), missing)
