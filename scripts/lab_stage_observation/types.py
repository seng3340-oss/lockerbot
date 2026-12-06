"""관측 계약. 길이는 mm, 자세는 BASE 기준 4×4 또는 XYZ/ZYZ 도, 시각은 monotonic 초.

초기 임계값은 오프라인 개발값이다. 파지 승인 조건 또는 현장 검증값이 아니다.
"""
from dataclasses import dataclass, field
from enum import Enum
import math
import numpy as np


class BudgetExceeded(TimeoutError):
    """관측 세션 자체 예산 초과. 장비/RPC TimeoutError와 구분한다."""


class Stop(str, Enum):
    FULFILLED = "observation_goal_fulfilled"
    PARTIAL = "partial_information"
    LIMIT = "time_or_visit_limit"
    NO_CANDIDATE = "no_feasible_candidate"
    ERROR = "sensor_transform_observation_error"
    CHANGED = "scene_changed"
    USER = "user_interrupted"


@dataclass(frozen=True)
class Policy:
    candidate_count: int = 8  # 기준 관측 제외 추가 후보 슬롯. 물리 각도/반지름은 제공하지 않는다.
    frames_per_view: int = 8
    min_fraction: float = .6  # 기존 스캐너와 동일한 5/8 안정 관측
    retries_per_view: int = 1  # 최초 촬영 외 추가 시도
    max_visits: int = 9  # 기준 포함, 실패 촬영 방문도 포함
    max_seconds: float = 90.
    capture_timeout_s: float = 15.
    max_age_s: float = 15.  # 기존 TrayPolicy와 같음. 모든 원자료 시각은 유지
    max_pose_skew_s: float = .25
    min_additional_views: int = 2
    retain_overview_history: bool = False  # 세션 중 배치 이력. 실제 파지의 15초 조건과 별도.
    duplicate_position_mm: float = 10.
    duplicate_rotation_deg: float = 3.
    grid_mm: float = 10.
    floor_tolerance_mm: float = 3.
    min_stage_coverage: float = .9
    min_item_coverage: float = .8
    stable_updates: int = 2
    small_gain_fraction: float = .02  # 전체 stage cell 수에 대한 새 확인 cell/표면/관계 단위
    scene_change_height_mm: float = 8.
    scene_change_cells: int = 3
    scene_change_fraction: float = .8
    association_mm: float = 30.  # 기존 scan_items merge_mm. 동일 물리점이라고 주장하지 않음
    same_face_angle_deg: float = 5.
    same_face_plane_mm: float = 3.
    max_gripper_occlusion: float = .35
    max_object_gripper_occlusion: float = 0.  # 관측된 관심 물품의 예상 가림 허용 비율
    movement_weight: float = .25
    unknown_gripper_penalty: float = .3

    def __post_init__(self):
        for name, value in vars(self).items():
            if name == "retain_overview_history":
                if type(value) is not bool:
                    raise ValueError("retain_overview_history: true/false가 필요합니다.")
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{name}: 유한한 수가 필요합니다.")
            if value < 0:
                raise ValueError(f"{name}: 음수를 허용하지 않습니다.")
        for name in ("candidate_count", "frames_per_view", "max_visits", "stable_updates", "min_additional_views", "scene_change_cells"):
            if not isinstance(getattr(self, name), int) or getattr(self, name) < 1:
                raise ValueError(f"{name}: 양의 정수가 필요합니다.")
        if not isinstance(self.retries_per_view, int):
            raise ValueError("retries_per_view: 정수가 필요합니다.")
        for name in ("min_fraction", "min_stage_coverage", "min_item_coverage", "small_gain_fraction", "max_gripper_occlusion", "scene_change_fraction"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"{name}: 0 초과 1 이하 비율이어야 합니다.")
        if self.max_object_gripper_occlusion > 1.:
            raise ValueError("max_object_gripper_occlusion: 0~1 비율이어야 합니다.")
        for name in ("grid_mm", "max_seconds", "capture_timeout_s", "max_age_s", "max_pose_skew_s",
                     "duplicate_position_mm", "duplicate_rotation_deg", "association_mm"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name}: 0보다 커야 합니다.")
        if self.min_additional_views < 2:
            raise ValueError("기준 관측 외 서로 다른 추가 시점 최소 2개가 필요합니다.")
        if self.frames_per_view < 8 or self.min_fraction < .6:
            raise ValueError("기존 8프레임/0.6 안정성 조건을 완화할 수 없습니다.")
        if self.max_age_s > 15.:
            raise ValueError("기존 관측 유효시간 15초를 늘릴 수 없습니다.")


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self):
        if (self.width <= 0 or self.height <= 0 or self.fx <= 0 or self.fy <= 0
                or not np.isfinite(list(vars(self).values())).all()):
            raise ValueError("카메라 내부 파라미터가 유효하지 않습니다.")


@dataclass(frozen=True)
class Detection:
    local_id: str  # 해당 프레임 안의 instance ID, 종류와 구분
    label: str
    mask: np.ndarray
    confidence: float


@dataclass(frozen=True)
class Frame:
    frame_id: str
    captured_at: float
    capture_interval: tuple[float, float]
    pose_at: float
    flange_pose: tuple  # 실제 촬영 당시 flange XYZ/ZYZ 도, TCP가 아님
    intrinsics: Intrinsics
    depth_mm: np.ndarray
    detections: tuple[Detection, ...]
    stationary: bool
    gripper_mask: np.ndarray | None = None
    gripper_source: str = ""  # None/출처 없음은 가림 미검증
    interpolated_mask: np.ndarray | None = None
    rgb: np.ndarray | None = None
    exposure_sync_verified: bool = False
    timestamp_source: str = "host_read_interval_or_unspecified"
    raw_detections: tuple[Detection, ...] = ()
    detection_decisions: tuple[tuple[str,str], ...] = ()
    scan_settings: dict = field(default_factory=dict)
    sensor_metadata: dict = field(default_factory=dict)  # SDK raw 시각/도메인/노출·host/pose 브래킷


@dataclass(frozen=True)
class Surface:
    frame_id: str
    local_id: str
    label: str
    observed_at: float
    center: np.ndarray
    points: np.ndarray
    normal: np.ndarray | None
    plane_center: np.ndarray | None
    rms_mm: float | None
    depth_fraction: float
    boundary: np.ndarray
    stage_cells: frozenset[int]
    stable: bool = False
    reason: str = ""  # 현재 완성본의 표면 조건 거부 사유도 보존


@dataclass(frozen=True)
class View:
    observation_id: str
    candidate_id: str
    frames: tuple[Frame, ...]
    camera_poses: tuple[np.ndarray, ...]
    points_base: tuple[np.ndarray, ...]
    valid_depth: tuple[np.ndarray, ...]
    surfaces: tuple[Surface, ...]
    cells: dict[int, str]  # observed / empty / unknown. unknown은 free space가 아님
    heights_mm: dict[int, float]
    relations: tuple[tuple[str, str | None], ...]
    relations_known: bool
    calibration_source: str
    settings: dict
    issues: tuple[str, ...] = ()

    @property
    def observed_at(self):
        return max(f.captured_at for f in self.frames)


@dataclass(frozen=True)
class Candidate:
    candidate_id: str
    camera_pose: np.ndarray  # T_base_camera, 실측 stage 기준 외부 설정
    intrinsics: Intrinsics
    target_joints: tuple | None = None
    via_joints: tuple = ()  # 검증된 분할 구간을 표현. 180° 규칙은 없음
    gripper_mask: np.ndarray | None = None
    gripper_source: str = ""
    source: str = ""
    aim_point_base_mm: tuple | None = None


@dataclass(frozen=True)
class Current:
    camera_pose: np.ndarray
    joints: tuple
    observed_at: float
    phase: str = "observing"  # grasping 상태에서는 관측 이동 불가


@dataclass(frozen=True)
class Feasibility:
    """실제 시작/목표에 연결한 검사 결과. validation_scope로 검사의 범위를 구분한다.

    checks: ik, fk, joint_limits, continuity, wrist, swept_path, exit_path, tool_clearance.
    full_route는 모든 항목, native_controller는 원본의 IK/FK/관절 검사만 요구한다.
    native_controller는 형상/케이블/중간 경로 검증을 주장하지 않는다.
    """
    start_joints: tuple
    checked_at: float
    checks: dict[str, bool]
    source: str
    reason: str = ""
    offline_only: bool = False
    candidate_id: str = ""
    start_camera_pose: np.ndarray | None = None
    target_camera_pose: np.ndarray | None = None
    target_joints: tuple | None = None
    via_joints: tuple = ()
    validation_scope: str = "full_route"

    def matches(self, current, candidate):
        """후보 비교용 경로 증거 연결 확인. 이동 허가는 아니다."""
        scopes = {"full_route": {"ik", "fk", "joint_limits", "continuity", "wrist", "swept_path", "exit_path", "tool_clearance"},
                  "native_controller": {"ik", "fk", "joint_limits"}}
        if self.validation_scope not in scopes:
            return False
        required = scopes[self.validation_scope]
        bound = (self.candidate_id == candidate.candidate_id and self.start_camera_pose is not None
                 and self.target_camera_pose is not None and self.target_joints is not None
                 and candidate.target_joints is not None
                 and np.shape(self.start_camera_pose) == np.shape(self.target_camera_pose) == (4, 4)
                 and np.allclose(self.start_camera_pose, current.camera_pose, atol=1e-6)
                 and np.allclose(self.target_camera_pose, candidate.camera_pose, atol=1e-6)
                 and np.shape(self.target_joints) == np.shape(candidate.target_joints) == (6,)
                 and np.allclose(self.target_joints, candidate.target_joints, atol=1e-6)
                 and self.via_joints == candidate.via_joints)
        return (bound and bool(self.source) and required <= self.checks.keys()
                and all(self.checks[k] is True for k in required)
                and len(self.start_joints) == len(current.joints) == 6
                and np.allclose(self.start_joints, current.joints, atol=1e-6))

    def complete(self, current, now, max_skew, candidate):
        """이동 직전에는 경로 연결과 검사 결과의 최신성을 함께 확인한다."""
        return self.matches(current, candidate) and 0 <= now - self.checked_at <= max_skew


@dataclass(frozen=True)
class Ranked:
    candidate: Candidate
    score: float
    expected_gain: float
    movement_cost: float
    occlusion: float | None
    evidence: Feasibility | None
    reasons: tuple[str, ...]


@dataclass
class Track:
    track_id: str
    label: str
    samples: list[tuple[str, Surface]] = field(default_factory=list)
    representative: tuple[str, Surface] | None = None
    selection_reason: str = ""
    ambiguous: bool = False
    face_conflict: bool = False


@dataclass(frozen=True)
class Result:
    status: Stop
    reason: str
    scene: object
    events: tuple[dict, ...]
    visits: int
    valid_views: int
    requires_pregrasp_recheck: bool = True  # 기존 파지의 승인을 대신하지 않는다.
