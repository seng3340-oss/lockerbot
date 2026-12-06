"""트레이 모듈 공용 자료형. 위치는 BASE mm, 회전은 열벡터 회전행렬/ZYZ 도.

관측/계산 모듈은 ROS와 장비를 열지 않는다. 아래 판정 여유값은 카메라 검증 전
초기값이며 실물 검증 결과로 오인하지 않는다. 물품 치수는 사용자가 확인한 실측값.
"""
from dataclasses import dataclass
import numpy as np


DIMENSIONS_MM = {
    "candy_can": (40., 76., 20.), "car_key": (40., 83., 17.),
    "ear_phone_case": (54., 54., 22.), "lip_balm": (18., 75., 18.),
}


@dataclass(frozen=True)
class TrayPolicy:
    plane_tolerance_mm: float = 3.
    plane_fraction: float = .65
    dimension_tolerance: float = .25
    support_tolerance_mm: float = 4.
    flat_angle_deg: float = 3.  # 이전 기울기 단독 분기 값 보관. 현재는 이 값만으로 겹침 확정 안 함.
    overlap_area_mm2: float = 12.
    pose_spread_mm: float = 5.
    pose_spread_deg: float = 5.
    cloud_stride: int = 2
    min_coverage: float = .6
    max_plan_age_seconds: float = 15.
    rearrange_seconds: float = 120.
    additional_requests: int = 2
    max_items: int = 4


@dataclass(frozen=True)
class SurfaceSample:
    label: str
    center: np.ndarray  # 기존 _mask_point 방식의 대표점
    points: np.ndarray  # 유효 깊이를 픽셀마다 역투영한 BASE 점군
    ray_origin: np.ndarray
    boundary_rays: np.ndarray  # BASE 방향벡터. 이동 성분을 더하지 않는다.
    hits: int = 1
    normal_spread_deg: float = 0.
    position_spread_mm: float = 0.
    axis_spread_deg: float = 0.
    width_spread_mm: float = 0.
    boundary_points: np.ndarray | None = None  # 같은 RGB 외곽 픽셀의 실측 BASE 깊이. 무효 깊이는 NaN.
    closing_axis_deg: float | None = None  # 원본 짧은 축/교시 기준으로 선택한 BASE 닫힘 방향.


@dataclass(frozen=True)
class TrayObservation:
    items: tuple[SurfaceSample, ...]
    points: np.ndarray
    point_labels: np.ndarray
    observed_at: float
    coverage: float
    issues: tuple[str, ...] = ()
    unlabelled_foreground: bool = False
    retry_reason: str = ""  # 마지막 깊이 누락 등: 사용자 재배치 전에 자동 재관측
    detected_labels: tuple[str, ...] = ()  # 깊이 성공과 별개로 충분한 프레임에서 탐지된 종류
    scan_detections: list | None = None  # 같은 8프레임에서 실제 scan_items()가 반환한 원래 객체
    scan_error: str = ""  # 평면 파지 오류는 정상 수납 분기에서 그대로 보류한다.
    tray_plane: tuple | None = None  # 같은 관측의 빈 트레이 점으로 얻은 기준면. 기존 파지 바닥값은 변경하지 않음.
    overlap_detected: bool | None = None  # 실시간 스캔의 겹침 전용 선행 판정. False면 기존 수납에 바로 인계.
    overlap_relations: tuple[tuple[str, str | None], ...] = ()  # 같은 관계가 충분한 프레임에서 확인됨. None=숨은 하부.
    method: str = "center_normal"  # 선택 실험 방식. 자동 변경하지 않는다.


@dataclass(frozen=True)
class ItemPose:
    label: str
    top: np.ndarray
    normal: np.ndarray  # BASE에서 물체 바깥쪽(위쪽)
    closing: np.ndarray
    width: float
    length: float
    thickness: float
    vertices: np.ndarray  # 윗면 4점, 바닥 4점
    footprint: np.ndarray
    rms_mm: float
    observed_width_mm: float = 0.
    size_method: str = "depth"
    size_diagnostic: dict | None = None


@dataclass(frozen=True)
class TrayAnalysis:
    state: str  # clear / overlap / uncertain
    poses: dict[str, ItemPose]
    candidates: tuple[str, ...]
    labels: tuple[str, ...]
    reason: str = ""


@dataclass(frozen=True)
class GraspPlan:
    label: str
    approach: tuple
    pick: tuple
    lift: tuple
    aligned: tuple
    opening_mm: float
    width_mm: float
    depth_mm: float
    object_in_tcp: np.ndarray
    stored_vertices: np.ndarray  # aligned TCP에 대한 BASE 상대좌표
    footprint: np.ndarray  # aligned TCP에 대한 BASE XY 상대좌표
    observation_time: float


@dataclass(frozen=True)
class TrayResult:
    stored: tuple[str, ...] = ()
    deferred: tuple[str, ...] = ()
    complete: bool = False
    reason: str = ""
    failed: tuple[str, ...] = ()
    # 기존 다섯 위치 인자의 의미를 유지한다. 관측 중단과 정상 부분 수납은 별개다.
    stop_status: str | None = None
    auto_recovery_allowed: bool = True
    # 원 장면/시점 자료에 대한 참조다. 통합 자료를 단일 시점으로 바꾸거나 시각을 갱신하지 않는다.
    observation_result: object | None = None
    observation_history: tuple = ()

    def item_failures(self):
        """최신 run_session의 실패 목록으로 명시적으로 변환한다(성공 기록을 생성하지 않는다)."""
        labels=tuple(dict.fromkeys((*self.failed,*self.deferred)))
        return labels or (() if self.complete else ("물품",))


class TrayUncertain(ValueError):
    """파지 전 재배치할 수 있는 계산/관측 불확실성. 이동 실패 예외와 구분한다."""


class TrayScanTimeout(RuntimeError):
    """원본 스캔 4회 시간 초과. 물품 재배치가 아닌 기술적 관측 오류."""


class TrayReobserve(TrayUncertain):
    """일시적 관측 문제. 기존 스캔처럼 최대 4회 관측 후 재배치 여부를 판단한다."""


class TrayPlanExpired(TrayReobserve):
    """계산/접근 중 관측 기한 만료. 사용자 재배치 횟수에 포함하지 않는다."""
