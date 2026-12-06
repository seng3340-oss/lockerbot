"""teaching 운영 영역 기준 격자와 카메라/플랜지/TCP 변환. ROS·카메라 생성 없음."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from card_tracker.track_card import transform_points, load_calibration


def rigid(matrix):
    a = np.asarray(matrix, float)
    if (a.shape != (4, 4) or not np.isfinite(a).all()
            or not np.allclose(a[3], [0, 0, 0, 1])
            or not np.allclose(a[:3, :3].T @ a[:3, :3], np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(a[:3, :3]), 1., atol=1e-4)):
        raise ValueError("유효한 mm 강체 변환 4×4가 필요합니다.")
    return a


def pose_matrix(pose):
    p = np.asarray(pose, float)
    if p.shape != (6,) or not np.isfinite(p).all():
        raise ValueError("BASE XYZ mm/ZYZ 도 6개가 필요합니다.")
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler("ZYZ", p[3:], degrees=True).as_matrix()
    m[:3, 3] = p[:3]
    return m


def camera_pose(flange, calibration):
    return pose_matrix(flange) @ rigid(calibration)


def flange_for_camera(target_camera, calibration):
    return rigid(target_camera) @ np.linalg.inv(rigid(calibration))


def tcp_for_camera(target_camera, calibration, flange_tcp):
    # flange_tcp는 grip의 전체 6D 강체 변환. 250 mm 상수를 다시 더하지 않는다.
    return flange_for_camera(target_camera, calibration) @ rigid(flange_tcp)


def transform_directions(vectors, flange, calibration):
    return np.asarray(vectors) @ camera_pose(flange, calibration)[:3, :3].T


def different(first, second, position_mm, rotation_deg):
    a, b = rigid(first), rigid(second)
    distance = np.linalg.norm(a[:3, 3] - b[:3, 3])
    angle = np.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())
    return distance >= position_mm or angle >= rotation_deg


def validate_surface_reference(record):
    """명시 측정 평면의 형식만 확인한다. 좌표나 실측 출처를 만들어내지 않는다."""
    if not isinstance(record,dict) or not isinstance(record.get("source"),str) or not record["source"].strip():
        raise ValueError("상판 평면에는 측정 출처가 필요합니다.")
    point = np.array(record.get("point_base_mm"),float,copy=True)
    normal = np.array(record.get("normal_base"),float,copy=True)
    if (point.shape != (3,) or normal.shape != (3,) or not np.isfinite([point,normal]).all()
            or np.linalg.norm(normal)<1e-8):
        raise ValueError("상판 평면의 Base 점(mm)/방향 벡터가 필요합니다.")
    normal = normal/np.linalg.norm(normal)
    if normal[2]<.9:
        raise ValueError("상판 평면의 위쪽 법선 방향을 확인하세요.")
    point.flags.writeable=False;normal.flags.writeable=False
    return dict(point_base_mm=point,normal_base=normal,source=record["source"])


@dataclass(frozen=True)
class Stage:
    corners: np.ndarray  # 순환 순서, 운영 영역 Base XYZ mm 4개
    observation_center: np.ndarray  # 경로 기준점. 기하학적 중심과 구분
    source: str
    grid_mm: float = 10.
    physical_boundary_confirmed: bool = False
    physical_corners: np.ndarray | None = None
    surface_reference: dict | None = None  # 명시 측정 상판. 운영 경계/관측 중심을 변경하지 않는다.

    def __post_init__(self):
        c = np.array(self.corners, float, copy=True)
        center = np.array(self.observation_center, float, copy=True)
        if (c.shape != (4, 3) or center.shape != (3,) or not np.isfinite(c).all()
                or not np.isfinite(center).all() or not self.source or not 0 < self.grid_mm <= 250.):
            raise ValueError("teaching 운영 영역, 지정 관측 중심, 출처, 유효 격자 크기가 필요합니다.")
        u, v = c[1] - c[0], c[3] - c[0]
        if (np.linalg.norm(u) < 1. or np.linalg.norm(v) < 1.
                or abs(u @ v) > .01 * np.linalg.norm(u) * np.linalg.norm(v)
                or not np.allclose(c[2], c[0] + u + v, atol=2.)):
            raise ValueError("운영 영역은 유효한 사각형이어야 합니다. 모델 영역 자동 축소 금지.")
        normal = np.cross(u, v)
        normal /= np.linalg.norm(normal)
        if normal[2] < .9:
            raise ValueError("상판 모서리 순서/평면 방향을 확인하세요(위쪽 법선).")
        if abs((center - c[0]) @ normal) > 2.:
            raise ValueError("관측 중심은 상판 평면에 있어야 합니다.")
        if self.physical_boundary_confirmed and self.physical_corners is None:
            raise ValueError("실물 경계 확인에는 별도의 실측 좌표가 필요합니다.")
        if self.surface_reference is not None:
            object.__setattr__(self,"surface_reference",validate_surface_reference(self.surface_reference))
        for a in (c, center):
            a.flags.writeable = False
        object.__setattr__(self, "corners", c)
        object.__setattr__(self, "observation_center", center)

    @classmethod
    def from_teaching(cls, teaching, source, grid_mm=10., *, surface_reference=None):
        # 호출부가 전달한 teaching이 유일한 운영 좌표 우선권을 가진다.
        a, b = (np.asarray(teaching[n]["tcp"][:3], float)
                for n in ("tray_corner_a", "tray_corner_b"))
        center = np.asarray(teaching["tray_pick_axis"]["tcp"][:3], float)
        if a.shape != (3,) or b.shape != (3,) or abs(a[2] - b[2]) > 2.:
            raise ValueError("기존 teaching의 두 모서리/기준 높이를 확인하세요.")
        low, high = np.minimum(a[:2], b[:2]), np.maximum(a[:2], b[:2])
        z = min(a[2], b[2])  # 기존 모듈과 같은 기준 Z. 작업대 상대 +10을 추가하지 않는다.
        corners = np.array([[*low, z], [high[0], low[1], z],
                            [*high, z], [low[0], high[1], z]])
        reference = teaching.get("tray_surface_reference",surface_reference)
        return cls(corners, center, source, grid_mm, surface_reference=reference)

    @property
    def basis(self):
        u, v = self.corners[1] - self.corners[0], self.corners[3] - self.corners[0]
        u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        return np.column_stack((u, v, np.cross(u, v)))

    @property
    def surface_origin(self):
        return self.corners[0] if self.surface_reference is None else self.surface_reference["point_base_mm"]

    @property
    def surface_normal(self):
        return self.basis[:,2] if self.surface_reference is None else self.surface_reference["normal_base"]

    def heights(self, points):
        return (np.asarray(points)-self.surface_origin)@self.surface_normal

    @property
    def geometric_center(self):
        return self.corners.mean(axis=0)

    @property
    def shape(self):
        return tuple(int(np.ceil(np.linalg.norm(self.corners[i] - self.corners[0]) / self.grid_mm)) for i in (1, 3))

    @property
    def grid(self):
        nx, ny = self.shape
        # 마지막 잘린 셀의 중심도 실측 경계 안에 둔다.
        lengths = [np.linalg.norm(self.corners[i] - self.corners[0]) for i in (1, 3)]
        axes = [(np.arange(n) * self.grid_mm + np.minimum((np.arange(n) + 1) * self.grid_mm, l)) / 2
                for n, l in zip((nx, ny), lengths)]
        x, y = np.meshgrid(*axes, indexing="ij")
        local = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
        return local @ self.basis.T + self.corners[0]

    def local(self, points):
        return (np.asarray(points) - self.corners[0]) @ self.basis

    def cell_ids(self, points):
        local = self.local(points)
        nx, ny = self.shape
        ij = np.floor(local[:, :2] / self.grid_mm).astype(int)
        lengths = np.array([np.linalg.norm(self.corners[i] - self.corners[0]) for i in (1, 3)])
        inside = ((local[:, :2] >= 0).all(axis=1) & (local[:, :2] < lengths).all(axis=1))
        return np.where(inside, np.clip(ij[:, 0], 0, nx-1) * ny + np.clip(ij[:, 1], 0, ny-1), -1)


def project(points_base, camera, intr):
    c = rigid(camera)
    local = (np.asarray(points_base) - c[:3, 3]) @ c[:3, :3]
    z = local[:, 2]
    xy = local[:, :2] / np.where(z > 0, z, 1)[:, None]
    uv = np.rint(xy * [intr.fx, intr.fy] + [intr.cx, intr.cy]).astype(int)
    visible = ((z > 0) & (uv >= 0).all(axis=1)
               & (uv < [intr.width, intr.height]).all(axis=1))
    return uv, z, visible
