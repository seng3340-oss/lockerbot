"""파지/공중 정렬 계산과 RG2 간섭 확인. ROS 및 실제 구동 없음."""
import itertools
import math
import hashlib
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import re
import struct
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree

from lab_tray_overlap import hull
from lab_tray_types import GraspPlan, TrayUncertain, TrayReobserve

ROOT = Path(__file__).resolve().parents[1]
XACRO = ROOT / "ws_dsr/src/rg2/m0609_rg2_bringup/urdf"
MESHES = ROOT / "ws_dsr/src/onrobot-ros2/onrobot_rg_description/meshes/rg2/collision"


def angles(rotation):
    # 수직 자세의 ZYZ 표현 특이점은 같은 회전의 다른 표기일 뿐이다.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        return rotation.as_euler("ZYZ", degrees=True).tolist()


def make_grasp_plan(pose, taught_angles, observation_time, correction, depth_fn,
                    *, opening_margin=22., max_opening=110., lift_mm=80., clearance_mm=6.,
                    table_z=0., source_xyz=None):
    from lab_entry import tcp_for_contact

    normal, x = pose.normal, pose.closing.copy()
    reference = Rotation.from_euler("ZYZ", taught_angles, degrees=True).apply([1., 0., 0.])
    choices = [x, -x]
    if abs(pose.width - pose.length) < 1e-6:
        choices += [np.cross(normal, x), -np.cross(normal, x)]
    x = max(choices, key=lambda axis: float(axis @ reference))
    # TCP +Z는 물체 윗면 안쪽, +X는 두 손가락 닫힘 방향.
    z = -normal
    y = np.cross(z, x)
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    grip = Rotation.from_matrix(np.column_stack((x, y, z)))
    horizontal = x.copy()
    horizontal[2] = 0.
    if np.linalg.norm(horizontal) < .1:
        raise TrayUncertain("수납 자세의 닫힘 방향을 정할 수 없습니다.")
    horizontal /= np.linalg.norm(horizontal)
    down = np.array([0., 0., -1.])
    aligned_rotation = Rotation.from_matrix(np.column_stack((horizontal, np.cross(down, horizontal), down)))
    # 기존 출근과 같은 대표점의 BASE 높이·트레이 바닥을 기존 함수에 그대로 전달한다.
    center = np.asarray(pose.top if source_xyz is None else source_xyz, dtype=float)
    if center.shape != (3,) or not np.isfinite(center).all():
        raise TrayUncertain("기존 물품 스캔의 대표점이 유효하지 않습니다.")
    original_depth = float(depth_fn(float(center[2]), table_z, correction))
    # 상부 관통 방지 한계는 '대표점'이 아니라 추정한 실제 윗면에서 계산해야 한다.
    # 대표점이 윗면보다 높으면 그 차이만큼 더 내려갈 수 있어야 기존 계산을 잘라내지 않는다.
    surface_offset = float((center - pose.top) @ normal)
    depth_limit = surface_offset + pose.thickness - clearance_mm
    depth = min(original_depth, depth_limit)
    if depth <= 0:
        raise TrayUncertain("대상 두께에서 손끝 여유를 확보할 수 없습니다.")
    opening = math.ceil((pose.width + opening_margin) * 10.) / 10.
    if not math.isfinite(opening) or opening > max_opening:
        raise TrayUncertain("물품 폭과 양쪽 여유가 RG2 110 mm 개방 폭을 초과합니다.")
    pick = np.asarray(tcp_for_contact(center, angles(grip), -depth)[:3])
    stand_off = (center[2] + lift_mm - pick[2]) / normal[2]
    approach = pick + normal * stand_off
    lift = pick + [0., 0., center[2] + lift_mm - pick[2]]
    relative = grip.inv().apply(pose.vertices - pick)
    stored = aligned_rotation.apply(relative)
    def pack(point, rotation):
        return (*map(float, point), *angles(rotation))
    return GraspPlan(pose.label, pack(approach, grip), pack(pick, grip), pack(lift, grip),
                     pack(lift, aligned_rotation), opening, pose.width, depth, relative,
                     stored, hull(stored[:, :2]), observation_time)


def _stl_bounds(path):
    raw = path.read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0]
    if len(raw) != 84 + count * 50:
        raise TrayUncertain(f"RG2 collision STL 형식을 확인해 주세요: {path.name}")
    data = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")]), offset=84)
    pts = data["v"].reshape(-1, 3).astype(float) * 1000.
    return pts.min(axis=0), pts.max(axis=0)


def _xyz(text, reflect=1.):
    # 저장소 xacro의 숫자/reflect/pi 산술식만 해석한다. xacro/ROS 실행이 필요 없다.
    result = []
    for token in re.findall(r"\$\{[^}]+\}|[^\s]+", text):
        if token.startswith("${"):
            expression = token[2:-1].replace("reflect", str(reflect)).replace("pi", str(math.pi))
            if not re.fullmatch(r"[0-9.eE+*/() \-]+", expression):
                raise TrayUncertain("RG2 xacro에 지원하지 않는 수식이 있습니다.")
            result.append(float(eval(expression, {"__builtins__": {}}, {})))
        else:
            result.append(float(token))
    return np.array(result)


def _origin(joint, reflect=1.):
    origin = joint.find("origin")
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("xyz", _xyz(origin.get("rpy", "0 0 0"), reflect)).as_matrix()
    transform[:3, 3] = _xyz(origin.get("xyz", "0 0 0"), reflect) * 1000.
    return transform


def _turn(joint, angle):
    transform = np.eye(4)
    axis = _xyz(joint.find("axis").get("xyz"))
    transform[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
    return transform


class RG2Geometry:
    """실장착과 동일하다고 확인받은 Git collision mesh의 보수적인 링크별 외접 상자.

    링크 위치/회전은 프로젝트 xacro, 개방 폭→관절각은 기존 드라이버의 RG2 식을 따른다.
    도구 프레임은 기존 출근 코드의 +X=닫힘, +Z=손끝 방향으로 맞추고 닫힌 손끝을 원점으로 둔다.
    """
    def __init__(self):
        tree = ET.parse(XACRO / "onrobot_rg2_model_macro.xacro")
        self.joints = {e.get("name"): e.find("joint") for e in tree.getroot()
                       if e.tag.endswith("}macro") and e.find("joint") is not None}
        self.bounds = {name: _stl_bounds(MESHES / f"{name}.stl")
                       for name in ("base_link", "inner_knuckle", "outer_knuckle", "inner_finger")}
        self.basis = np.column_stack(([0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]))
        closed = self._links(0.)
        ends = []
        for name, transform, low, high in closed:
            if name.endswith("inner_finger"):
                corners = box_corners(low, high) @ transform[:3, :3].T + transform[:3, 3]
                ends.append(corners[corners[:, 2] >= corners[:, 2].max() - .01].mean(axis=0))
        self.tip = np.mean(ends, axis=0)
        # 한 실행 중 형상은 불변이다. 모델이 다른 인스턴스의 검사 결과를 재사용하지 않는다.
        self.model_signature = hashlib.sha256((XACRO / "onrobot_rg2_model_macro.xacro").read_bytes()
                                              + b"".join((MESHES / f"{n}.stl").read_bytes() for n in sorted(self.bounds))).digest()

    def _links(self, opening):
        # _baseOnRobotRG.FakeGripper('rg2')의 widthToJointValue. 폭은 mm→m.
        argument = ((opening / 2000.) + .0144 - .108505 * math.cos(1.41371)) / .055
        if not -1. <= argument <= 1.:
            raise TrayUncertain("RG2 형상에서 개방 폭을 계산할 수 없습니다.")
        q = math.acos(argument) - .76794
        yield "base_link", np.eye(4), *self.bounds["base_link"]
        for name, reflect in (("left", 1.), ("right", -1.)):
            outer_joint = self.joints["finger_joint" if name == "left" else "right_outer_knuckle_joint"]
            outer = _origin(outer_joint) @ _turn(outer_joint, q if name == "left" else -q)
            inner_joint = self.joints["inner_knuckle_joint"]
            inner = _origin(inner_joint, reflect) @ _turn(inner_joint, -q)
            finger_joint = self.joints["inner_finger_joint"]
            finger = outer @ _origin(finger_joint) @ _turn(finger_joint, q)
            for part, transform in (("outer_knuckle", outer), ("inner_knuckle", inner), ("inner_finger", finger)):
                yield f"{name}_{part}", transform, *self.bounds[part]

    @lru_cache(maxsize=128)
    def envelopes(self, opening):
        result = []
        for name, transform, low, high in self._links(opening):
            rotation = self.basis.T @ transform[:3, :3]
            offset = self.basis.T @ (transform[:3, 3] - self.tip)
            local_corners = box_corners(low, high) @ rotation.T + offset
            radius = float(np.linalg.norm(local_corners, axis=1).max())
            for array in (rotation, offset, low, high, local_corners):
                array.flags.writeable = False
            result.append((name, rotation, offset, low, high, local_corners, radius))
        return tuple(result)

    def boxes(self, opening):
        for name, rotation, offset, low, high, _, _ in self.envelopes(float(opening)):
            yield name, rotation, offset, low, high


def box_corners(low, high):
    return np.array(list(itertools.product(*zip(low, high))), float)


def boxes_intersect(first, second, margin=0.):
    """외접 상자 분리축 검사. 기울어진 물체를 XY+높이 상자로 뭉개지 않는다."""
    def axes(vertices):
        # box_corners/ItemPose의 꼭짓점 순서가 다르므로 모든 변 후보 중 직교 축을 추출.
        differences = vertices[1:] - vertices[0]
        directions = sorted(differences, key=np.linalg.norm)
        basis = []
        for direction in directions:
            length = np.linalg.norm(direction)
            if length < 1e-8:
                continue
            unit = direction / length
            if all(abs(unit @ other) < 1e-5 for other in basis):
                basis.append(unit)
            if len(basis) == 3:
                return basis
        raise TrayUncertain("물체 부피의 직교 축을 확인하지 못했습니다.")
    aa, bb = axes(first), axes(second)
    for axis in [*aa, *bb, *(np.cross(a, b) for a in aa for b in bb)]:
        size = np.linalg.norm(axis)
        if size < 1e-8:
            continue
        axis = axis / size
        a, b = first @ axis, second @ axis
        if a.max() + margin <= b.min() or b.max() + margin <= a.min():
            return False
    return True


def sample_path(start, end, *, step_mm=2., step_deg=2.):
    first, last = Rotation.from_euler("ZYZ", [start[3:], end[3:]], degrees=True)
    delta = (first.inv() * last).as_rotvec()
    turn = float(np.linalg.norm(delta))
    distance = float(np.linalg.norm(np.subtract(end[:3], start[:3])))
    count = max(1, math.ceil(distance / step_mm), math.ceil(math.degrees(turn) / step_deg))
    for fraction in np.linspace(0., 1., count + 1):
        yield np.asarray(start[:3]) + np.subtract(end[:3], start[:3]) * fraction, first * Rotation.from_rotvec(delta * fraction), distance / count, turn / count


@dataclass(frozen=True)
class ClearanceCheck:
    """동일 관측/파지 계획/모델/여유의 파지·상승·정렬 검사 완료 표식. 접근 경로는 별도."""
    signature: bytes


def _clearance_signature(plan, observation, analysis, table_z, geometry, clearance):
    digest = hashlib.blake2b(digest_size=32)
    def add(value):
        array = np.ascontiguousarray(value)
        digest.update(str((array.shape, array.dtype.str)).encode())
        digest.update(array.tobytes())
    digest.update(repr((id(observation), id(geometry), observation.observed_at, table_z, clearance, plan.label)).encode())
    digest.update(geometry.model_signature)
    for values in (observation.points, observation.point_labels, plan.approach, plan.pick, plan.lift,
                   plan.aligned, plan.object_in_tcp, [plan.opening_mm, plan.width_mm, plan.observation_time]):
        add(values)
    for label, pose in sorted(analysis.poses.items()):
        digest.update(label.encode())
        for values in (pose.top, pose.normal, pose.closing, pose.vertices, pose.footprint,
                       [pose.width, pose.length, pose.thickness]):
            add(values)
    return digest.digest()


class _ObstacleIndex:
    """전 점을 보존하는 공간 색인. 표본 제거/격자 축약 없이 근처 점만 정확 검사한다."""
    def __init__(self, points):
        self.points = np.ascontiguousarray(points)
        self.tree = cKDTree(self.points) if len(points) else None

    def near(self, center, radius, lower, upper):
        if self.tree is None:
            return self.points
        indices = self.tree.query_ball_point(center, float(radius) + 1e-8)
        candidates = self.points[indices]
        # 회전된 상자의 완전한 외접 범위로만 제외한다. 경계점은 포함한다.
        return candidates[((candidates >= lower - 1e-8).all(axis=1)
                           & (candidates <= upper + 1e-8).all(axis=1))]


def check_grasp_clearance(plan, observation, analysis, table_z, geometry, *, clearance=3., entry_poses=(), validated=None):
    """접근/닫힘/수직 상승/공중 정렬의 링크 부피와 잡힌 물체의 이동 부피를 확인.

    깊이 없는 픽셀을 가짜 장애물로 채우지 않는다. 관측된 점과 다른 물체의 실측 외접
    상자로 검사하며, 표본 사이 이동 오차만큼 상자를 확장한다. IK 검사는 실행 어댑터 담당.
    """
    if plan.observation_time != observation.observed_at:
        raise TrayReobserve("파지 계획과 관측 시각이 다릅니다. 다시 관측합니다.")
    signature = _clearance_signature(plan, observation, analysis, table_z, geometry, clearance)
    reuse = isinstance(validated, ClearanceCheck) and validated.signature == signature
    if reuse and len(entry_poses) == 0:
        return validated
    target = analysis.poses[plan.label]
    cloud = np.asarray(observation.points, float)
    # 목표 마스크 중에서도 대상 부피에 해당하는 점만 제외. 아래 지지물은 지우지 않는다.
    target_local = cloud - target.top
    long_axis = np.cross(target.normal, target.closing)
    own = ((observation.point_labels == plan.label)
           & (np.abs(target_local @ target.closing) <= target.width / 2 + 2.)
           & (np.abs(target_local @ long_axis) <= target.length / 2 + 2.)
           & (target_local @ target.normal >= -target.thickness - .5)
           & (target_local @ target.normal <= 3.))
    obstacles = cloud[~own & (cloud[:, 2] >= table_z - 2.)]
    index = _ObstacleIndex(obstacles)
    other_poses = [p for label, p in analysis.poses.items() if label != plan.label]
    original = plan.object_in_tcp
    object_origin = original[0]
    object_edges = np.array([original[1] - object_origin, original[3] - object_origin, original[4] - object_origin])
    object_sizes = np.linalg.norm(object_edges, axis=1)
    object_axes = object_edges / object_sizes[:, None]

    def check(position, rotation, opening, distance=0., turn=0., held=False):
        for name, local_rotation, offset, low, high, local_corners, radius in geometry.envelopes(float(opening)):
            matrix = rotation.as_matrix() @ local_rotation
            origin = position + rotation.apply(offset)
            error = distance / 2. + radius * math.sin(turn / 2.)
            corners = box_corners(low, high) @ matrix.T + origin
            if corners[:, 2].min() < table_z + 3. + error:
                raise TrayUncertain(f"{plan.label}: {name}이 트레이 바닥에 가까워집니다.")
            if len(obstacles):
                padding = clearance + error
                world_padding = padding * np.abs(matrix).sum(axis=1)
                center = origin + matrix @ ((low + high) / 2.)
                near = index.near(center, np.linalg.norm((high - low) / 2. + padding),
                                  corners.min(axis=0) - world_padding, corners.max(axis=0) + world_padding)
                local = (near - origin) @ matrix
                if ((local >= low - clearance - error).all(axis=1)
                        & (local <= high + clearance + error).all(axis=1)).any():
                    raise TrayUncertain(f"{plan.label}: {name}과 주변 깊이 점이 간섭합니다.")
            # 보이지 않는 이웃 부피도 실측 외접 상자로 포함한다.
            for neighbor in other_poses:
                if (corners[:, 2].max() + error + clearance < neighbor.vertices[:, 2].min()
                        or corners[:, 2].min() - error > neighbor.vertices[:, 2].max() + clearance):
                    continue
                if boxes_intersect(corners, neighbor.vertices, clearance + error):
                    raise TrayUncertain(f"{name}과 {neighbor.label}의 부피가 간섭합니다.")
        if held:
            vertices = rotation.apply(plan.object_in_tcp) + position
            error = distance / 2. + np.linalg.norm(plan.object_in_tcp, axis=1).max() * math.sin(turn / 2.)
            # 수직 상승은 시작 지지 접촉을 허용. 회전 구간은 표본 사이 오차까지 적용.
            rotation_error = error if turn else 0.
            if vertices[:, 2].min() < table_z - .5 + rotation_error:
                raise TrayUncertain("잡힌 물체가 상승/정렬 중 트레이 바닥에 닿습니다.")
            # 초기 지지 접촉은 허용하고, 관통은 허용하지 않는다.
            for neighbor in other_poses:
                if (vertices[:, 2].min() >= neighbor.vertices[:, 2].max() - .5 + rotation_error
                        or vertices[:, 2].max() + rotation_error < neighbor.vertices[:, 2].min()):
                    continue
                if boxes_intersect(vertices, neighbor.vertices, rotation_error - .5):
                    raise TrayUncertain(f"상승/정렬 중 잡힌 물체와 {neighbor.label}이 간섭합니다.")
            # 형상 추정을 못한 주변 물체의 실제 깊이도 검사한다.
            padding = max(0., rotation_error - .5)
            world_axes = rotation.as_matrix() @ object_axes.T
            world_padding = padding * np.abs(world_axes).sum(axis=1)
            near = index.near(vertices.mean(axis=0), np.linalg.norm(object_sizes / 2. + padding),
                              vertices.min(axis=0) - world_padding, vertices.max(axis=0) + world_padding)
            local = (near - position) @ rotation.as_matrix()
            coordinates = (local - object_origin) @ object_axes.T
            if ((coordinates > .5 - rotation_error).all(axis=1)
                    & (coordinates < object_sizes - .5 + rotation_error).all(axis=1)).any():
                raise TrayUncertain("잡힌 물체와 주변 깊이 점이 간섭합니다.")

    for start, end in zip(entry_poses, entry_poses[1:]):
        for position, rotation, distance, turn in sample_path(start, end):
            check(position, rotation, plan.opening_mm, distance, turn)

    if reuse:
        return validated  # 새 접근 경로는 위에서 검사했다. 파지 이후의 동일 구간만 재사용한다.

    for position, rotation, distance, turn in sample_path(plan.approach, plan.pick):
        check(position, rotation, plan.opening_mm, distance, turn)
    rotation = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True)
    # 닫힘 중 손끝 높이도 변하므로 최종 폭만 확인하지 않는다.
    for opening in np.linspace(plan.opening_mm, plan.width_mm, max(2, math.ceil((plan.opening_mm - plan.width_mm) / 2.) + 1)):
        check(np.array(plan.pick[:3]), rotation, opening)
    for start, end in ((plan.pick, plan.lift), (plan.lift, plan.aligned)):
        for position, rotation, distance, turn in sample_path(start, end):
            check(position, rotation, plan.width_mm, distance, turn, held=True)
    return ClearanceCheck(signature)
