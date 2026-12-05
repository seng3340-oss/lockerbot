"""Taught drawer floor space and footprint-based placement planning.

Pure numpy/cv2: no ROS, no camera, no robot. Everything is in robot BASE millimetres.

* A floor record is written ONLY from four corner clicks on a live RealSense image
  (source == "realsense_click"). Model estimates or empty values are never accepted.
* ``build_occupancy`` turns one stationary observation of an open drawer into an occupancy raster:
  segmented item outlines, anything measurably above the floor plane, and floor cells with no
  trusted depth all count as occupied.
* ``plan_slot`` searches position and rotation of the real item outline. The item outline (plus
  wall/neighbour clearance) and the RG2 finger pads at release must both fit; approach and retreat
  are vertical, so the swept area equals the release envelope.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np

SOURCE = "realsense_click"
LEVELS = (1, 2)

RASTER_MM = 2.0
MIN_SIDE_MM = 40.
MIN_AREA_MM2 = 4000.
MAX_PLANE_RMS_MM = 6.
MAX_PLANE_SLOPE = 0.15  # about 8.5 degrees; a drawer floor is nearly horizontal
OCCUPIED_HEIGHT_MM = 12.  # above the floor plane = something is there (noise is below 6 mm RMS)
MIN_COVERAGE = 0.6

WALL_MARGIN_MM = 6.  # item outline to wall
ITEM_CLEARANCE_MM = 8.  # item outline to a neighbouring item
FINGER_THICKNESS_MM = 13.  # RG2 finger thickness along the closing axis (measured on the real fingers)
FINGER_LENGTH_MM = 21.  # pad width across the closing axis (measured)
FINGER_WALL_MARGIN_MM = 2.
FINGER_ITEM_CLEARANCE_MM = 3.
ANGLE_STEP_DEG = 15.
ROTATION_PENALTY_MM_PER_DEG = 0.05
# --- wall push (explicit option): a closed, tilted gripper nudges an already placed item toward a wall
PUSH_MAX_MM = 60.  # never push farther than this in one go
PUSH_MIN_MM = 8.  # a shorter push does not free useful space
PUSH_STEP_MM = 2.  # sweep resolution when checking the path
PUSH_NEIGHBOR_CLEARANCE_MM = 6.  # the pushed item must stay this far from other items
PUSH_TILT_DEG = 20.  # keep equal to lab_entry.PUSH_TILT_DEG (the gripper leans this far into the push)
PUSHER_WIDTH_MM = 21.  # closed RG2 finger seen from the push direction (= the measured pad width)
PUSH_TIP_DEPTH_MM = 13.  # finger thickness behind the contact point (measured)
PUSH_APPROACH_GAP_MM = 5.  # the tip starts this far behind the item (8 mm left no room in a 28 mm gap between two items; the force guard covers a touch)
PUSH_HEIGHT_FRACTION = 0.3  # contact height = this fraction of the item height ...
PUSH_CONTACT_MIN_MM = 5.  # ... but within these limits (keep equal to lab_entry; the grasp reaches 6 mm above the floor)
PUSH_CONTACT_MAX_MM = 18.
PUSH_DEFAULT_NEIGHBOR_HEIGHT_MM = 30.  # assumed height of unlabeled neighbours
PUSH_MAX_PER_ITEM = 2  # pushes that may be planned in a row to make room for one new item
PUSH_BEAM_WIDTH = 4  # candidates kept per search level
PUSHER_WALL_MARGIN_MM = 3.
PUSH_AREA_SLACK = 1.2  # free area must exceed the new item's outline area by this factor before a push is considered
PUSH_DIRECTIONS = ((1., 0.), (-1., 0.), (0., 1.), (0., -1.))
SPECK_AREA_MM2 = 150.  # a tall patch smaller than this is depth noise, not an object
OFF_AXIS_PENALTY_MM = 10.  # prefer outlines parallel to the drawer walls (tighter packing)
PACK_Y_WEIGHT = 0.35  # fill along the back wall first, then the next row
MAX_ACCEPT_CHECKS = 40


class SpaceError(RuntimeError):
    """Taught drawer space is missing or not trustworthy."""


# ----------------------------------------------------------------------------- floor records
def fit_plane(points):
    """Least-squares z = a*x + b*y + c. Returns (a, b, c, rms_mm)."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError("평면을 맞출 유한한 3D 점이 3개 이상 필요합니다.")
    design = np.column_stack((points[:, 0], points[:, 1], np.ones(len(points))))
    if np.linalg.matrix_rank(design) < 3:
        raise ValueError("네 점이 한 직선 위에 있습니다.")
    coefficients, *_ = np.linalg.lstsq(design, points[:, 2], rcond=None)
    residual = points[:, 2] - design @ coefficients
    return (*[float(v) for v in coefficients], float(math.sqrt(np.mean(residual ** 2))))


def polygon_area(xy):
    xy = np.asarray(xy, dtype=float)
    x, y = xy[:, 0], xy[:, 1]
    return float(abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) / 2.)


def validate_corners(corners):
    """Raise ValueError (Korean message) unless four clicked BASE points form a usable floor."""
    corners = np.asarray(corners, dtype=float)
    if corners.shape != (4, 3) or not np.isfinite(corners).all():
        raise ValueError("서랍 바닥 모서리는 유한한 BASE 좌표 네 개여야 합니다.")
    xy = corners[:, :2]
    edges = np.roll(xy, -1, axis=0) - xy
    lengths = np.linalg.norm(edges, axis=1)
    if lengths.min() < MIN_SIDE_MM:
        raise ValueError(f"변 길이가 {lengths.min():.0f} mm로 너무 짧습니다(최소 {MIN_SIDE_MM:.0f} mm).")
    turns = edges[:, 0] * np.roll(edges[:, 1], -1) - edges[:, 1] * np.roll(edges[:, 0], -1)
    if not (np.all(turns > 0) or np.all(turns < 0)):
        raise ValueError("모서리가 둘레 순서가 아니거나 볼록 사각형이 아닙니다. 둘레를 따라 순서대로 다시 클릭하세요.")
    if polygon_area(xy) < MIN_AREA_MM2:
        raise ValueError(f"바닥 면적 {polygon_area(xy):.0f} mm²가 너무 작습니다.")
    a, b, _, rms = fit_plane(corners)
    if rms > MAX_PLANE_RMS_MM:
        raise ValueError(f"네 점이 한 평면에서 {rms:.1f} mm 벗어납니다(허용 {MAX_PLANE_RMS_MM:.0f} mm). 깊이가 튄 모서리를 다시 클릭하세요.")
    if abs(a) > MAX_PLANE_SLOPE or abs(b) > MAX_PLANE_SLOPE:
        raise ValueError("바닥 평면이 너무 기울어 있습니다. 바닥 모서리가 맞는지 확인하세요.")
    return a, b, rms


def floor_record(level, corners, pixels, flange, observe_joints, observe_tcp, image_size, calibration_path):
    """Build the dict that is saved for one level. Validates; raises ValueError."""
    a, b, rms = validate_corners(corners)
    _, _, c, _ = fit_plane(corners)
    for name, values in (("관측 관절", observe_joints), ("관측 TCP", observe_tcp), ("flange", flange)):
        values = np.asarray(values, dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError(f"{name} 값은 유한한 숫자 6개여야 합니다.")
    return {
        "level": int(level), "source": SOURCE,
        "saved_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "observe_joints": [float(v) for v in observe_joints], "observe_tcp": [float(v) for v in observe_tcp],
        "flange_at_click": [float(v) for v in flange],
        "pixels": [[float(u), float(v)] for u, v in pixels],
        "corners_base_mm": np.asarray(corners, dtype=float).tolist(),
        "plane": {"a": a, "b": b, "c": c, "rms_mm": rms},
        "floor_z_mm": float(np.mean(np.asarray(corners)[:, 2])),
        "image_size": [int(image_size[0]), int(image_size[1])],
        "calibration_file": str(calibration_path),
    }


def validate_floor_record(record, level):
    """Re-validate a stored record from its raw clicked points (never trust stored derived values)."""
    if not isinstance(record, dict) or record.get("source") != SOURCE or record.get("level") != level:
        raise SpaceError(f"{level}층 바닥 교시가 실제 영상 클릭으로 저장된 값이 아닙니다.")
    try:
        validate_corners(record["corners_base_mm"])
        joints = np.asarray(record["observe_joints"], dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise ValueError("관측 관절값이 올바르지 않습니다.")
    except (KeyError, ValueError, TypeError) as error:
        raise SpaceError(f"{level}층 바닥 교시 값이 올바르지 않습니다: {error}") from error
    return record


def floor_plane(record):
    a, b, c, _ = fit_plane(record["corners_base_mm"])
    return a, b, c


def teach_hint(levels=LEVELS):
    return ("서랍 바닥 교시가 없습니다. 아래 순서로 만드세요.\n"
            "  1) 서랍을 연 상태에서 서랍 안쪽이 보이는 관측 자세로 팔을 직접교시한 뒤, 교시를 해제하고 "
            "grip TCP 대기 상태에서  bash scripts/run_lockerbot_lab.sh --teach drawer_view_<층>\n"
            "     (서랍 열기/닫기: bash scripts/run_lockerbot_lab.sh --drawer-cycle open --level <층> --drawer-io controller)\n"
            "  2) bash scripts/run_lockerbot_lab.sh --teach-floor --drawer-io controller   (1층→2층 순서로 서랍을 열고 "
            f"{' '.join(f'{lv}층' for lv in levels)} 바닥 모서리 네 점을 영상에서 클릭)")


def load_space(path, levels=LEVELS):
    path = Path(path)
    if not path.is_file():
        raise SpaceError(f"{path} 가 없습니다.\n{teach_hint(levels)}")
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        raise SpaceError(f"{path}를 읽을 수 없습니다: {error}") from error
    floors = data.get("floors", {}) if isinstance(data, dict) else {}
    work_areas = data.get("work_areas", {}) if isinstance(data, dict) else {}
    if not isinstance(work_areas, dict):
        raise SpaceError("서랍 작업영역은 층별 설정이어야 합니다.")
    result, missing = {}, []
    for level in levels:
        record = floors.get(str(level))
        if record is None:
            missing.append(level)
        else:
            record = validate_floor_record(record, level)
            if str(level) in work_areas:
                record = {**record, "work_area": work_areas[str(level)]}
                work_area_geometry(record)
            result[level] = record
    if missing:
        raise SpaceError(f"{'·'.join(str(v) for v in missing)}층 바닥 교시가 없습니다.\n{teach_hint(missing)}")
    return result


def save_floor(path, record):
    """Merge one validated floor record into the file (atomic replace; other levels are kept)."""
    path = Path(path)
    validate_floor_record(record, record["level"])
    data = {"version": 1, "floors": {}}
    if path.is_file():
        try:
            loaded = json.loads(path.read_text())
            if isinstance(loaded, dict) and isinstance(loaded.get("floors"), dict):
                data = loaded
        except (OSError, ValueError):
            pass
    data["floors"][str(record["level"])] = record
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2, ensure_ascii=False))
    os.replace(temporary, path)


# ----------------------------------------------------------------------------- raster helpers
@dataclass(frozen=True)
class Grid:
    x0: float
    y0: float
    width: int
    height: int
    step: float = RASTER_MM

    def to_px(self, xy):
        xy = np.asarray(xy, dtype=float)
        return (xy - [self.x0, self.y0]) / self.step

    def fill(self, polygon, mask=None, value=1):
        """Rasterise a BASE-mm polygon (sub-pixel accurate)."""
        mask = np.zeros((self.height, self.width), np.uint8) if mask is None else mask
        points = np.round(self.to_px(polygon) * 16.).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillPoly(mask, [points], value, shift=4)
        return mask


def make_grid(quad_xy, pad_mm=12.):
    quad_xy = np.asarray(quad_xy, dtype=float)
    low, high = quad_xy.min(axis=0) - pad_mm, quad_xy.max(axis=0) + pad_mm
    return Grid(float(low[0]), float(low[1]), int(math.ceil((high[0] - low[0]) / RASTER_MM)) + 1,
                int(math.ceil((high[1] - low[1]) / RASTER_MM)) + 1)


def _disc(radius_mm):
    radius = max(1, int(math.ceil(radius_mm / RASTER_MM)))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))


def rotate(points, degrees):
    angle = math.radians(degrees)
    matrix = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    return np.asarray(points, dtype=float) @ matrix.T


# ----------------------------------------------------------------------------- occupancy
@dataclass
class DrawerObservation:
    """One stationary look into an open drawer, in BASE mm."""
    points: np.ndarray  # (N, 3) valid depth points near the floor quad
    item_polygons: list = field(default_factory=list)  # list of (M, 2) outlines of segmented items
    pixel_count: int = 0
    unprojected: int = 0  # segmented items whose outline could not be projected (treated as untrusted)
    item_labels: list = field(default_factory=list)  # class name for each polygon in item_polygons


@dataclass
class DrawerObject:
    """A segmented item seen in (or placed into) the drawer."""
    label: str
    polygon: np.ndarray  # (N, 2) outline in BASE mm (depth-refined when possible)
    height_mm: float = 20.
    mask_polygon: np.ndarray | None = None  # the camera silhouette this outline was refined from
    center: np.ndarray | None = None  # centre of the measured footprint (area centroid); the push line passes through it


@dataclass
class Occupancy:
    grid: Grid
    quad: np.ndarray  # uint8 mask of the usable floor, including any work-area exclusions
    occupied: np.ndarray  # bool: anything that must not be covered
    coverage: float  # fraction of the usable floor with trusted depth
    trusted: bool
    detail: str
    objects: list = field(default_factory=list)  # DrawerObject: the items that could be pushed
    push_directions: tuple = None  # allowed push directions (default: PUSH_DIRECTIONS); the caller limits it to the drawer's sides
    hole_mm2: float = 0.  # floor area (inside the wall margin) with no valid depth at all, e.g. a lamp reflection
    specks: int = 0  # tiny tall patches ignored as depth noise
    item_clearance_mm: float = ITEM_CLEARANCE_MM  # item outline to a neighbouring item when planning a slot here
    retrieval_reserved: np.ndarray | None = None

    def add_item(self, polygon, label="", height_mm=20.):
        self.grid.fill(polygon, self.occupied.view(np.uint8))
        if label:
            self.objects.append(DrawerObject(label, np.asarray(polygon, dtype=float), float(height_mm)))

    def _erase(self, polygon, margin_mm=6.):
        mask = self.grid.fill(polygon)
        mask = cv2.dilate(mask, _disc(margin_mm))
        self.occupied[mask > 0] = False

    def moved(self, index, shift):
        """A copy in which object `index` has been translated by `shift` (dx, dy) mm."""
        copy = Occupancy(self.grid, self.quad, self.occupied.copy(), self.coverage, self.trusted, self.detail,
                         [DrawerObject(o.label, o.polygon.copy(), o.height_mm, o.mask_polygon,
                                       None if o.center is None else o.center.copy()) for o in self.objects],
                         self.push_directions, self.hole_mm2, self.specks, self.item_clearance_mm)
        obj = copy.objects[index]
        copy._erase(obj.polygon)
        obj.polygon = obj.polygon + np.asarray(shift, dtype=float)
        if obj.center is not None:
            obj.center = obj.center + np.asarray(shift, dtype=float)
        self.grid.fill(obj.polygon, copy.occupied.view(np.uint8))
        return copy


DEPTH_OUTLINE_SEARCH_MM = 15.  # tall depth cells this close to the camera silhouette belong to the item
DEPTH_OUTLINE_MIN_CELLS = 40
DEPTH_OUTLINE_AREA_RATIO = (0.45, 1.6)
# 얇은 물품(차키: 키 날이 12 mm 보다 낮다)은 12 mm 기준 깊이 윤곽이 손잡이 부분만 잡혀 면적 기준에 걸려 버려지고,
# 비스듬히 본 카메라 윤곽(옆면 포함·카메라 쪽으로 부풂)이 그대로 쓰였다(실측: 밀기가 허공에서 시작해 중심을 벗어나 회전).
# 그때만 이 낮은 기준으로 깊이 윤곽을 다시 만든다.
LOW_ITEM_HEIGHT_MM = 6.  # accept the depth outline only when its area is plausible against the silhouette


def depth_outline(grid, tall, polygon):
    """Outline of an item from the measured depth: the tall (above-floor) cells next to its camera silhouette.

    The camera silhouette of a 25 mm item seen at an angle includes its side faces, so projected onto the top
    plane it sticks out by height * tan(view angle) on the side facing the camera. The depth points sit at their
    true BASE position, so their hull is the real footprint. Returns None when the depth does not give a
    plausible outline (the silhouette is then used as is).
    """
    silhouette = grid.fill(polygon)
    region = (cv2.dilate(silhouette, _disc(DEPTH_OUTLINE_SEARCH_MM)) > 0) & (tall > 0)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(region.astype(np.uint8), connectivity=8)
    best, best_overlap = 0, 0
    for index in range(1, count):
        overlap = int(((labels == index) & (silhouette > 0)).sum())
        if overlap > best_overlap:
            best, best_overlap = index, overlap
    if best == 0 or int(stats[best, cv2.CC_STAT_AREA]) < DEPTH_OUTLINE_MIN_CELLS:
        return None
    rows, cols = np.nonzero(labels == best)
    half = 0.5
    corners = np.concatenate([np.column_stack((cols + dx, rows + dy)) for dx in (-half, half) for dy in (-half, half)])
    hull_px = cv2.convexHull(corners.astype(np.float32)).reshape(-1, 2).astype(float)
    hull = hull_px * grid.step + [grid.x0, grid.y0]
    ratio = polygon_area(hull) / max(polygon_area(np.asarray(polygon, dtype=float)), 1e-6)
    if not DEPTH_OUTLINE_AREA_RATIO[0] <= ratio <= DEPTH_OUTLINE_AREA_RATIO[1]:
        return None
    center = np.array([cols.mean(), rows.mean()]) * grid.step + [grid.x0, grid.y0]
    return hull, center


def work_area_geometry(floor):
    """Return the usable perimeter and fixed exclusion rectangles without changing the taught floor plane."""
    corners = np.array(floor["corners_base_mm"], dtype=float)
    area = floor.get("work_area", {})
    if not isinstance(area, dict):
        raise SpaceError("서랍 작업영역 설정은 객체여야 합니다.")
    try:
        inset = float(area.get("left_inset_mm", 0.))
        if not math.isfinite(inset) or inset < 0.:
            raise ValueError("왼쪽 여유는 0 이상의 유한한 거리여야 합니다.")
        left = np.argsort(corners[:, 0])[:2]
        corners[left, 0] += inset
        if inset:
            validate_corners(np.column_stack((corners[:, :2], np.zeros(4))))
        rectangles = np.asarray(area.get("keepout_rects_base_mm", []), dtype=float)
        if rectangles.size == 0:
            rectangles = rectangles.reshape(0, 4)
        if (rectangles.ndim != 2 or rectangles.shape[1] != 4 or not np.isfinite(rectangles).all()
                or np.any(rectangles[:, :2] >= rectangles[:, 2:])):
            raise ValueError("제외 구역은 BASE [최소 X, 최소 Y, 최대 X, 최대 Y] 순서여야 합니다.")
    except (TypeError, ValueError) as error:
        raise SpaceError(f"{floor['level']}층 서랍 작업영역 설정 오류: {error}") from error
    return corners[:, :2], rectangles


def build_occupancy(floor, observation, *, min_coverage=MIN_COVERAGE, unknown_blocks=True):
    corners = np.asarray(floor["corners_base_mm"], dtype=float)
    grid = make_grid(corners[:, :2])
    work_perimeter, keepouts = work_area_geometry(floor)
    quad = grid.fill(work_perimeter)
    for x0, y0, x1, y1 in keepouts:
        grid.fill([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], quad, value=0)
    core = cv2.erode(quad, _disc(WALL_MARGIN_MM))
    a, b, c = floor_plane(floor)
    hit = np.zeros((grid.height, grid.width), np.uint8)
    tall = np.zeros_like(hit)
    low = np.zeros_like(hit)
    heights = np.zeros((grid.height, grid.width), np.float32)
    points = np.asarray(observation.points, dtype=float).reshape(-1, 3)
    if len(points):
        px = np.floor(grid.to_px(points[:, :2]) + 0.5).astype(int)
        inside = (px[:, 0] >= 0) & (px[:, 0] < grid.width) & (px[:, 1] >= 0) & (px[:, 1] < grid.height)
        px, points = px[inside], points[inside]
        hit[px[:, 1], px[:, 0]] = 1
        rise = points[:, 2] - (a * points[:, 0] + b * points[:, 1] + c)
        above = rise > OCCUPIED_HEIGHT_MM
        tall[px[above, 1], px[above, 0]] = 1
        raised = rise > LOW_ITEM_HEIGHT_MM
        low[px[raised, 1], px[raised, 0]] = 1
        np.maximum.at(heights, (px[:, 1], px[:, 0]), rise.astype(np.float32))
    covered = cv2.dilate(hit, _disc(4.))
    usable = int(core.sum())
    coverage = float((covered & core).sum()) / usable if usable else 0.
    # Isolated noisy cells are not objects; a real item is a patch of tall cells.
    tall = cv2.morphologyEx(tall, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    low = cv2.morphologyEx(low, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    # tiny tall patches are depth noise (flying pixels): no item is smaller than SPECK_AREA_MM2, and left in they would
    # block the pusher's path for nothing -- even when they lie inside an oversized camera silhouette
    count, patch, stats, _ = cv2.connectedComponentsWithStats(tall, connectivity=8)
    specks = 0
    for index in range(1, count):
        if stats[index, cv2.CC_STAT_AREA] * RASTER_MM * RASTER_MM < SPECK_AREA_MM2:
            tall[patch == index] = 0
            specks += 1
    hole_mm2 = float(((core > 0) & (covered == 0)).sum()) * RASTER_MM * RASTER_MM
    unknown = ((core > 0) & (covered == 0)).astype(np.uint8)  # no trusted depth = unknown = blocked ...
    count, patch, stats, _ = cv2.connectedComponentsWithStats(unknown, connectivity=8)
    for index in range(1, count):  # ... except pinpoint holes: a few missing pixels say nothing about the floor
        if stats[index, cv2.CC_STAT_AREA] * RASTER_MM * RASTER_MM < SPECK_AREA_MM2:
            unknown[patch == index] = 0
            specks += 1
    # unknown_blocks=False: only measured height (tall) and detected item outlines block; a spot with no depth at all
    # (lamp glare) is free, because nothing but the trained items can be in the drawer
    occupied = (tall > 0) | ((unknown > 0) if unknown_blocks else False)
    if "work_area" in floor:
        occupied &= quad > 0  # wall and handle depth here is already blocked by the fixed work boundary
    if "work_area" in floor:
        # the drawer walls are tall too: an item against a wall must not take the wall's cells into its outline
        # (a lip balm against the back wall came out 108 mm long and reaching over the wall)
        tall &= (quad > 0).astype(tall.dtype)
        low &= (quad > 0).astype(low.dtype)
    objects = []
    labels = list(observation.item_labels) + [""] * (len(observation.item_polygons) - len(observation.item_labels))
    for polygon, label in zip(observation.item_polygons, labels):
        silhouette = np.asarray(polygon, dtype=float)
        found = depth_outline(grid, tall, silhouette) if len(silhouette) >= 3 else None
        if found is None and len(silhouette) >= 3:
            found = depth_outline(grid, low, silhouette)  # 얇은 물품: 낮은 기준으로 다시
        refined, center = (None, silhouette.mean(axis=0)) if found is None else found
        outline = silhouette if refined is None else refined
        # block the item's outline (the depth outline when there is one: the silhouette would block free floor too)
        grid.fill(outline, occupied.view(np.uint8))
        inside = heights[grid.fill(outline) > 0]  # only the cells of this item (not every occupied cell)
        tall_inside = inside[inside > OCCUPIED_HEIGHT_MM]
        height = float(np.percentile(tall_inside, 90)) if len(tall_inside) else 20.
        if label:
            objects.append(DrawerObject(label, outline, height, None if refined is None else silhouette, center))
    trusted = coverage >= min_coverage and observation.unprojected == 0
    detail = f"깊이 신뢰 면적 {coverage * 100:.0f}% (최소 {min_coverage * 100:.0f}%), 높이 점유 셀 {int((tall > 0).sum())}개, " \
             f"세그멘테이션 물품 {len(observation.item_polygons)}개, 윤곽 투영 실패 {observation.unprojected}개" \
             + (f", 깊이 구멍 {hole_mm2:.0f} mm²({'막힘으로 봄' if unknown_blocks else '빈 곳으로 봄'})" if hole_mm2 >= 100. else "") + (f", 잡티 {specks}개 무시" if specks else "")
    if "work_area" in floor:
        detail += f", 왼쪽 여유 {floor['work_area'].get('left_inset_mm', 0)} mm, 고정 제외 구역 {len(keepouts)}개"
    return Occupancy(grid, quad, occupied, coverage, trusted, detail, objects, PUSH_DIRECTIONS, hole_mm2, specks)


# ----------------------------------------------------------------------------- planning
@dataclass(frozen=True)
class ItemShape:
    label: str
    outline: np.ndarray  # (N, 2) outline relative to the grasp point, BASE axes
    opening_mm: float  # RG2 opening while releasing
    closing_axis_deg: float  # BASE angle of the closing axis at pick time
    grip_width_mm: float | None = None  # item width between the pads at release start
    alignment_rotations: tuple | None = None


@dataclass(frozen=True)
class Placement:
    xy: tuple
    rotation_deg: float
    clearance_mm: float
    polygon: np.ndarray
    fingers: tuple


def _kernel(polygons):
    extent = max(float(np.abs(p).max()) for p in polygons if len(p)) / RASTER_MM
    half = int(math.ceil(extent)) + 2
    kernel = np.zeros((2 * half + 1, 2 * half + 1), np.uint8)
    for polygon in polygons:
        points = np.round((np.asarray(polygon) / RASTER_MM + half) * 16.).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillPoly(kernel, [points], 1, shift=4)
    return kernel.astype(np.float32), half


def finger_polygons(opening_mm, closing_axis_deg, grip_width_mm=None):
    """Area swept by the two RG2 finger pads while releasing (BASE axes, relative to the grasp point).

    The pads start touching the item (inner faces at +/- grip_width/2) and open to +/- opening/2, so the
    swept strip runs from the item face to the final open position plus the pad thickness. Without a
    grip width only the final open position is used.
    """
    u = np.array([math.cos(math.radians(closing_axis_deg)), math.sin(math.radians(closing_axis_deg))])
    v = np.array([-u[1], u[0]])
    inner_start = opening_mm / 2. if grip_width_mm is None else min(grip_width_mm, opening_mm) / 2.
    near, far = inner_start, opening_mm / 2. + FINGER_THICKNESS_MM
    pads = []
    for side in (-1., 1.):
        pads.append(np.array([side * a * u + b * FINGER_LENGTH_MM / 2. * v
                              for a, b in ((near, -1.), (far, -1.), (far, 1.), (near, 1.))]))
    return tuple(pads)


def long_axis_to_x(outline):
    corners = cv2.boxPoints(cv2.minAreaRect(np.asarray(outline, dtype=np.float32)))
    edges = np.roll(corners, -1, axis=0) - corners
    x, y = edges[int(np.argmax(np.linalg.norm(edges, axis=1)))]
    return -math.degrees(math.atan2(y, x)) % 180.


RETRIEVAL_OPENING_MARGIN_MM = 32.  # 22 mm pickup opening + ±5 mm extra per side for placement/depth error


def retrieval_fingers(polygon):
    """Vertical short-side pickup, with clearance for depth/placement error."""
    outline = np.asarray(polygon, dtype=np.float32)
    corners = cv2.boxPoints(cv2.minAreaRect(outline))
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    side = edges[int(np.argmin(lengths))]
    width = float(lengths.min())
    angle = math.degrees(math.atan2(side[1], side[0]))
    pads = finger_polygons(width + RETRIEVAL_OPENING_MARGIN_MM, angle, width)
    center = corners.mean(axis=0)
    return tuple(pad + center for pad in pads)


def reserve_retrieval(occupancy, polygon):
    if occupancy.retrieval_reserved is None:
        occupancy.retrieval_reserved = np.zeros_like(occupancy.quad)
    for pad in retrieval_fingers(polygon):
        occupancy.grid.fill(pad, occupancy.retrieval_reserved)


def _blocked_overlap(blocked, kernel, half):
    """True where the kernel overlaps a blocked cell. Cells outside the raster count as blocked."""
    padded = cv2.copyMakeBorder(blocked, half, half, half, half, cv2.BORDER_CONSTANT, value=1.0)
    overlap = cv2.filter2D(padded, -1, kernel, anchor=(half, half), borderType=cv2.BORDER_CONSTANT)
    return overlap[half:-half, half:-half] > 0.5


def _maps(occupancy):
    occupied = occupancy.occupied.astype(np.uint8)
    quad = occupancy.quad
    item_blocked = (cv2.erode(quad, _disc(WALL_MARGIN_MM)) == 0) | \
                   (cv2.dilate(occupied, _disc(occupancy.item_clearance_mm)) > 0)
    finger_blocked = (cv2.erode(quad, _disc(FINGER_WALL_MARGIN_MM)) == 0) | \
                     (cv2.dilate(occupied, _disc(FINGER_ITEM_CLEARANCE_MM)) > 0)
    return item_blocked.astype(np.float32), finger_blocked.astype(np.float32)


def _fits(occupancy, shape, rotation):
    """(row, col) positions where outline and finger sweep both fit at this rotation."""
    item_map, finger_map = _maps(occupancy)
    item_kernel, item_half = _kernel([rotate(np.asarray(shape.outline, dtype=float), rotation)])
    pads = finger_polygons(shape.opening_mm, shape.closing_axis_deg + rotation, shape.grip_width_mm)
    finger_kernel, finger_half = _kernel(pads)
    ok = ~_blocked_overlap(item_map, item_kernel, item_half) & ~_blocked_overlap(finger_map, finger_kernel, finger_half)
    rows, cols = np.nonzero(ok)
    return list(zip(rows.tolist(), cols.tolist()))


def plan_slot(occupancy, shape, *, accept=None, angle_step=ANGLE_STEP_DEG, rotation_cost=None):
    """Best free position/rotation for one item, or (None, reason).

    ``accept(Placement) -> bool`` lets the caller veto candidates (e.g. unreachable poses).
    ``rotation_cost(Placement)`` ranks the first reachable position at each allowed rotation;
    None from the callback rejects an unreachable placement.
    """
    grid = occupancy.grid
    item_map, finger_map = _maps(occupancy)
    free = (occupancy.quad > 0) & ~occupancy.occupied
    clearance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 3) * RASTER_MM
    outline = np.asarray(shape.outline, dtype=float)
    if occupancy.retrieval_reserved is not None:
        item_map = np.maximum(item_map, occupancy.retrieval_reserved.astype(np.float32))
    candidates, item_fits, finger_fits = [], False, False
    rotations = shape.alignment_rotations
    if rotations is None:
        rotations = np.arange(0., 360., angle_step)
    for rotation in rotations:
        item_kernel, item_half = _kernel([rotate(outline, rotation)])
        pads = finger_polygons(shape.opening_mm, shape.closing_axis_deg + rotation, shape.grip_width_mm)
        if shape.alignment_rotations is not None:
            pads = (*pads, *retrieval_fingers(rotate(outline, rotation)))
        finger_kernel, finger_half = _kernel(pads)
        item_bad = _blocked_overlap(item_map, item_kernel, item_half)
        finger_bad = _blocked_overlap(finger_map, finger_kernel, finger_half)
        item_fits |= bool((~item_bad).any())
        finger_fits |= bool((~finger_bad).any())
        rows, cols = np.nonzero(~item_bad & ~finger_bad)
        wrapped = abs(math.remainder(rotation, 360.))
        off_axis = OFF_AXIS_PENALTY_MM if abs(math.remainder(rotation, 90.)) > 1e-6 else 0.
        for row, col in zip(rows, cols):
            # Compact packing: slide toward the back-left corner (BASE low x = drawer back, low y) so the free space
            # stays in one piece for later items. Centering each item in the largest gap would waste the drawer.
            x, y = col * grid.step, row * grid.step
            score = -(x + PACK_Y_WEIGHT * y) - ROTATION_PENALTY_MM_PER_DEG * wrapped - off_axis
            candidates.append((score, int(row), int(col), float(rotation)))
    if not candidates:
        if not item_fits:
            return None, "물품 윤곽이 벽·기존 물품 여유를 포함해 들어갈 빈 곳이 없습니다."
        if not finger_fits:
            return None, "윤곽은 들어가지만 RG2 손가락 접근·놓기·후퇴 여유가 없습니다."
        return None, "윤곽과 손가락 여유를 동시에 만족하는 자리가 없습니다."
    candidates.sort(key=lambda entry: -entry[0])
    checked = {}
    options = []
    for score, row, col, rotation in candidates:
        key = rotation if rotation_cost is not None else None
        if checked.get(key, 0) >= MAX_ACCEPT_CHECKS:
            if rotation_cost is None:
                break
            continue
        checked[key] = checked.get(key, 0) + 1
        xy = (grid.x0 + col * grid.step, grid.y0 + row * grid.step)
        placement = Placement(
            xy, rotation, float(clearance[row, col]), rotate(outline, rotation) + xy,
            tuple(pad + xy for pad in finger_polygons(shape.opening_mm, shape.closing_axis_deg + rotation, shape.grip_width_mm)))
        if accept is not None and not accept(placement):
            continue
        if rotation_cost is None:
            return placement, ""
        cost = rotation_cost(placement)
        if cost is not None:
            options.append((cost, -score, placement))
            checked[key] = MAX_ACCEPT_CHECKS  # retain the best feasible position for each orientation
    if options:
        return min(options, key=lambda option: option[:2])[2], ""
    return None, "빈 자리는 있지만 로봇이 도달하거나 접근할 수 없는 자세입니다."


def plan_items(occupancy, shapes, *, accept=None, rotation_cost=None):
    """Plan several items on one level, largest first; each placement becomes occupied for the next.

    Returns (placed: {index: Placement}, failed: {index: reason}).
    """
    order = sorted(range(len(shapes)), key=lambda i: -polygon_area(shapes[i].outline) if len(shapes[i].outline) >= 3 else 0.)
    placed, failed = {}, {}
    for index in order:
        checker = None if accept is None else (lambda placement, i=index: accept(i, placement))
        cost = None if rotation_cost is None else (lambda placement, i=index: rotation_cost(i, placement))
        placement, reason = plan_slot(occupancy, shapes[index], accept=checker, rotation_cost=cost)
        if placement is None:
            failed[index] = reason
        else:
            placed[index] = placement
            occupancy.add_item(placement.polygon)
            if shapes[index].alignment_rotations is not None:
                reserve_retrieval(occupancy, placement.polygon)
    return placed, failed


# ----------------------------------------------------------------------------- wall push
@dataclass(frozen=True)
class Push:
    """Nudge one object straight toward a wall with the closed, tilted gripper."""
    object_index: int
    label: str
    direction: tuple  # unit (dx, dy) in BASE
    distance_mm: float
    contact_xy: tuple  # where the fingertip touches the object's rear face before the push
    start_xy: tuple  # fingertip position before contact (PUSH_APPROACH_GAP_MM behind the contact point)
    end_xy: tuple  # fingertip position after the push
    height_mm: float  # object height above the floor


def _blocked_by_walls(occupancy, margin_mm):
    return cv2.erode(occupancy.quad, _disc(margin_mm)) == 0


def contact_height_mm(height_mm):
    return min(max(PUSH_HEIGHT_FRACTION * height_mm, PUSH_CONTACT_MIN_MM), PUSH_CONTACT_MAX_MM)


def pusher_depth_mm(occupancy, index):
    """How far behind the contact point the leaning gripper reaches at the height of the other items.

    The tip block is PUSH_TIP_DEPTH_MM thick; the tool leans back by tan(tilt) for every millimetre above the
    contact point, so only neighbours taller than the contact height matter.
    """
    contact = contact_height_mm(occupancy.objects[index].height_mm)
    tallest = max([o.height_mm for i, o in enumerate(occupancy.objects) if i != index] or [PUSH_DEFAULT_NEIGHBOR_HEIGHT_MM])
    return PUSH_TIP_DEPTH_MM + math.tan(math.radians(PUSH_TILT_DEG)) * max(0., tallest - contact)


def rear_face_point(polygon, center, direction):
    """Point where the line through `center` along `direction` first meets the outline (its rear face)."""
    polygon = np.asarray(polygon, dtype=float)
    direction = np.asarray(direction, dtype=float)
    hits = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        edge = b - a
        denom = direction[0] * edge[1] - direction[1] * edge[0]
        if abs(denom) < 1e-9:
            continue
        w = a - center
        t = (w[0] * edge[1] - w[1] * edge[0]) / denom
        u = (w[0] * direction[1] - w[1] * direction[0]) / denom
        if -1e-9 <= u <= 1. + 1e-9:
            hits.append(t)
    if not hits:  # the centre lies off the outline: fall back to the rearmost point
        return center + direction * float(((polygon - center) @ direction).min())
    return center + direction * min(hits)


def others_mask(occupancy, index):
    """uint8 occupancy without object `index` (its outline and the depth cells of its side faces next to it)."""
    grid, polygon = occupancy.grid, occupancy.objects[index].polygon
    others = occupancy.occupied.astype(np.uint8)
    own = cv2.dilate(grid.fill(polygon), _disc(6.)) > 0
    # the object's own depth cells can stick out of its outline (side faces): drop the blob that touches it
    count, labels = cv2.connectedComponents(others, connectivity=8)
    touching = {int(v) for v in np.unique(labels[own & (others > 0)]) if v}
    near = cv2.dilate(grid.fill(polygon), _disc(12.)) > 0
    for component in touching:
        others[(labels == component) & near] = 0
    others[own] = 0
    return others


def plan_push(occupancy, index, direction, explain=None):
    """Largest straight push of object `index` along `direction` that stays clear of walls and neighbours.

    Returns a Push, or None when it cannot move at least PUSH_MIN_MM or when the pusher (tip block plus the
    body leaning behind it) would hit a wall or another item. `explain` (a list) receives the reason.
    """
    obj = occupancy.objects[index]
    direction = np.asarray(direction, dtype=float)

    def refuse(reason):
        if explain is not None:
            explain.append(f"{obj.label} {tuple(int(v) for v in direction)}: {reason}")
        return None
    grid, polygon = occupancy.grid, obj.polygon
    others = others_mask(occupancy, index)
    item_blocked = _blocked_by_walls(occupancy, WALL_MARGIN_MM) | (cv2.dilate(others, _disc(PUSH_NEIGHBOR_CLEARANCE_MM)) > 0)
    reach = 0.
    for distance in np.arange(PUSH_STEP_MM, PUSH_MAX_MM + 1e-9, PUSH_STEP_MM):
        if (grid.fill(polygon + direction * distance).astype(bool) & item_blocked).any():
            break
        reach = float(distance)
    if reach < PUSH_MIN_MM:
        return refuse(f"벽·이웃에 막혀 {reach:.0f} mm밖에 못 움직입니다(최소 {PUSH_MIN_MM:.0f})")
    centroid = polygon.mean(axis=0) if obj.center is None else np.asarray(obj.center, dtype=float)
    contact = rear_face_point(polygon, centroid, direction)  # where the line through the centre meets the rear face
    start = contact - direction * PUSH_APPROACH_GAP_MM
    end = start + direction * reach
    side = np.array([-direction[1], direction[0]])
    behind = pusher_depth_mm(occupancy, index)
    half = PUSHER_WIDTH_MM / 2.
    sweep = np.array([start - direction * behind - side * half, end - side * half,
                      end + side * half, start - direction * behind + side * half])
    pusher_blocked = _blocked_by_walls(occupancy, PUSHER_WALL_MARGIN_MM) | (cv2.dilate(others, _disc(3.)) > 0)
    if (grid.fill(sweep).astype(bool) & pusher_blocked).any():
        return refuse(f"그리퍼가 들어갈 뒤쪽 공간 {behind + PUSH_APPROACH_GAP_MM:.0f} mm가 벽·다른 물품에 막힙니다")
    return Push(index, obj.label, tuple(float(v) for v in direction), reach, tuple(float(v) for v in contact),
                tuple(float(v) for v in start), tuple(float(v) for v in end), obj.height_mm)


def free_area_mm2(occupancy):
    core = cv2.erode(occupancy.quad, _disc(WALL_MARGIN_MM)) > 0
    free = core & ~(cv2.dilate(occupancy.occupied.astype(np.uint8), _disc(ITEM_CLEARANCE_MM)) > 0)
    return float(free.sum()) * RASTER_MM * RASTER_MM


CENTER_DEADBAND_MM = 5.  # an object this close to the middle of an axis may go either way along it


def drawer_center_mm(occupancy):
    """Middle of the drawer floor (BASE mm)."""
    moments = cv2.moments(occupancy.quad, binaryImage=True)
    grid = occupancy.grid
    return np.array([grid.x0 + moments["m10"] / moments["m00"] * grid.step, grid.y0 + moments["m01"] / moments["m00"] * grid.step])


def outward_directions(occupancy, obj):
    """Push directions that move `obj` from the middle toward a wall (never toward the middle).

    Along each BASE axis the object may only go the way it already lies from the drawer centre; pushing toward
    the middle would only trade one gap for another and the leaning tool needs the room behind the object.
    """
    middle = np.asarray(obj.polygon, dtype=float).mean(axis=0) if obj.center is None else np.asarray(obj.center, dtype=float)
    offset = middle - drawer_center_mm(occupancy)
    result = []
    for direction in (occupancy.push_directions or PUSH_DIRECTIONS):
        axis = 0 if direction[0] else 1
        if abs(offset[axis]) < CENTER_DEADBAND_MM or offset[axis] * direction[axis] > 0:
            result.append(direction)
    return result


def wall_gap_mm(occupancy, polygon, direction, limit_mm=120.):
    """How far `polygon` can still travel along `direction` before it leaves the drawer floor."""
    direction = np.asarray(direction, dtype=float)
    blocked = _blocked_by_walls(occupancy, 0.)
    gap = 0.
    for distance in np.arange(1., limit_mm + 1e-9, 1.):
        if (occupancy.grid.fill(np.asarray(polygon, dtype=float) + direction * distance).astype(bool) & blocked).any():
            break
        gap = float(distance)
    return gap


def _candidate_pushes(occupancy, pushable_labels, accept_push, explain):
    result = []
    for index, obj in enumerate(occupancy.objects):
        if obj.label not in pushable_labels:
            continue
        for direction in outward_directions(occupancy, obj):
            push = plan_push(occupancy, index, direction, explain)
            if push is None:
                continue
            if accept_push is not None and not accept_push(push):
                explain.append(f"{obj.label} {tuple(int(v) for v in direction)}: 로봇이 그 자세로 밀 수 없습니다(도달 불가)")
                continue
            result.append(push)
    return result


def proxy_fit(occupancy, shape):
    """Cheap measure of room for `shape`: number of positions where it fits at 0/90/180/270 degrees."""
    count = 0
    for rotation in (0., 90., 180., 270.):
        count += len(_fits(occupancy, shape, rotation))
    return count


def describe_shape(shape):
    """One line about the size the planner must find room for (outline box and finger span)."""
    outline = np.asarray(shape.outline, dtype=float)
    span = np.ptp(outline, axis=0) if len(outline) else np.zeros(2)
    fingers = shape.opening_mm + 2. * FINGER_THICKNESS_MM
    return (f"{shape.label}: 윤곽 {span[0]:.0f}×{span[1]:.0f} mm(면적 {polygon_area(outline) if len(outline) >= 3 else 0:.0f} mm²), "
            f"손가락 개방 {shape.opening_mm:.0f} mm → 집는 방향으로 약 {fingers:.0f} mm 폭이 필요")


def plan_with_push(occupancy, shape, *, pushable_labels=(), accept=None, accept_push=None):
    """Place `shape` where it fits; if it does not fit but enough area is free, nudge pushable items toward walls first.

    Up to PUSH_MAX_PER_ITEM pushes are searched (beam search ranked by how much room each push creates).
    Returns (pushes, placement, reason). pushes is [] when no push is needed.
    """
    placement, reason = plan_slot(occupancy, shape, accept=accept)
    if placement is not None:
        return [], placement, ""
    outline = np.asarray(shape.outline, dtype=float)
    need = polygon_area(outline) * PUSH_AREA_SLACK if len(outline) >= 3 else 0.
    free = free_area_mm2(occupancy)
    if free < need:
        return [], None, reason + f" 남은 면적 {free:.0f} mm²가 필요 면적 {need:.0f} mm²보다 작아 밀어도 들어가지 않습니다."
    explain = []
    pushable_seen = [o.label for o in occupancy.objects if o.label in pushable_labels]
    if not pushable_seen:
        others = sorted({o.label for o in occupancy.objects}) or ["(인식된 물품 없음)"]
        return [], None, reason + f" 서랍 안 물품 {others} 중 밀 수 있는 물품이 없습니다(허용: {sorted(pushable_labels)})."
    frontier = [([], occupancy)]
    for _ in range(PUSH_MAX_PER_ITEM):
        scored = []
        for pushes, state in frontier:
            for push in _candidate_pushes(state, pushable_labels, accept_push, explain):
                trial = state.moved(push.object_index, np.asarray(push.direction) * push.distance_mm)
                chain = pushes + [push]
                if proxy_fit(trial, shape) > 0:
                    found, _ = plan_slot(trial, shape, accept=accept)
                    if found is not None:
                        return chain, found, ""
                scored.append((proxy_fit(trial, shape), -sum(p.distance_mm for p in chain), chain, trial))
        scored.sort(key=lambda entry: (entry[0], entry[1]), reverse=True)
        frontier = [(chain, trial) for _, _, chain, trial in scored[:PUSH_BEAM_WIDTH]]
        if not frontier:
            break
    detail = "; ".join(list(dict.fromkeys(explain))[:6]) if explain else "밀 수 있는 방향이 없습니다"
    return [], None, reason + f" 밀기 검토 결과 — {detail}"


def plan_items_with_push(occupancy, shapes, *, pushable_labels=(), accept=None, accept_push=None):
    """Like plan_items, but may add Pushes before a placement. Returns (steps, failed).

    steps: list of ("push", Push) / ("place", index, Placement) in execution order.
    """
    order = sorted(range(len(shapes)), key=lambda i: -polygon_area(shapes[i].outline) if len(shapes[i].outline) >= 3 else 0.)
    steps, failed = [], {}
    for index in order:
        checker = None if accept is None else (lambda placement, i=index: accept(i, placement))
        pushes, placement, reason = plan_with_push(occupancy, shapes[index], pushable_labels=pushable_labels,
                                                   accept=checker, accept_push=accept_push)
        if placement is None:
            failed[index] = reason
            continue
        for push in pushes:
            steps.append(("push", push))
            occupancy = _apply_push(occupancy, push)
        steps.append(("place", index, placement))
        occupancy.add_item(placement.polygon, shapes[index].label, 20.)
    return steps, failed


def _apply_push(occupancy, push):
    moved = occupancy.moved(push.object_index, np.asarray(push.direction) * push.distance_mm)
    occupancy.grid, occupancy.occupied, occupancy.objects = moved.grid, moved.occupied, moved.objects
    return occupancy



# ----------------------------------------------------------------------------- taking an item out
FINGER_OVERLAP_TOLERANCE_MM2 = 20.  # a pad touching another item's clearance zone by less than this is depth noise
SLIDE_STEP_MM = 2.
SLIDE_MAX_MM = 40.  # never drag an item farther than this in one press-slide
SLIDE_MIN_MM = 4.
SLIDE_CLEARANCE_MM = 6.  # the dragged item keeps this far from walls and other items


def object_grasp(obj, label=None):
    """(width mm, closing axis deg or None, axis period deg) of a drawer object from its depth outline."""
    from lab_entry_vision import LabVision

    return LabVision._grasp_from_footprint(np.asarray(obj.polygon, dtype=np.float32), label or obj.label)


def grasp_clearance(occupancy, index, opening_mm, closing_deg, width_mm, center=None):
    """None when the two RG2 pads can open to `opening_mm` around object `index` (centre `center`) without touching
    a wall or another item, else the reason."""
    obj = occupancy.objects[index]
    point = np.asarray(obj.center if center is None else center, dtype=float)
    others = others_mask(occupancy, index)
    count, patch, stats, _ = cv2.connectedComponentsWithStats(others, connectivity=8)
    for number in range(1, count):  # specks of depth noise are not items: they must not stop a grasp
        if stats[number, cv2.CC_STAT_AREA] * RASTER_MM * RASTER_MM < SPECK_AREA_MM2:
            others[patch == number] = 0
    walls = cv2.erode(occupancy.quad, _disc(FINGER_WALL_MARGIN_MM)) == 0
    near_items = cv2.dilate(others, _disc(FINGER_ITEM_CLEARANCE_MM)) > 0
    for number, pad in enumerate(finger_polygons(opening_mm, closing_deg, width_mm), 1):
        pad = pad + point
        pixels = occupancy.grid.to_px(pad)
        if np.any(pixels < 0) or np.any(pixels[:, 0] >= occupancy.grid.width) or np.any(pixels[:, 1] >= occupancy.grid.height):
            return f"손가락 {number}이 서랍 벽 밖으로 나갑니다"
        cells = occupancy.grid.fill(pad) > 0
        if np.any(cells & walls):
            return f"손가락 {number}이 서랍 벽(여유 {FINGER_WALL_MARGIN_MM:g} mm)에 닿습니다"
        overlap = float((cells & near_items).sum()) * RASTER_MM * RASTER_MM
        if overlap > FINGER_OVERLAP_TOLERANCE_MM2:
            return f"손가락 {number}이 다른 물품(여유 {FINGER_ITEM_CLEARANCE_MM:g} mm)에 {overlap:.0f} mm² 겹칩니다"
    return None


@dataclass(frozen=True)
class Slide:
    """Press object `object_index` from above and drag it straight along `direction` by `distance_mm`."""
    object_index: int
    label: str
    direction: tuple
    distance_mm: float
    start_xy: tuple  # centre of the item's top face (where the closed fingertips press)
    end_xy: tuple
    room_mm: float = None  # plan_best_slide: room the finger pads get at end_xy


def plan_best_slide(occupancy, index, opening_mm, closing_deg, width_mm, *, accept=None):
    """Where to drag object `index` so the fingers have the MOST room, found from the observed drawer itself.

    No fixed drag length: every place the item could be dragged to in a straight line is scored.
      - a target is usable when the dragged outline stays on the floor and clear of the other items for the whole
        straight path (the same rules as plan_center_slide: SLIDE_CLEARANCE_MM from neighbours, never closer to a
        wall than it already is) and the two finger pads fit there (the same test as grasp_clearance);
      - its score is the room the pads get: the smallest distance from the pads to a wall or another item;
      - the best room wins, and of places with the same room (within one raster cell) the shortest drag.
    `accept(slide)` may veto a target (e.g. the robot cannot reach it); the next best is tried.
    Returns (Slide, "") or (None, reason).
    """
    obj = occupancy.objects[index]
    grid = occupancy.grid
    start = np.asarray(obj.center, dtype=float)
    polygon = np.asarray(obj.polygon, dtype=float)
    others = others_mask(occupancy, index)
    count, patch, stats, _ = cv2.connectedComponentsWithStats(others, connectivity=8)
    for number in range(1, count):  # depth specks are not items
        if stats[number, cv2.CC_STAT_AREA] * RASTER_MM * RASTER_MM < SPECK_AREA_MM2:
            others[patch == number] = 0
    floor = occupancy.quad > 0
    # room for the fingers: distance (mm) from every free cell to the nearest wall or other item
    room_mm = cv2.distanceTransform((floor & (others == 0)).astype(np.uint8), cv2.DIST_L2, 5) * grid.step
    finger_walls = cv2.erode(occupancy.quad, _disc(FINGER_WALL_MARGIN_MM)) == 0
    finger_items = cv2.dilate(others, _disc(FINGER_ITEM_CLEARANCE_MM)) > 0
    # the dragged outline: never closer to a wall than now, never newly into a neighbour's clearance
    wall_mm = cv2.distanceTransform(floor.astype(np.uint8), cv2.DIST_L2, 5) * grid.step
    near_items = cv2.dilate(others, _disc(SLIDE_CLEARANCE_MM)) > 0
    start_cells = grid.fill(polygon).astype(bool)
    start_wall = float(wall_mm[start_cells].min()) if start_cells.any() else 0.
    allowed_wall = min(SLIDE_CLEARANCE_MM, start_wall) - grid.step
    cache = {}

    def blocked_at(shift):
        key = (int(round(shift[0] / grid.step)), int(round(shift[1] / grid.step)))
        if key not in cache:
            cells = grid.fill(polygon + np.asarray(key, dtype=float) * grid.step).astype(bool)
            cache[key] = (not cells.any() or float(wall_mm[cells].min()) < allowed_wall
                          or bool((cells & near_items & ~start_cells).any()))
        return cache[key]

    pads_at_origin = finger_polygons(opening_mm, closing_deg, width_mm)

    def finger_room(center):
        """Smallest room around the pads at `center`, or None when a pad hits a wall or an item."""
        worst = math.inf
        for pad in pads_at_origin:
            pixels = grid.to_px(pad + center)
            if (np.any(pixels < 0) or np.any(pixels[:, 0] >= grid.width) or np.any(pixels[:, 1] >= grid.height)):
                return None
            cells = grid.fill(pad + center) > 0
            if np.any(cells & finger_walls):
                return None
            if float((cells & finger_items).sum()) * RASTER_MM * RASTER_MM > FINGER_OVERLAP_TOLERANCE_MM2:
                return None
            worst = min(worst, float(room_mm[cells].min()) if cells.any() else 0.)
        return worst

    # candidate targets: every other raster cell of the floor
    rows, cols = np.nonzero(floor)
    keep = (rows % 2 == 0) & (cols % 2 == 0)
    targets = np.column_stack((grid.x0 + cols[keep] * grid.step, grid.y0 + rows[keep] * grid.step))
    scored = []
    for target in targets:
        shift = target - start
        distance = float(np.linalg.norm(shift))
        if distance < SLIDE_MIN_MM or blocked_at(shift):
            continue
        room = finger_room(target)
        if room is not None:
            scored.append((-round(room / grid.step), distance, room, target))
    if not scored:
        return None, "서랍 안 어디로 끌어도 손가락 자리가 생기지 않습니다"
    scored.sort(key=lambda entry: (entry[0], entry[1]))
    blocked_paths = 0
    for _, distance, room, target in scored:
        direction = (target - start) / distance
        steps = np.arange(SLIDE_STEP_MM, distance, SLIDE_STEP_MM)
        if any(blocked_at(direction * d) for d in steps):
            blocked_paths += 1
            continue  # the straight drag would run into a neighbour or toward a wall
        slide = Slide(index, obj.label, tuple(float(v) for v in direction), distance,
                      tuple(float(v) for v in start), tuple(float(v) for v in target), room)
        if accept is None or accept(slide):
            return slide, ""
    return None, (f"손가락 자리가 생기는 곳 {len(scored)}곳 모두 곧게 끌 길이 막혔거나({blocked_paths}곳) "
                  "로봇이 갈 수 없습니다")



def plan_center_slide(occupancy, index, opening_mm, closing_deg, width_mm):
    """Shortest drag of object `index` toward the middle of the drawer after which the fingers have room.

    Candidate directions: straight to the middle, and the X / Y parts of it. Each step of the drag keeps the item
    SLIDE_CLEARANCE_MM from walls and other items. Returns (Slide, "") or (None, reason).
    """
    obj = occupancy.objects[index]
    start = np.asarray(obj.center, dtype=float)
    delta = drawer_center_mm(occupancy) - start
    if float(np.linalg.norm(delta)) < SLIDE_MIN_MM:
        return None, "물품이 이미 서랍 가운데에 있습니다"
    directions = [delta / np.linalg.norm(delta)]
    for axis in (0, 1):
        if abs(delta[axis]) >= SLIDE_MIN_MM:
            unit = np.zeros(2)
            unit[axis] = math.copysign(1., delta[axis])
            directions.append(unit)
    others = others_mask(occupancy, index)
    near_items = cv2.dilate(others, _disc(SLIDE_CLEARANCE_MM)) > 0
    # Walls: the item may not come CLOSER to a wall than it already is (or than SLIDE_CLEARANCE_MM, whichever is less),
    # with one raster cell of tolerance. Counting every newly covered cell of the wall band instead stopped the drag
    # of an item lying against a slightly slanted wall at 0 mm: one 2 mm cell along its end, while moving AWAY.
    wall_mm = cv2.distanceTransform((occupancy.quad > 0).astype(np.uint8), cv2.DIST_L2, 5) * occupancy.grid.step
    start_cells = occupancy.grid.fill(obj.polygon).astype(bool)
    start_wall = float(wall_mm[start_cells].min()) if start_cells.any() else 0.
    allowed_wall = min(SLIDE_CLEARANCE_MM, start_wall) - occupancy.grid.step

    def blocked_at(shift):
        cells = occupancy.grid.fill(obj.polygon + shift).astype(bool)
        if not cells.any():
            return True
        # neighbours: an item already beside another starts inside its clearance; only cells it NEWLY covers count
        return float(wall_mm[cells].min()) < allowed_wall or bool((cells & near_items & ~start_cells).any())

    best, reasons = None, []
    for direction in directions:
        limit = min(SLIDE_MAX_MM, float(abs(delta @ direction)))
        for distance in np.arange(SLIDE_STEP_MM, limit + 1e-9, SLIDE_STEP_MM):
            shift = direction * distance
            if blocked_at(shift):
                reasons.append(f"{tuple(round(float(v), 2) for v in direction)} 방향은 {distance - SLIDE_STEP_MM:.0f} mm 에서 막힘")
                break
            if distance < SLIDE_MIN_MM:
                continue
            moved = occupancy.moved(index, shift)
            moved.objects[index].center = start + shift
            if grasp_clearance(moved, index, opening_mm, closing_deg, width_mm) is None:
                slide = Slide(index, obj.label, tuple(float(v) for v in direction), float(distance),
                              tuple(float(v) for v in start), tuple(float(v) for v in start + shift))
                if best is None or slide.distance_mm < best.distance_mm:
                    best = slide
                break
        else:
            reasons.append(f"{tuple(round(float(v), 2) for v in direction)} 방향으로 {limit:.0f} mm 끌어도 손가락 자리가 생기지 않음")
    if best is None:
        return None, "; ".join(reasons) or "끌 방향이 없습니다"
    return best, ""
