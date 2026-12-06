"""Standalone on-site tray scan and short RG2 lift, controlled by the local scan viewer."""

import argparse
import base64
from dataclasses import dataclass
import json
import math
from pathlib import Path
from queue import Queue
import sys
from threading import Lock, Thread
import time
from types import SimpleNamespace
import warnings
import webbrowser

_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(_ROOT), str(_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from scripts import lab_entry as lab
from return_selection_dev.unknown_object_sim import collision, fusion, geometry, grasp, nbs, orbit, perception, render, robot, scene, web


# Recorded MoveJ tray_scan from the existing physical checkout and return flow.
LAB_TRAY_SCAN_JOINTS = (-21.752696990966797, -39.84858703613281, 119.0750732421875,
                       5.9345808029174805, 85.48126220703125, 69.31794738769531)

# J5 envelope observed in the lab controller's global-normal zone.
LAB_CONTROLLER_J5_MAX_DEG = 135.

DEFAULT_SCAN_CACHE = lab.LAB_CONFIG / "last-unknown-scan.json"


@dataclass
class JointWaypoint:
    target: list
    joints: np.ndarray
    solution: int


@dataclass
class ObservationWaypoint(JointWaypoint):
    camera: np.ndarray
    roll_deg: int
    tcp_radius_m: float


class ViewRejected(RuntimeError):
    """An observation target was rejected before any motion was sent."""


class RealSession:
    def __init__(self, scan_only=False):
        self.actions = Queue()
        self.lock = Lock()
        self.scan_only = scan_only
        self.state = dict(mode="real", object_id=0, status="ready", phase="ready", frames=0,
                          cloud=[], surface=None, filled=None, crop=None, grasp=None,
                          classification=None, coverage=None, can_scan=False, can_lift=False,
                          message="물체 분류를 누르면 트레이 관측 자세로 이동해 물체를 판별합니다.")

    def snapshot(self):
        with self.lock:
            return self.state.copy()

    def update(self, **fields):
        with self.lock:
            self.state.update(fields)

    def start_inspect(self):
        with self.lock:
            if self.state["status"] == "scanning" or self.state.get("lift_started"):
                raise web.ScanBusy("현재 작업을 마친 뒤 물체 분류를 실행하세요.")
            self.state.update(status="scanning", phase="overview", can_scan=False, can_lift=False, frames=0,
                              cloud=[], surface=None, filled=None, crop=None, grasp=None,
                              classification=None, coverage=None,
                              message="트레이 관측 자세로 이동해 물체를 분류합니다.",
                              object_id=self.state["object_id"] + 1)
            self.actions.put("inspect")

    def start_scan(self):
        with self.lock:
            if self.state["status"] == "scanning" or self.state.get("lift_started"):
                raise web.ScanBusy("현재 작업을 마친 뒤 실기 테스트를 다시 실행하세요.")
            if not self.state.get("can_scan"):
                raise web.ScanBusy("먼저 물체 분류로 미확인 물체를 확인한 뒤 스캔을 시작하세요.")
            self.state.update(status="scanning", phase="orbit", can_scan=False, can_lift=False, frames=0,
                              cloud=[], surface=None, filled=None, grasp=None, coverage=None,
                              message="미확인 물체 360° 원호 스캔을 시작합니다.")
            self.actions.put("scan")

    def start_lift(self):
        with self.lock:
            if self.scan_only or self.state["status"] != "complete" or not self.state["can_lift"]:
                raise web.ScanBusy("실측 스캔으로 검증한 파지 후보가 있어야 합니다.")
            self.state.update(status="scanning", phase="lift", can_scan=False, can_lift=False, lift_started=True,
                              message="대상 위치와 파지 경로를 확인합니다.")
            self.actions.put("lift")


def crop_jpeg(image, bbox):
    x0, y0, x1, y1 = bbox
    height, width = image.shape[:2]
    pad = 14
    crop = image[max(0, y0-pad):min(height, y1+pad+1), max(0, x0-pad):min(width, x1+pad+1)]
    ok, data = cv2.imencode(".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise RuntimeError("미확인 물체 사진을 인코딩하지 못했습니다.")
    return "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii")


def require_grip_width(actual_mm, expected_mm, *, upper_tol_mm=18.):
    if not math.isfinite(actual_mm) or not max(3., expected_mm - 12.) <= actual_mm <= expected_mm + upper_tol_mm:
        raise RuntimeError(f"RG2 파지 폭을 확인하지 못했습니다. 예상 {expected_mm:.1f}, 실측 {actual_mm:.1f} mm.")
    return actual_mm


def close_with_feedback(arm, read_width, expected_mm, open_mm, *, upper_tol_mm=18.):
    arm.gripper("c")
    time.sleep(.7)
    contact = require_grip_width(read_width(), expected_mm, upper_tol_mm=upper_tol_mm)
    if open_mm - contact < 4.:
        raise RuntimeError("RG2가 벌림 자세에서 실제로 닫힌 것을 확인하지 못했습니다.")
    arm.gripper("i")  # One increment from 10 N to 12.5 N.
    time.sleep(.4)
    hold = require_grip_width(read_width(), expected_mm, upper_tol_mm=upper_tol_mm)
    if abs(hold - contact) > 4.:
        raise RuntimeError("파지력을 조금 높였을 때 폭이 크게 변해 들어 올리지 않았습니다.")
    return hold


def as_matrix(pose):
    return geometry.make_transform(Rotation.from_euler("ZYZ", pose[3:], degrees=True).as_matrix(),
                                   np.asarray(pose[:3]) / 1000.)


def as_pose(transform):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)  # valid ZYZ representation at vertical
        angles = Rotation.from_matrix(transform[:3, :3]).as_euler("ZYZ", degrees=True)
    return [*(transform[:3, 3] * 1000.), *angles]


def rotate_camera_about_target(pose, center, rotation):
    offset = pose[:3, 3] - center
    return geometry.make_transform(rotation.as_matrix() @ pose[:3, :3], center + rotation.apply(offset))


def camera_azimuth(pose, center):
    x, y = pose[:2, 3] - center[:2]
    return math.degrees(math.atan2(y, x))


def oblique_arc_start(initial, center):
    """Use the base-facing midpoint of the simulated arc at close-range D435i sweet spot (330-350 mm)."""
    distance = float(np.clip(np.linalg.norm(initial[:3, 3] - center), .33, .35))
    return orbit.camera_pose(center, orbit.base_facing_azimuth(center), 35., distance, 0.)


def inboard_observation_poses(camera_pose, center, camera_to_flange, camera_to_grip):
    """Rank rolls by TCP radius, retaining an outward camera below the flange."""
    radius = np.linalg.norm(camera_pose[:2, 3] - center[:2])
    options = []
    for roll in range(-180, 180, 5):
        local = geometry.make_transform(Rotation.from_euler("z", roll, degrees=True).as_matrix())
        camera = camera_pose @ local
        flange = camera @ camera_to_flange
        grip = camera @ camera_to_grip
        tcp_radius = np.linalg.norm(grip[:2, 3] - center[:2])
        if tcp_radius < radius and camera[2, 3] < flange[2, 3]:
            options.append((tcp_radius, roll, grip))
    if not options:
        return []
    _, best_roll, _ = min(options, key=lambda option: option[0])
    by_roll = {roll: (gap, roll, grip) for gap, roll, grip in options}
    offsets = (0, -20, 20, -40, 40, -60, 60)
    rolls = [((best_roll + offset + 180) % 360) - 180 for offset in offsets]
    return [by_roll[roll] for roll in rolls if roll in by_roll]


def camera_arc(start, center, direction, half_span_deg=orbit.ARC_HALF_SPAN_DEG):
    for offset in orbit.arc_offsets(orbit.ARC_STEP_DEG, half_span_deg):
        angle = direction * offset
        yield angle, rotate_camera_about_target(start, center, Rotation.from_euler("z", angle, degrees=True))


def join_observation_fragments(candidates, reference, floor_plane):
    """Accept split observations only near the footprint of the single object from the first view."""
    from scipy.spatial import cKDTree

    tolerance = .012
    footprint = np.asarray(reference.footprint_xy, dtype=np.float32)
    if any(cv2.pointPolygonTest(footprint, tuple(map(float, vertex)), True) < -tolerance
           for candidate in candidates for vertex in candidate.footprint_xy):
        return None
    connected = [candidates[0].points_base]
    remaining = list(candidates[1:])
    while remaining:
        tree = cKDTree(np.vstack(connected)[:, :2])
        matching = [i for i, part in enumerate(remaining)
                    if tree.query(part.points_base[:, :2])[0].min() <= tolerance]
        if not matching:
            return None
        for i in reversed(matching):
            connected.append(remaining.pop(i).points_base)
    points = np.vstack(connected)
    boxes = np.asarray([candidate.pixel_bbox for candidate in candidates])
    low = boxes[:, :2].min(axis=0)
    high = boxes[:, 2:].max(axis=0)
    normal, offset = floor_plane
    return perception.Candidate(
        reference.label, points, tuple(map(int, (*low, *high))), points.mean(axis=0),
        float(np.percentile(points @ normal + offset, 97)), min(part.valid_ratio for part in candidates),
        cv2.convexHull(points[:, :2].astype(np.float32)).reshape(-1, 2), np.ptp(points, axis=0),
    )


def join_first_fragments(candidates, floor_plane, tolerance=.015):
    """Merge first-view depth fragments only when all clusters belong to one contiguous object (<= 15 mm gap)."""
    from scipy.spatial import cKDTree

    connected = [candidates[0].points_base]
    remaining = list(candidates[1:])
    while remaining:
        tree = cKDTree(np.vstack(connected)[:, :2])
        matching = [i for i, part in enumerate(remaining)
                    if tree.query(part.points_base[:, :2])[0].min() <= tolerance]
        if not matching:
            return None
        for i in reversed(matching):
            connected.append(remaining.pop(i).points_base)
    points = np.vstack(connected)
    boxes = np.asarray([candidate.pixel_bbox for candidate in candidates])
    low = boxes[:, :2].min(axis=0)
    high = boxes[:, 2:].max(axis=0)
    normal, offset = floor_plane
    return perception.Candidate(
        candidates[0].label, points, tuple(map(int, (*low, *high))), points.mean(axis=0),
        float(np.percentile(points @ normal + offset, 97)), min(part.valid_ratio for part in candidates),
        cv2.convexHull(points[:, :2].astype(np.float32)).reshape(-1, 2), np.ptp(points, axis=0),
    )


def depth_above_floor(depth, camera, transform, floor, floor_band_m):
    points, rows, cols = render.backproject(depth, camera, transform)
    normal, offset = floor
    keep = points @ normal + offset > floor_band_m
    filtered = np.zeros_like(depth)
    filtered[rows[keep], cols[keep]] = depth[rows[keep], cols[keep]]
    return filtered


FLOOR_CLEARANCE_M = 0.006
# Raise the drawer-table collision top above the perforated plate rim (+65 mm over wooden support top)
# and widen the clearance margin during real-robot tray scanning so low oblique views stay clear.
DRAWER_TABLE_SAFE_TOP_Z = 0.030
DRAWER_TABLE_SAFE_Y_MIN = -0.650
DRAWER_TABLE_SAFE_Y_MAX = -0.325
PATH_CLEARANCE_MARGIN_M = 0.020
PLACE_LIFT_HEIGHT_M = 0.100
PLACE_APPROACH_HEIGHT_M = 0.120
PLACE_MIN_ABOVE_Z_M = 0.160
PLACE_RELEASE_GAP_M = 0.004
PLACE_CLEARANCE_MARGIN_M = 0.006
UNKNOWN_BIN_VIEW_HEIGHT_M = 0.400
UNKNOWN_STORAGE_TTS = "등록되지 않은 물체가 확인되어, 3D 스캔 후 별도 보관함에 안전하게 보관할게요."


def compute_unknown_bin_camera_view(arm, calibration, workcell=None, *,
                                    height_m=UNKNOWN_BIN_VIEW_HEIGHT_M,
                                    width_mm=80.0):
    """Find a collision-free joint goal where the RGB camera (+Z) looks straight down at the unknown-bin center."""
    wc = scene.Workcell() if workcell is None else workcell
    mount = np.asarray(calibration, float).copy()
    if np.linalg.norm(mount[:3, 3]) > 2.0:  # caller passed calibration translation in mm
        mount[:3, 3] /= 1000.0
    inv_mount = geometry.invert(mount)

    q_current = np.asarray(arm.request("joints").pos, float)
    tcp, sol_current = arm.tcp()
    T_flange = as_matrix(arm.flange())
    flange_to_grip = geometry.invert(T_flange) @ as_matrix(tcp)
    sim_mount = geometry.invert(robot.flange_pose(q_current)) @ T_flange @ mount

    zone_center = np.asarray(wc.zone.center(), float)
    cam_pos = np.array([zone_center[0], zone_center[1], zone_center[2] + float(height_m)], float)
    R_down = np.array([[1., 0., 0.], [0., -1., 0.], [0., 0., -1.]], float)

    geo = robot.RobotGeometry()
    world = build_scan_world(wc)
    preferred = (sol_current, sol_current ^ 1)
    alternatives = tuple(s for s in range(8) if s not in preferred)

    for solutions in (preferred, alternatives):
        candidates = []
        for roll_deg in range(-180, 180, 15):
            R_cam = Rotation.from_euler("z", float(roll_deg), degrees=True).as_matrix() @ R_down
            T_cam = geometry.make_transform(R_cam, cam_pos)
            T_grip = T_cam @ inv_mount @ flange_to_grip
            target = as_pose(T_grip)
            for cost, sol, goal in arm.camera_ik_options(target, q_current, solutions):
                if abs(goal[4]) <= LAB_CONTROLLER_J5_MAX_DEG:
                    candidates.append((cost, target, goal))
        for _, target, goal in sorted(candidates, key=lambda item: item[0]):
            clr, _ = collision.configuration_clearance(world, geo, goal, width_mm / 1000., sim_mount)
            if clr < PATH_CLEARANCE_MARGIN_M:
                continue
            ok, _, _ = collision.path_clearance(
                world, geo, q_current, goal, width_mm / 1000., sim_mount,
                margin_m=PATH_CLEARANCE_MARGIN_M, max_step_deg=5.0, check_model_limits=False,
            )
            if not ok:
                continue
            self_ok, _, _ = collision.self_collision_free(
                geo, q_current, goal, width_mm / 1000., sim_mount, margin_m=0.025,
            )
            if not self_ok:
                continue
            return target, goal.tolist()
    raise RuntimeError("미인증 물체 보관함 상공의 수직 RGB 카메라 관측 자세를 찾지 못했습니다.")


def plan_fallback_top_grasp(cloud_pts, floor, q_seed, geometry_obj, workcell_world, sim_mount, *, view_dir_xy=None):
    """PCA narrow-axis top-down RG2 grasp fallback when strict pad-normal matching finds no candidate."""
    pts = np.asarray(cloud_pts, float)
    if len(pts) < 10:
        return None
    normal, offset = floor
    normal = np.asarray(normal, float)
    if normal[2] < 0:
        normal, offset = -normal, -offset
    heights = pts @ normal + float(offset)
    above = pts[heights >= 0.006]
    h_above = heights[heights >= 0.006]
    if len(above) < 10:
        return None

    h_max = float(np.percentile(h_above, 98))
    if h_max < 0.012:
        return None
    # Keep upper 70% all the way to the top surface so single-view clouds preserve the true top/back extent
    # and reject low floor-shadow tails.
    upper_cut = min(h_max * 0.30, 0.020)
    band = h_above >= upper_cut
    band_pts = above[band] if int(np.count_nonzero(band)) >= 10 else above
    xy_pts = band_pts[:, :2]

    top_cap_thresh = max(h_max * 0.82, h_max - 0.015)
    cap_mask = h_above >= top_cap_thresh
    top_mask = h_above >= h_max * 0.70
    if int(np.count_nonzero(cap_mask)) >= 20:
        top_xy = above[cap_mask, :2]
    elif int(np.count_nonzero(top_mask)) >= 15:
        top_xy = above[top_mask, :2]
    else:
        top_xy = xy_pts
    xy_center = 0.5 * (np.percentile(top_xy, 5.0, axis=0) + np.percentile(top_xy, 95.0, axis=0))

    centered = xy_pts - xy_center
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    minor_axis = vh[-1]
    yaw_pca = float(math.atan2(minor_axis[1], minor_axis[0]))

    floor_z = float((-offset - normal[0] * xy_center[0] - normal[1] * xy_center[1]) / max(normal[2], 1e-6))
    pad_rel_z = float(np.clip(h_max * 0.45, 0.008, max(0.008, h_max - 0.016)))
    pad_bottom = floor_z + pad_rel_z
    pad_mask = (h_above >= pad_rel_z - 0.005) & (h_above <= pad_rel_z + grasp.PAD_HEIGHT_M + 0.005)
    pad_xy = above[pad_mask, :2] if int(np.count_nonzero(pad_mask)) >= 10 else xy_pts
    max_rg2_w = 0.088

    if view_dir_xy is not None:
        v = np.asarray(view_dir_xy, float)[:2]
        v_norm = float(np.linalg.norm(v))
        if v_norm > 1e-6:
            v = v / v_norm
            perp_yaw = float(math.atan2(v[0], -v[1]))  # perpendicular to camera view ray: both edges visible
            candidate_yaws = [
                perp_yaw,
                perp_yaw + math.pi / 4.0,
                perp_yaw - math.pi / 4.0,
                math.pi / 2.0,
                yaw_pca,
                0.0,
            ]
        else:
            candidate_yaws = [yaw_pca, yaw_pca + math.pi / 2.0, math.pi / 2.0, 0.0]
    else:
        candidate_yaws = [
            yaw_pca,
            yaw_pca + math.pi / 2.0,
            yaw_pca + math.pi / 4.0,
            yaw_pca - math.pi / 4.0,
            math.pi / 2.0,
            0.0,
        ]
    seeds = ([np.asarray(q_seed, float)] if q_seed is not None else []) + list(robot.HOME_SEEDS_DEG)
    feasible = []
    for yaw in candidate_yaws:
        axis_a = np.array([math.cos(yaw), math.sin(yaw)], float)
        axis_b = np.array([-math.sin(yaw), math.cos(yaw)], float)
        sa = (xy_pts - xy_center) @ axis_a
        sb = (top_xy - xy_center) @ axis_b
        sa_pad = (pad_xy - xy_center) @ axis_a
        sb_pad = (pad_xy - xy_center) @ axis_b
        a_lo, a_hi = np.percentile(sa, [1.5, 98.5])
        b_lo, b_hi = np.percentile(sb, [5.0, 95.0])
        width = float(a_hi - a_lo)
        if width > max_rg2_w:
            continue
        width = max(0.014, width)
        # Fallback often sees partial/curved shells whose grazing sides drop out; open slightly wider so jaws clear safely.
        open_width = min(0.104, max(width + 2.0 * grasp.APERTURE_MARGIN_M, min(0.088, width * 1.35 + 0.024)))
        a_mid = 0.5 * (a_lo + a_hi)
        b_mid = 0.5 * (b_lo + b_hi)
        grasp_xy = xy_center + axis_a * a_mid + axis_b * b_mid
        slice_lo, slice_hi = np.percentile(sa_pad, [1.5, 98.5])
        slice_span = float(slice_hi - slice_lo)
        in_pad_b = np.abs(sb_pad - b_mid) <= grasp.PAD_WIDTH_M * 0.5
        pad_sa = sa_pad[in_pad_b]
        left_count = int(np.count_nonzero(pad_sa <= a_lo + 0.007)) if len(pad_sa) else 0
        right_count = int(np.count_nonzero(pad_sa >= a_hi - 0.007)) if len(pad_sa) else 0
        # Reject single-sided thin camera-ray shells or open C-arcs with one missing back face when a solid axis exists.
        is_solid_pair = slice_span >= 0.011 and min(left_count, right_count) >= 3
        T_flange = grasp.flange_for_grasp(grasp_xy, yaw, pad_bottom, width)
        T_pre = T_flange.copy()
        T_pre[2, 3] += grasp.APPROACH_HEIGHT_M

        sol_grasp = robot.solve_ik(T_flange, seeds)
        if sol_grasp is None or abs(sol_grasp[0][4]) > LAB_CONTROLLER_J5_MAX_DEG:
            continue
        sol_pre = robot.solve_ik(T_pre, [sol_grasp[0], *seeds])
        if sol_pre is None or abs(sol_pre[0][4]) > LAB_CONTROLLER_J5_MAX_DEG:
            continue
        if workcell_world is not None and geometry_obj is not None and sim_mount is not None:
            clr_g, _ = collision.configuration_clearance(workcell_world, geometry_obj, sol_grasp[0], open_width, sim_mount)
            clr_p, _ = collision.configuration_clearance(workcell_world, geometry_obj, sol_pre[0], open_width, sim_mount)
            if min(clr_g, clr_p) < 0.004:
                continue
            self_ok, _, _ = collision.self_collision_free(
                geometry_obj, sol_pre[0], sol_grasp[0], open_width, sim_mount, margin_m=0.020,
            )
            if not self_ok:
                continue

        T_tcp = grasp.tcp_pose_from_flange(T_flange)
        z_mid = pad_bottom + grasp.PAD_HEIGHT_M * 0.5
        a3 = np.array([axis_a[0], axis_a[1], 0.0], float)
        b3 = np.array([axis_b[0], axis_b[1], 0.0], float)
        centre_3d = np.array([grasp_xy[0], grasp_xy[1], z_mid], float)
        left = centre_3d - a3 * (width * 0.5)
        right = centre_3d + a3 * (width * 0.5)
        patches = []
        for contact in (left, right):
            hpw = grasp.PAD_WIDTH_M * 0.5
            hph = grasp.PAD_HEIGHT_M * 0.5
            patches.append(np.array([
                contact - b3 * hpw + np.array([0., 0., -hph]),
                contact + b3 * hpw + np.array([0., 0., -hph]),
                contact + b3 * hpw + np.array([0., 0., +hph]),
                contact - b3 * hpw + np.array([0., 0., +hph]),
            ]))
        cand_plan = SimpleNamespace(
            T_flange=T_flange,
            T_tcp=T_tcp,
            yaw_deg=math.degrees(yaw),
            grip_width_m=width,
            open_width_m=open_width,
            contact_centers=np.array([left, right]),
            pad_patches=np.array(patches),
            fallback=True,
        )
        feasible.append((is_solid_pair, width, cand_plan))

    if not feasible:
        return None
    solid = [item for item in feasible if item[0]]
    pool = solid if solid else feasible
    if view_dir_xy is not None:
        return pool[0][2]
    # If PCA's narrowest axis was a hollow single-sided wall (rejected from `solid`), prefer its orthogonal axis over skewed +/-45 deg chords.
    if not feasible[0][0]:
        return pool[0][2]
    return min(pool, key=lambda item: item[1])[2]


def compute_place_poses(pick_T_tcp, object_xy, floor_plane, zone, *,
                        release_gap_m=PLACE_RELEASE_GAP_M,
                        approach_height_m=PLACE_APPROACH_HEIGHT_M,
                        min_above_z_m=PLACE_MIN_ABOVE_Z_M,
                        yaw_offset_deg=0.0):
    """Compute (place_above, place_target) grip-TCP poses (mm / ZYZ deg) centered on the unknown-object bin."""
    pick_T_tcp = np.asarray(pick_T_tcp, float)
    object_xy = np.asarray(object_xy, float)[:2]
    normal, offset = floor_plane
    pick_floor_z = float(-(normal[:2] @ object_xy + offset) / normal[2])
    h_above_floor = max(0.0, float(pick_T_tcp[2, 3]) - pick_floor_z)

    zone_center = np.asarray(zone.center(), float)
    rot_z = geometry.make_transform(Rotation.from_euler("z", float(yaw_offset_deg), degrees=True).as_matrix())
    to_origin = geometry.make_transform(None, [-object_xy[0], -object_xy[1], 0.0])
    to_zone = geometry.make_transform(None, [zone_center[0], zone_center[1], 0.0])
    T_place = to_zone @ rot_z @ to_origin @ pick_T_tcp
    T_place[2, 3] = float(zone_center[2]) + float(release_gap_m) + h_above_floor

    T_above = T_place.copy()
    T_above[2, 3] = max(float(T_place[2, 3]) + float(approach_height_m), float(min_above_z_m))
    return as_pose(T_above), as_pose(T_place)


def build_scan_world(workcell, *, drawer_table_top_z=DRAWER_TABLE_SAFE_TOP_Z, include_inspect_camera=True):
    """Build collision world for on-site scanning with a raised drawer-table safety top."""
    boxes = {name: (center.copy(), size.copy()) for name, (center, size, _) in workcell.boxes().items()}
    if "locker_support" in boxes and drawer_table_top_z is not None:
        center, size = boxes["locker_support"]
        bottom_z = float(center[2] - size[2] / 2.)
        top_z = max(float(center[2] + size[2] / 2.), float(drawer_table_top_z))
        y_min = min(float(center[1] - size[1] / 2.), DRAWER_TABLE_SAFE_Y_MIN)
        y_max = max(float(center[1] + size[1] / 2.), DRAWER_TABLE_SAFE_Y_MAX)
        center[1] = (y_min + y_max) / 2.
        size[1] = y_max - y_min
        center[2] = (bottom_z + top_z) / 2.
        size[2] = top_z - bottom_z
        boxes["locker_support"] = (center, size)
    if include_inspect_camera:
        inspect_cfg = lab.LAB_CONFIG / "inspect-camera.json"
        if inspect_cfg.is_file():
            try:
                raw = json.loads(inspect_cfg.read_text(encoding="utf-8"))
                c_box = raw.get("camera_box_center_m")
                s_box = raw.get("camera_box_size_m")
                if c_box is not None and s_box is not None:
                    boxes["inspect_camera"] = (np.asarray(c_box, float), np.asarray(s_box, float))
            except (OSError, ValueError, TypeError):
                pass
    return collision.MeshWorld(meshes=workcell.zone_meshes(), boxes=boxes)


def scan_model(volume):
    vertices, triangles = volume.object_mesh(floor_clearance_m=FLOOR_CLEARANCE_M)
    if not len(triangles):
        return None, [], {}, [], 0., 0.
    info = nbs.mesh_info(vertices, triangles, volume, 1.5 * volume.voxel)
    components, by_vertex = nbs.border_components(info)
    coverage, _, _, holes = nbs.coverage_estimate(info, components, by_vertex)
    density = float(np.mean(np.clip(info.weight / nbs.PARAMS["weight_full"], 0., 1.)))
    return info, components, by_vertex, holes, coverage, density


def scan_is_sufficient(coverage, density):
    return coverage >= nbs.PARAMS["coverage_target"] and density >= nbs.PARAMS["density_target"]


def _to_gray3(image):
    if image.ndim == 2:
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    return cv2.cvtColor(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)


def _box_iou(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0., x1 - x0) * max(0., y1 - y0)
    if inter <= 0.:
        return 0.
    area_a = max(0., a[2] - a[0]) * max(0., a[3] - a[1])
    area_b = max(0., b[2] - b[0]) * max(0., b[3] - b[1])
    return inter / max(1e-9, area_a + area_b - inter)


def refine_transform_icp(volume, depth_mm, camera, transform, floor, floor_band_m, *,
                         center, radius_m, max_shift_m=0.015, max_rot_deg=5.0):
    """Align a new depth frame against the accumulated TSDF cloud with bounded point-to-plane ICP."""
    import open3d as o3d

    if volume.frames < 1:
        return transform
    target_pts, target_normals = volume.object_cloud(floor_clearance_m=FLOOR_CLEARANCE_M)
    if len(target_pts) < 80:
        return transform
    filtered = depth_above_floor(depth_mm, camera, transform, floor, max(floor_band_m, FLOOR_CLEARANCE_M))
    src_pts, _, _ = render.backproject(filtered, camera, transform)
    if len(src_pts) < 50:
        return transform
    near = np.hypot(src_pts[:, 0] - center[0], src_pts[:, 1] - center[1]) <= radius_m
    src_pts = src_pts[near]
    if len(src_pts) < 50:
        return transform
    src = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(src_pts))
    tgt = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(target_pts))
    tgt.normals = o3d.utility.Vector3dVector(target_normals)
    reg = o3d.pipelines.registration.registration_icp(
        src, tgt, 0.018, np.eye(4),
        o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=25),
    )
    delta = np.asarray(reg.transformation, float)
    shift = float(np.linalg.norm(delta[:3, 3]))
    rot_deg = float(np.degrees(geometry.rotation_angle(delta[:3, :3], np.eye(3))))
    if reg.fitness < 0.30 or shift > max_shift_m or rot_deg > max_rot_deg:
        return transform
    print(f"[ICP 정합] 이동 {shift * 1000:.1f} mm · 회전 {rot_deg:.2f}° · fitness {reg.fitness:.2f}", flush=True)
    return delta @ transform


def clean_cloud(points, normals):
    """Remove sparse floating noise spikes from the extracted TSDF surface cloud."""
    if len(points) < 30:
        return points, normals
    import open3d as o3d

    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    _, ind = pcd.remove_statistical_outlier(nb_neighbors=16, std_ratio=1.8)
    if len(ind) < 20:
        return points, normals
    idx = np.asarray(ind, dtype=int)
    return points[idx], normals[idx]


class Bench:
    def __init__(self, arm, source, mount, corners, session, *, tray_scan, scan_cache=None,
                 item_model=None, item_conf=0.50, model_lock=None):
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data

        self.arm, self.source, self.live_mount, self.session = arm, source, mount, session
        self.tray_scan = tray_scan
        self.scan_cache = Path(scan_cache) if scan_cache is not None else None
        self.item_model = item_model
        self.item_conf = float(item_conf)
        self.model_lock = model_lock
        intr = source.intr
        # Color and aligned depth are read at the lab camera profile, then scaled together.
        self.camera = robot.CameraModel(424, 240, intr.fx / 2, intr.fy / 2, (intr.cx + .5) / 2 - .5, (intr.cy + .5) / 2 - .5)
        lo, hi = corners[:, :2].min(0) + .008, corners[:, :2].max(0) - .008
        if np.any(hi - lo < .05):
            raise ValueError("트레이 경계 폭이 너무 좁습니다.")
        self.roi = np.array([lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]])
        self.floor_z = float(corners[:, 2].mean())
        self.workcell = scene.Workcell()
        self.geometry = robot.RobotGeometry()
        self.world = build_scan_world(self.workcell)
        self.place_world = collision.workcell_world(self.workcell)
        self.width_sample = None
        self.sub = arm.node.create_subscription(JointState, "/onrobot_joint_states", self.on_width, qos_profile_sensor_data)
        self.plan = None
        self.last_cloud = None
        self.last_crop = None
        self.last_classification = None
        self.last_place_info = None

    def close(self):
        sub = getattr(self, "sub", None)
        if sub is not None and getattr(self, "arm", None) is not None and getattr(self.arm, "node", None) is not None:
            try:
                self.arm.node.destroy_subscription(sub)
            except Exception:  # noqa: BLE001
                pass
            self.sub = None

    def on_width(self, msg):
        if "finger_joint" not in msg.name:
            return
        index = msg.name.index("finger_joint")
        if index < len(msg.position):
            angle = msg.position[index]
            # Inverse of the existing RG2 driver's widthToJointValue().
            width = 2000 * (math.cos(angle + .76794) * .055 - .0144 + .108505 * math.cos(1.41371))
            self.width_sample = time.monotonic(), width

    def settled_width(self):
        started = time.monotonic()
        previous = None
        while time.monotonic() - started < 4.0:
            self.arm.rclpy.spin_once(self.arm.node, timeout_sec=.12)
            sample = self.width_sample
            if sample is None or sample[0] <= started or sample == previous:
                continue
            if previous and sample[0] - previous[0] >= .20:
                if abs(sample[1] - previous[1]) < 1.5 and math.isfinite(sample[1]):
                    return sample[1]
                previous = sample
            elif previous is None:
                previous = sample
        raise RuntimeError("RG2 폭 피드백을 확인하지 못했습니다. /onrobot_joint_states를 확인하세요.")

    def observe(self, *, show_candidate=False, reference=None):
        from track_card import angular_error

        self.arm.require_standby()
        before = self.arm.flange()
        colors, depths = [], []
        for _ in range(5):
            color, depth = self.source.read()
            if color is None or depth is None:
                raise RuntimeError("리얼센스 컬러 또는 정렬된 깊이 프레임이 없습니다.")
            colors.append(color)
            depths.append(cv2.resize(depth, (424, 240), interpolation=cv2.INTER_NEAREST))
        after = self.arm.flange()
        if math.dist(before[:3], after[:3]) > .5 or angular_error(before, after) > .25:
            raise RuntimeError("촬영 중 플랜지 자세가 변했습니다.")
        transform = as_matrix(after) @ self.live_mount
        depth = np.median(depths, axis=0).astype(np.float32)
        valid = depth > 0
        if valid.any():
            smooth = cv2.bilateralFilter(depth, d=5, sigmaColor=6.0, sigmaSpace=5.0)
            depth = np.where(valid & (np.abs(smooth - depth) <= 4.0), smooth, depth)
        image = colors[len(colors) // 2]
        fallback_floor = (
            (self.floor, getattr(self, "floor_band_m", 0.003))
            if reference is not None and getattr(self, "floor", None) is not None
            else None
        )
        result = perception.find_candidates(depth, self.camera, transform, self.roi, self.floor_z,
                                            floor_depth_step_m=self.source.depth_scale_mm / 1000.,
                                            fallback_floor=fallback_floor)
        if result.status != "OK":
            raise RuntimeError(f"트레이에서 유효한 미확인 물체를 찾지 못했습니다. ({result.status})")
        if result.floor_rms_m > .004 or result.floor_plane[0][2] < .98:
            raise RuntimeError("트레이 평면 관측이 불안정합니다.")
        if len(result.candidates) == 1:
            candidate, = result.candidates
        elif reference is not None:
            candidate = join_observation_fragments(result.candidates, reference, result.floor_plane)
            if candidate is None:
                raise RuntimeError(f"깊이 군집 {len(result.candidates)}개가 기존 물체의 한 관측으로 이어지지 않습니다.")
            print(f"[프레임 사용] 깊이 군집 {len(result.candidates)}개를 기존 물체의 관측으로 합쳤습니다.", flush=True)
        else:
            candidate = join_first_fragments(result.candidates, result.floor_plane)
            if candidate is None:
                raise RuntimeError(f"첫 관측에 깊이 군집이 {len(result.candidates)}개로 나뉘었습니다. 위치를 바꿔 다시 스캔하세요.")
            print(f"[첫 관측 병합] 인접 깊이 군집 {len(result.candidates)}개를 한 물체로 합쳤습니다.", flush=True)
        if show_candidate:
            crop = crop_jpeg(image, self._image_bbox(image, candidate.pixel_bbox))
            self.last_crop = crop
            self.session.update(crop=crop)
        return image, depth, transform, result.floor_plane, result.floor_band_m, candidate

    def _image_bbox(self, image, pixel_bbox):
        cam = getattr(self, "camera", None)
        if cam is None or not getattr(cam, "width", 0) or not getattr(cam, "height", 0):
            return pixel_bbox
        h, w = image.shape[:2]
        sx, sy = w / cam.width, h / cam.height
        x0, y0, x1, y1 = pixel_bbox
        return (int(round(x0 * sx)), int(round(y0 * sy)), int(round(x1 * sx)), int(round(y1 * sy)))

    def validate_same(self, observation, xy_limit):
        _, _, _, floor, _, candidate = observation
        n, d = self.floor
        measured_floor_z = -(floor[0][:2] @ self.center[:2] + floor[1]) / floor[0][2]
        measured_error = abs(n @ [*self.center[:2], measured_floor_z] + d)
        shift = np.linalg.norm(candidate.centroid[:2] - self.candidate.centroid[:2])
        if measured_error > .012 or shift > xy_limit or abs(candidate.height_m - self.candidate.height_m) > .028:
            raise RuntimeError("다른 시점에서 대상 위치 또는 바닥 높이가 맞지 않습니다.")

    def check_mount(self):
        if self.arm.request("tcp_name").info != "grip":
            raise RuntimeError("활성 TCP를 grip으로 지정하세요.")
        q = np.asarray(self.arm.request("joints").pos)
        tcp, _ = self.arm.tcp()
        T_flange = as_matrix(self.arm.flange())
        computed = grasp.tcp_pose_from_flange(robot.flange_pose(q))
        if np.linalg.norm(computed[:3, 3] - np.asarray(tcp[:3]) / 1000) > .012:
            raise RuntimeError("실기 TCP와 가상 로봇 운동학의 위치 차이가 커 경로 검사를 사용할 수 없습니다.")
        self.flange_to_grip = geometry.invert(T_flange) @ as_matrix(tcp)
        self.sim_mount = geometry.invert(robot.flange_pose(q)) @ T_flange @ self.live_mount

    def current_waypoint(self):
        target, solution = self.arm.tcp()
        return JointWaypoint(target, np.asarray(self.arm.request("joints").pos, float), solution)

    def check_joint_path(self, q, goal, width_mm, obstacle):
        ok, _, where = collision.path_clearance(self.world, self.geometry, q, goal, width_mm / 1000.,
                                               self.sim_mount, margin_m=PATH_CLEARANCE_MARGIN_M, check_model_limits=False)
        if not ok:
            raise ViewRejected(f"가상 작업대 기준 관절 경로 간섭: {where[0]}")
        if self.geometry is not None:
            self_ok, dist, pair = collision.self_collision_free(
                self.geometry, q, goal, width_mm / 1000., self.sim_mount, margin_m=.025
            )
            if not self_ok:
                raise ViewRejected(f"로봇 링크 간 자기 충돌 위험({pair}: {dist * 1000:.1f} mm)")
        if obstacle is not None:
            # At pre-grasp the tool must approach above the detected object's bounding box.
            for step in collision.interpolate_joints(q, goal):
                parts = self.geometry.robot_points(step, width_mm / 1000., self.sim_mount)
                tool = np.vstack([points for name, points in parts.items() if name.startswith(("rg2", "camera", "bracket"))])
                if np.min(collision.box_signed_distance(tool, *obstacle)) < .008:
                    raise ViewRejected("이동 경로가 감지한 물체에 너무 가깝습니다.")
    def move_joint(self, target, width_mm, obstacle=None, *, planned=None, previous=None):
        from track_card_v2 import PathRejected
        from track_card_v4 import MoveArrivalMismatch, verify_move_arrival

        current = self.current_waypoint()
        start, q = current.target, current.joints
        if planned is None:
            try:
                goal = self.arm.camera_target_joints(target, q, current.solution)
            except PathRejected as error:
                raise ViewRejected(str(error)) from error
        else:
            self.arm.require_path_start(previous.target)
            if np.max(np.abs(q - previous.joints)) > 2.:
                raise RuntimeError("실측 관절 자세가 미리 검증한 경로의 출발 자세와 다릅니다.")
            goal = planned.joints
        self.arm.view_joints.setdefault(tuple(start), q.tolist())
        self.check_joint_path(q, goal, width_mm, obstacle)
        self.arm.require_path_start(start)
        speed = 12.
        max_rotation = float(np.max(np.abs(goal - q)))
        timeout = max(30., 2. * max_rotation / speed + 15.)
        self.arm.request("view_movej", timeout=timeout, pos=goal.tolist(), vel=speed, acc=18.,
                         radius=0., mode=0, sync_type=0)
        try:
            verify_move_arrival(self.arm, target)
        except MoveArrivalMismatch as error:
            # The controller may reject a goal while the ROS service still reports success.
            # Only try another roll if the controller is still at the checked start pose.
            self.arm.require_path_start(start)
            raise ViewRejected(f"컨트롤러가 목표 자세에 도달하지 않았습니다. {error}") from error
        self.arm.view_joints[tuple(target)] = goal.tolist()

    def plan_observation(self, camera_pose, width_mm, previous, *, deadline=None):
        """Find a grip pose and controller-verified joint path before asking the arm to move."""
        camera_to_flange = geometry.invert(self.live_mount)
        camera_to_grip = camera_to_flange @ self.flange_to_grip
        rolls = inboard_observation_poses(camera_pose, self.center, camera_to_flange, camera_to_grip)
        preferred = (previous.solution, previous.solution ^ 1)
        alternatives = tuple(solution for solution in range(8) if solution not in preferred)
        reasons = set()
        for solutions in (preferred, alternatives):
            for radius, roll, grip in rolls:
                if deadline is not None and time.monotonic() > deadline:
                    raise ViewRejected("관측 경로 탐색 시간 초과")
                target = as_pose(grip)
                options = self.arm.camera_ik_options(target, previous.joints, solutions)
                for _, solution, goal in sorted(options, key=lambda option: option[0]):
                    if abs(goal[4]) > LAB_CONTROLLER_J5_MAX_DEG:
                        reasons.add("컨트롤러 J5 범위 밖")
                        continue
                    try:
                        self.check_joint_path(previous.joints, goal, width_mm, self.object_box)
                    except ViewRejected as error:
                        reasons.add(str(error))
                        continue
                    return ObservationWaypoint(target, goal, solution, camera_pose, roll, radius)
        reason = " / ".join(sorted(reasons)) or "카메라 롤 또는 컨트롤러 IK/FK 결과 없음"
        raise ViewRejected(reason)

    def move_to_tray_scan(self, width_mm):
        from track_card import angular_error

        current, _ = self.arm.tcp()
        if self.tray_scan is None:
            joints = list(LAB_TRAY_SCAN_JOINTS)
            target = list(self.arm.request("view_fk", pos=joints, ref=0).conv_posx)
        else:
            joints = self.tray_scan.get("joints")
            target = list(self.tray_scan["tcp"])
        if len(target) != 6 or not all(math.isfinite(value) for value in target):
            raise ViewRejected("트레이 스캔 자세의 TCP 값이 유효하지 않습니다.")
        if joints is not None:
            self.arm.view_joints[tuple(target)] = joints
        at_pose = math.dist(current[:3], target[:3]) <= 2. and angular_error(current, target) <= 1.
        if at_pose and joints is not None:
            measured = self.arm.request("joints").pos
            at_pose = max(abs(math.remainder(a - b, 360.)) for a, b in zip(measured, joints, strict=True)) <= 2.
        if at_pose:
            return
        print(f"[tray_scan] TCP {[round(v, 1) for v in target]} · 관절 {joints}", flush=True)
        self.move_joint(target, width_mm)

    def classify_candidate(self, image, candidate):
        """Run the registered-item YOLO model on the first frame; return (is_known, label, conf, summary)."""
        model = getattr(self, "item_model", None)
        if model is None:
            return False, None, 0.0, "미확인 물체 (분류 모델 미사용)"
        threshold = float(getattr(self, "item_conf", 0.50))
        lock = getattr(self, "model_lock", None)
        if lock is not None:
            with lock:
                res = model.predict(image, conf=0.15, iou=0.5, imgsz=640, verbose=False)[0]
        else:
            res = model.predict(image, conf=0.15, iou=0.5, imgsz=640, verbose=False)[0]
        names = getattr(model, "names", None) or {}
        best_label, best_conf = None, 0.0
        if res.boxes is not None and len(res.boxes):
            cand_box = self._image_bbox(image, candidate.pixel_bbox)
            cx = (cand_box[0] + cand_box[2]) / 2.
            cy = (cand_box[1] + cand_box[3]) / 2.
            for box, score, cls_id in zip(
                res.boxes.xyxy.cpu().numpy(),
                res.boxes.conf.cpu().numpy(),
                res.boxes.cls.cpu().numpy().astype(int),
            ):
                inside = box[0] <= cx <= box[2] and box[1] <= cy <= box[3]
                if (_box_iou(cand_box, box) >= 0.25 or inside) and float(score) > best_conf:
                    best_conf = float(score)
                    best_label = str(names.get(int(cls_id), cls_id) if isinstance(names, dict) else names[int(cls_id)])
        if best_label is not None and best_conf >= threshold:
            summary = f"등록 물품: {best_label} ({best_conf:.0%})"
            print(f"[물체 분류] {summary} · 기준 {threshold:.0%} 이상 → 스캔 생략", flush=True)
            return True, best_label, best_conf, summary
        if best_label is not None:
            summary = f"미확인 물체 · 최고 유사 {best_label} ({best_conf:.0%})"
        else:
            summary = "미확인 물체 · 등록 모델 미검출"
        print(f"[물체 분류] {summary} → 3D 스캔 진행", flush=True)
        return False, best_label, best_conf, summary

    def integrate(self, volume, observation):
        _, depth, transform, floor, floor_band_m, _ = observation
        if getattr(self, "use_icp", True) and volume.frames >= 1:
            try:
                transform = refine_transform_icp(
                    volume, depth, self.camera, transform, floor, floor_band_m,
                    center=self.center, radius_m=getattr(volume, "radius", 0.095),
                )
            except Exception as error:
                print(f"[ICP 생략] {error}", flush=True)
        volume.integrate(depth_above_floor(depth, self.camera, transform, floor, floor_band_m), transform)
        print(f"[트레이 평면] 실측 노이즈 기준 {floor_band_m * 1000:.2f} mm", flush=True)
        cloud, normals = volume.object_cloud(floor_clearance_m=FLOOR_CLEARANCE_M)
        cloud, normals = clean_cloud(cloud, normals)
        vertices, triangles = volume.object_mesh(floor_clearance_m=FLOOR_CLEARANCE_M)
        filled_vertices, filled_triangles, estimated = volume.filled_mesh(floor_clearance_m=FLOOR_CLEARANCE_M)
        self.session.update(frames=volume.frames, cloud=self.display(cloud),
                            surface={"vertices": self.display(vertices), "triangles": triangles.tolist()},
                            filled={"vertices": self.display(filled_vertices), "triangles": filled_triangles.tolist(),
                                    "estimated": estimated.astype(int).tolist()})
        return cloud, normals

    def display(self, points):
        return np.round((points - self.center) * 1000., 2).tolist()

    def capture_initial_arc(self, start, width, origin, capture, frame_count):
        """Preflight the arc from an endpoint, then sweep through it in a single direction."""
        arc = list(reversed(list(camera_arc(start, self.center, -1))))
        arc += [(0., start), *camera_arc(start, self.center, 1)]
        if arc[0][1][1, 3] < arc[-1][1][1, 3]:
            arc.reverse()  # Try the BASE +Y endpoint first.
        best = []
        for order in (arc, arc[::-1]):
            path = []
            previous = origin
            for angle, pose in order:
                try:
                    view = self.plan_observation(pose, width, previous, deadline=time.monotonic() + 10.)
                except ViewRejected as error:
                    print(f"[원호 계획 제외] BASE 방위 {camera_azimuth(pose, self.center):+.1f}° · {error}", flush=True)
                    break
                path.append((angle, view))
                previous = view
            if len(path) > len(best):
                best = path
            if len(path) == len(arc):
                break

        if len(best) < 2:
            return [], 0
        print(f"[원호 계획] 기준 {best[0][0]:+.0f}° → {best[-1][0]:+.0f}° · {len(best)}/{len(arc)} 자세", flush=True)
        previous = origin
        reached = []
        fused = 0
        for angle, view in best:
            result = capture(view, previous)
            print(f"[원호] 기준 {angle:+.0f}° · BASE 방위 {camera_azimuth(view.camera, self.center):+.1f}° · {result}",
                  flush=True)
            if result == "move_rejected":
                break
            reached.append(angle)
            fused += result == "fused"
            previous = view
            self.session.update(message=f"한 방향 원호 · 현재 {angle:+.0f}° · 깊이 {frame_count()}프레임 융합")
        return reached, fused

    def capture_remaining_arc(self, start, reached, width, capture):
        """Continue in the same azimuth direction until the first viewpoint is reached again."""
        if len(reached) < 2:
            return [], 0
        direction = 1 if reached[-1] > reached[0] else -1
        swept = abs(reached[-1] - reached[0])
        distance = float(np.linalg.norm(start[:3, 3] - self.center))
        shorter = max(.31, distance - .03)
        base_azimuth = camera_azimuth(start, self.center)
        previous = self.current_waypoint()
        continued = []
        fused = 0
        for step in orbit.arc_offsets(orbit.ARC_STEP_DEG, 360. - swept):
            angle = reached[-1] + direction * step
            azimuth = math.remainder(base_azimuth + angle, 360.)
            self.session.update(message=f"360° 원호 경로 확인 · BASE 방위 {azimuth:+.0f}°")
            for tilt, range_m in ((35., distance), (24., distance), (35., shorter), (24., shorter)):
                pose = orbit.camera_pose(self.center, azimuth, tilt, range_m, 0.)
                try:
                    view = self.plan_observation(pose, width, previous, deadline=time.monotonic() + 4.)
                except ViewRejected as error:
                    print(f"[360° 계획 제외] BASE 방위 {azimuth:+.1f}° · 기울기 {tilt:.0f}° · "
                          f"거리 {range_m * 1000:.0f} mm · {error}", flush=True)
                    continue
                result = capture(view, previous)
                print(f"[360° 원호] BASE 방위 {azimuth:+.1f}° · 기울기 {tilt:.0f}° · "
                      f"거리 {range_m * 1000:.0f} mm · {result}", flush=True)
                if result != "move_rejected":
                    continued.append(angle)
                    fused += result == "fused"
                    previous = view
                    break
            else:
                print(f"[360° 미도달] BASE 방위 {azimuth:+.1f}°", flush=True)
        return continued, fused

    def capture_extra_views(self, volume, grid, capture, distance, attempted, camera_now, *, width):
        p = nbs.PARAMS
        center = self.center
        ring = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        radius = float(np.max(self.candidate.extent_m[:2]) / 2 + .02)
        xy = center[:2] + radius * np.column_stack((np.cos(ring), np.sin(ring)))
        half_height = self.candidate.height_m / 2
        roi = np.vstack([np.column_stack((xy, np.full(len(xy), z)))
                         for z in (center[2] - half_height, center[2] + half_height)])

        def eligible(pose):
            return not any(np.linalg.norm(pose[:3, 3] - old[:3, 3]) < .025 and
                           pose[:3, 2] @ old[:3, 2] > .985 for old in attempted)

        mode, previous, n_scans = "boundary", None, 1
        for iteration in range(p["n_abort"] + 1):
            info, components, by_vertex, holes, coverage, density = scan_model(volume)
            self.session.update(phase="coverage", coverage=coverage,
                                message=f"표면 복원 추정 {coverage:.0%} · 깊이 밀도 {density:.0%}")
            if scan_is_sufficient(coverage, density):
                return coverage, density, "복원 기준 충족"
            if info is None or iteration == p["n_abort"]:
                return coverage, density, "관측 표면 없음" if info is None else "추가 촬영 횟수 소진"
            if mode == "boundary" and previous is not None and coverage - previous < p["stagnation"]:
                mode = "hole"
            previous = coverage
            feats = nbs.voxel_features(info, p)
            chosen = False
            previous_joints = self.current_waypoint()
            modes = (mode, "hole" if mode == "boundary" else "boundary", "frontier")
            for kind in modes:
                if kind == "boundary":
                    boundaries = nbs.detect_boundaries(info, components, by_vertex, p)
                    candidates = nbs.boundary_candidates(info, boundaries, volume, grid, self.camera,
                                                         roi, p, distance, float(np.ptp(info.vertices, axis=0).max()))
                elif kind == "hole":
                    candidates = nbs.hole_candidates(info, holes, grid, p, distance, center)
                else:
                    # Large missing faces may not produce a closed mesh boundary for Hole Rescan.
                    candidates = [nbs.Candidate(orbit.camera_pose(center, az, tilt, distance, 0.),
                                                center, center[None], kind)
                                  for tilt in (35., 24., 48.) for az in range(-180, 180, 30)]
                    shorter = max(.31, distance - .03)
                    candidates += [nbs.Candidate(orbit.camera_pose(center, az, 35., shorter, 0.),
                                                 center, center[None], kind) for az in range(-180, 180, 30)]
                scored = nbs.rank_candidates(candidates, self.camera, grid, feats, p, distance, n_scans,
                                             camera_now(), eligible=eligible, replan=kind != "frontier")
                print(f"[다음 촬영 평가] {kind} · 후보 {len(candidates)} · 평가 가능 {len(scored)}", flush=True)
                deadline = time.monotonic() + p["plan_time_s"]
                for score, _, variants, parts in scored[:p["max_replanned_candidates"]]:
                    for pose, _, _, _ in variants[:p["max_variants_ik"]]:
                        if time.monotonic() > deadline:
                            break
                        if not eligible(pose):
                            continue
                        attempted.append(pose)
                        azimuth = camera_azimuth(pose, center)
                        try:
                            view = self.plan_observation(pose, width, previous_joints, deadline=deadline)
                        except ViewRejected as error:
                            print(f"[추가 촬영 사전 제외] BASE 방위 {azimuth:+.1f}° · {error}", flush=True)
                            continue
                        self.session.update(phase="orbit", message=f"다음 촬영 · {kind} · BASE 방위 {azimuth:+.0f}°")
                        print(f"[추가 촬영 후보] {kind} · BASE 방위 {azimuth:+.1f}° · "
                              f"효용 {score:.3f} · 관측 이득 {parts['gain']:.3f}", flush=True)
                        result = capture(view, previous_joints)
                        print(f"[추가 촬영 결과] {result}", flush=True)
                        if result != "move_rejected":
                            chosen = True
                            if kind != "frontier":
                                mode = kind
                            n_scans += result == "fused"
                            break
                    if chosen or time.monotonic() > deadline:
                        break
                if chosen:
                    break
            if not chosen:
                return coverage, density, "도달 가능한 추가 촬영 후보 없음"

    def inspect(self):
        """Move to tray_scan pose, classify the object, and enable Start Scan only if unknown."""
        self.plan = None
        self.check_mount()
        width = self.settled_width()
        self.move_to_tray_scan(width)
        self.session.update(message="트레이 관측 자세에 도착했습니다. 물체를 분류합니다.")
        origin = self.current_waypoint()
        self.home = origin.target
        first_image, _, _, self.floor, self.floor_band_m, self.candidate = self.observe(show_candidate=True)
        is_known, _, _, cls_summary = self.classify_candidate(first_image, self.candidate)
        if is_known:
            self.session.update(
                status="ready", phase="overview", classification=cls_summary,
                can_scan=False, can_lift=False,
                message=f"{cls_summary} · 등록 물품이므로 스캔할 수 없습니다. 물체를 바꾼 뒤 다시 분류하세요.",
            )
            return
        self.session.update(
            status="ready", phase="overview", classification=cls_summary,
            can_scan=True, can_lift=False,
            message=f"{cls_summary} · 미확인 물체 확인 완료 · 스캔 시작을 누르세요.",
        )

    def scan(self):
        self.plan = None
        self.check_mount()
        width = self.settled_width()
        self.move_to_tray_scan(width)
        self.session.update(message="트레이 관측 자세에 도착했습니다. 첫 깊이 영상을 촬영합니다.")
        origin = self.current_waypoint()
        self.home = origin.target
        first_image, _, initial, self.floor, self.floor_band_m, self.candidate = first = self.observe(show_candidate=True)
        is_known, known_label, known_conf, cls_summary = self.classify_candidate(first_image, self.candidate)
        self.last_classification = cls_summary
        self.session.update(classification=cls_summary)
        if is_known:
            self.session.update(
                status="ready", phase="overview", can_scan=False, can_lift=False,
                message=f"{cls_summary} · 등록 물품이 감지되어 스캔을 취소했습니다.",
            )
            return
        normal, offset = self.floor
        center_xy = self.candidate.centroid[:2]
        floor_z = -(normal[:2] @ center_xy + offset) / normal[2]
        self.center = np.array([*center_xy, floor_z + self.candidate.height_m / 2.])
        lo, hi = self.candidate.points_base.min(0), self.candidate.points_base.max(0)
        self.object_box = (lo + hi) / 2, hi - lo
        radius = min(.095, float(np.max(self.candidate.extent_m[:2])) / 2 + .026)
        self.session.update(phase="orbit",
                            message=f"{cls_summary} · 원호의 관측 지점에서 정지해 깊이 영상을 촬영합니다.")
        volume = fusion.TsdfFusion(
            self.camera, self.center, radius, self.floor,
            trunc_m=0.009, edge_jump_m=0.012,
        )
        cloud, normals = self.integrate(volume, first)
        visited = [self.home]
        points = self.candidate.points_base
        grid = fusion.CoverageGrid(points.min(0) - [.012, .012, self.candidate.height_m + .002],
                                   points.max(0) + [.012, .012, .015], self.floor)
        grid.integrate(first[1], self.camera, initial)
        current_camera = initial[:3, 3]
        arc_captures = []

        def capture_view(view, previous):
            nonlocal cloud, normals, current_camera
            try:
                self.move_joint(view.target, width, self.object_box, planned=view, previous=previous)
            except ViewRejected as error:
                print(f"[관측 생략] {error}", flush=True)
                return "move_rejected"
            visited.append(view.target)
            current_camera = view.camera[:3, 3]
            print(f"[관측 자세] 카메라 롤 {view.roll_deg:+d}° · "
                  f"그리퍼 TCP 반경 {view.tcp_radius_m * 1000:.0f} mm", flush=True)
            try:
                observed = self.observe(reference=self.candidate)
                self.validate_same(observed, .040)
            except RuntimeError as error:
                print(f"[프레임 제외] {error}", flush=True)
                return "frame_rejected"
            cloud, normals = self.integrate(volume, observed)
            grid.integrate(observed[1], self.camera, observed[2])
            arc_captures.append(observed[2])
            return "fused"

        start = oblique_arc_start(initial, self.center)
        reached, fused = self.capture_initial_arc(start, width, origin, capture_view, lambda: volume.frames)
        continued, continued_fused = self.capture_remaining_arc(start, reached, width, capture_view)
        total_poses = int(360. / orbit.ARC_STEP_DEG) + 1  # includes the return to the first azimuth
        reached_count = len(reached) + len(continued)
        primary = ("360° 원호 전체 도달" if reached_count == total_poses else "360° 원호 일부 자세 미도달")
        primary += f" · {reached_count}/{total_poses} 자세 · {fused + continued_fused}프레임"
        distance = np.linalg.norm(start[:3, 3] - self.center)
        coverage, density, reason = self.capture_extra_views(volume, grid, capture_view, distance,
                                                              [initial, *arc_captures], lambda: current_camera, width=width)
        arc_result = f"{primary} · 총 {volume.frames}프레임 · {reason}"
        print(f"[스캔 종료] {arc_result}", flush=True)
        if volume.frames < 2 and len(cloud) < 10:
            plan, result = None, None
        else:
            fallback_view_dir = None
            if volume.frames < 2 or coverage < 0.65:
                fallback_view_dir = self.center[:2] - np.asarray(self.home[:2], float) / 1000.
            plan, result = self.prepare_scan_grasp(
                cloud, normals, coverage, density, arc_result, origin.joints,
                fallback_view_dir_xy=fallback_view_dir,
            )
            if getattr(self, "scan_cache", None) is not None:
                self.save_scan_cache(self.scan_cache, plan, result)
        self.session.update(phase="returning", coverage=coverage, can_lift=False,
                            message=f"{arc_result} · 최초 관측 자세로 복귀합니다.")
        if len(visited) > 1:
            try:
                self.move_joint(self.home, width, self.object_box)
            except ViewRejected:
                for pose in reversed(visited[:-1]):
                    self.move_joint(pose, width, self.object_box)
        if result is None:
            raise RuntimeError(f"{arc_result} · 서로 다른 관측 자세에서 확보한 유효 깊이가 부족합니다.")
        self.last_cloud = np.asarray(cloud, float).copy()
        self.plan = plan
        self.session.update(**result)

    def prepare_scan_grasp(self, cloud, normals, coverage, density, arc_result, home_joints, *, fallback_view_dir_xy=None):
        quality = f"표면 복원 추정 {coverage:.0%} · 깊이 밀도 {density:.0%}"
        print(f"[복원 평가] {quality}", flush=True)
        ready = scan_is_sufficient(coverage, density)
        detail = f"{arc_result} · {quality}"
        self.session.update(phase="grasp_planning", message="관측 점군으로 RG2의 두 접촉면을 계산합니다.")
        context = SimpleNamespace(floor_plane=self.floor, q_current=home_joints, geometry=self.geometry,
                                  workcell=self.workcell, world_planner=self.world,
                                  cal=SimpleNamespace(T_flange_cam_cal=self.sim_mount))
        stats = {}
        plan = grasp.plan_grasp(context, cloud, normals, stats=stats)
        used_fallback = False
        if plan is None:
            print(f"[파지 후보 없음 · PCA 폴백 시도] {stats}", flush=True)
            if fallback_view_dir_xy is None and coverage < 0.65 and getattr(self, "home", None) is not None and getattr(self, "center", None) is not None:
                fallback_view_dir_xy = self.center[:2] - np.asarray(self.home[:2], float) / 1000.
            plan = plan_fallback_top_grasp(
                cloud, self.floor, home_joints, self.geometry, self.world, self.sim_mount,
                view_dir_xy=fallback_view_dir_xy,
            )
            used_fallback = plan is not None
        if plan is None:
            print(f"[파지 후보 없음] {stats}", flush=True)
            return None, dict(status="failed", phase="grasp_planning", can_lift=False,
                              message=f"{detail} · 표시할 파지 후보 없음")
        left, right = plan.contact_centers
        middle = (left + right) / 2
        enabled = not self.session.scan_only
        grasp_display = dict(ok=True, review_only=not enabled, closing_axis=self.display(plan.contact_centers),
                             contacts=self.display(plan.contact_centers),
                             pads=[self.display(np.vstack((patch, patch[:1]))) for patch in plan.pad_patches],
                             approach=self.display(np.array([middle + [0., 0., .03], middle])),
                             grip_width_mm=round(plan.grip_width_m * 1000, 1))
        label = "PCA 최소폭 폴백 파지 축" if used_fallback else ("복원 기준 미달 · 계산된 파지 축" if not ready else "파지 축 표시")
        self.session.update(grasp={**grasp_display, "review_only": True}, can_lift=False)
        result = dict(status="complete", phase="grasp_planning", grasp=grasp_display, can_lift=enabled,
                      message=f"{detail} · {label}" + (" · 확인 후 파지·적재" if enabled else ""))
        return plan, result

    def save_scan_cache(self, path, plan, result):
        path = Path(path)
        snapshot = {**self.session.snapshot(), **result}
        plan_payload = None
        if plan is not None:
            plan_payload = {
                "T_tcp": np.asarray(plan.T_tcp, float).tolist(),
                "grip_width_m": float(plan.grip_width_m),
                "open_width_m": float(plan.open_width_m),
            }
        payload = {
            "home": [float(v) for v in self.home],
            "center": np.asarray(self.center, float).tolist(),
            "floor": [np.asarray(self.floor[0], float).tolist(), float(self.floor[1])],
            "candidate": {
                "centroid": np.asarray(self.candidate.centroid, float).tolist(),
                "height_m": float(self.candidate.height_m),
            },
            "object_box": [np.asarray(self.object_box[0], float).tolist(),
                           np.asarray(self.object_box[1], float).tolist()],
            "plan": plan_payload,
            "state": {k: snapshot.get(k) for k in ("frames", "cloud", "surface", "filled", "crop", "grasp", "coverage", "message")},
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        print(f"[스캔 저장] {path}", flush=True)

    def load_scan_cache(self, path, *, replan=False):
        path = Path(path)
        if not path.exists():
            raise RuntimeError(f"저장된 스캔 결과가 없습니다: {path}")
        payload = json.loads(path.read_text(encoding="utf-8"))
        self.home = [float(v) for v in payload["home"]]
        self.center = np.asarray(payload["center"], float)
        self.floor = (np.asarray(payload["floor"][0], float), float(payload["floor"][1]))
        self.candidate = SimpleNamespace(
            centroid=np.asarray(payload["candidate"]["centroid"], float),
            height_m=float(payload["candidate"]["height_m"]),
        )
        self.object_box = (np.asarray(payload["object_box"][0], float),
                           np.asarray(payload["object_box"][1], float))
        saved_state = payload.get("state") or {}
        saved_cloud = saved_state.get("cloud") or []
        if saved_cloud:
            self.last_cloud = self.center + np.asarray(saved_cloud, float) / 1000.0
        self.last_crop = saved_state.get("crop")
        plan_data = payload.get("plan")
        if plan_data is not None and not replan:
            self.plan = SimpleNamespace(
                T_tcp=np.asarray(plan_data["T_tcp"], float),
                grip_width_m=float(plan_data["grip_width_m"]),
                open_width_m=float(plan_data["open_width_m"]),
            )
        else:
            if self.last_cloud is None or len(self.last_cloud) < 10:
                raise RuntimeError("저장된 스캔에 재계산할 점군이 없습니다.")
            self.check_mount()
            origin = self.current_waypoint()
            recomputed = plan_fallback_top_grasp(
                self.last_cloud, self.floor, origin.joints, self.geometry, self.world, self.sim_mount,
            )
            if recomputed is None:
                raise RuntimeError("저장된 스캔 점군으로 실행 가능한 파지 계획을 계산하지 못했습니다.")
            self.plan = recomputed
        enabled = not self.session.scan_only
        grasp_display = saved_state.get("grasp")
        if isinstance(grasp_display, dict):
            grasp_display = {**grasp_display, "review_only": not enabled}
        self.session.update(
            status="complete",
            phase="grasp_planning",
            frames=saved_state.get("frames", 0),
            cloud=saved_cloud,
            surface=saved_state.get("surface"),
            filled=saved_state.get("filled"),
            crop=saved_state.get("crop"),
            grasp=grasp_display,
            coverage=saved_state.get("coverage"),
            can_lift=enabled,
            lift_started=False,
            message="저장된 스캔·파지 결과를 불러왔습니다" + (" · 확인 후 파지·적재" if enabled else ""),
        )
        print(f"[스캔 불러오기] {path} · 재스캔 없이 파지·적재 가능", flush=True)

    def quick_scan_for_place(self):
        """Capture one live tray depth snapshot, compute a collision-checked top-down grasp, and save scan cache."""
        self.check_mount()
        width = self.settled_width()
        if width > 65.0:
            self.arm.gripper(str(lab.RG2_IDLE_OPENING))
            width = self.settled_width()
        self.move_to_tray_scan(width)
        origin = self.current_waypoint()
        self.home = origin.target
        image, _, _, self.floor, self.floor_band_m, candidate = self.observe(show_candidate=True)
        self.candidate = candidate
        normal, offset = self.floor
        center_xy = candidate.centroid[:2]
        floor_z = -(normal[:2] @ center_xy + offset) / normal[2]
        self.center = np.array([*center_xy, floor_z + candidate.height_m / 2.])
        lo, hi = candidate.points_base.min(0), candidate.points_base.max(0)
        self.object_box = (lo + hi) / 2, hi - lo
        self.last_cloud = np.asarray(candidate.points_base, float).copy()
        self.last_classification = "미확인 물체 (단컷 스캔)"
        cam_xy = np.asarray(self.home[:2], float) / 1000.0
        view_dir_xy = self.center[:2] - cam_xy
        plan = plan_fallback_top_grasp(
            self.last_cloud, self.floor, origin.joints, self.geometry, self.world, self.sim_mount,
            view_dir_xy=view_dir_xy,
        )
        if plan is None:
            raise RuntimeError("현재 트레이 물체에서 안전한 탑다운 파지 자세를 찾지 못했습니다.")
        self.plan = plan
        result = dict(
            status="complete",
            phase="grasp_planning",
            frames=1,
            cloud=self.display(self.last_cloud),
            can_lift=True,
            message=f"단컷 깊이 스캔 완료 · 파지 폭 {plan.grip_width_m * 1000:.1f} mm · 파지·적재 준비",
        )
        self.session.update(**result)
        if getattr(self, "scan_cache", None) is not None:
            self.save_scan_cache(self.scan_cache, plan, result)
        print(
            f"[단컷 파지 계산 완료] 중심 {[round(v * 1000, 1) for v in self.center]} mm · "
            f"파지 폭 {plan.grip_width_m * 1000:.1f} mm · 벌림 {plan.open_width_m * 1000:.1f} mm · "
            f"yaw {plan.yaw_deg:.1f}°",
            flush=True,
        )
        return plan

    def plan_place_approach(self, place_above, place_target, width_mm, previous):
        """Find a controller-verified MoveJ goal to place_above that also keeps vertical descent clear."""
        preferred = (previous.solution, previous.solution ^ 1)
        alternatives = tuple(solution for solution in range(8) if solution not in preferred)
        place_world = getattr(self, "place_world", None)
        if place_world is None and getattr(self, "workcell", None) is not None:
            place_world = collision.workcell_world(self.workcell)
        reasons = set()
        for solutions in (preferred, alternatives):
            options = self.arm.camera_ik_options(place_above, previous.joints, solutions)
            for _, sol_above, goal_above in sorted(options, key=lambda option: option[0]):
                if abs(goal_above[4]) > LAB_CONTROLLER_J5_MAX_DEG:
                    reasons.add("적재 상공 J5 범위 밖")
                    continue
                try:
                    self.check_joint_path(previous.joints, goal_above, width_mm, None)
                except ViewRejected as error:
                    reasons.add(str(error))
                    continue
                lower_options = list(self.arm.camera_ik_options(place_target, goal_above, (sol_above,)))
                if not lower_options:
                    reasons.add("적재 하강 동일 구성 IK 없음")
                    continue
                _, _, goal_place = min(lower_options, key=lambda option: option[0])
                if abs(goal_place[4]) > LAB_CONTROLLER_J5_MAX_DEG:
                    reasons.add("적재 위치 J5 범위 밖")
                    continue
                if float(np.max(np.abs(goal_place - goal_above))) > 40.:
                    reasons.add("적재 하강 관절 급변")
                    continue
                if place_world is not None and self.geometry is not None:
                    ok, _, where = collision.path_clearance(
                        place_world, self.geometry, goal_above, goal_place, width_mm / 1000.,
                        self.sim_mount, margin_m=PLACE_CLEARANCE_MARGIN_M, check_model_limits=False,
                    )
                    if not ok:
                        reasons.add(f"적재 하강 경로 간섭: {where[0]}")
                        continue
                    self_ok, dist, pair = collision.self_collision_free(
                        self.geometry, goal_above, goal_place, width_mm / 1000., self.sim_mount, margin_m=.025
                    )
                    if not self_ok:
                        reasons.add(f"적재 하강 자기 충돌 위험({pair}: {dist * 1000:.1f} mm)")
                        continue
                return JointWaypoint(place_above, goal_above, sol_above)
        reason = " / ".join(sorted(reasons)) or "보관함 상공 IK/FK 결과 없음"
        raise RuntimeError(f"미확인 물체 보관함 적재 경로를 찾지 못했습니다. ({reason})")

    def plan_placement(self, pick_T_tcp, object_xy, width_mm, start_waypoint):
        """Select a collision-free placement pose centered on the taught unknown-object bin."""
        zone = self.workcell.zone
        reasons = []
        for yaw_offset in (0., 90., -90., 180.):
            place_above, place_target = compute_place_poses(
                pick_T_tcp, object_xy, self.floor, zone, yaw_offset_deg=yaw_offset,
            )
            try:
                waypoint = self.plan_place_approach(place_above, place_target, width_mm, start_waypoint)
            except RuntimeError as error:
                reasons.append(f"yaw {yaw_offset:+.0f}°: {error}")
                continue
            return place_above, place_target, yaw_offset, waypoint
        raise RuntimeError("미확인 물체 보관함 정중앙 적재 경로를 확인하지 못했습니다. " + " | ".join(reasons))

    def lift(self):
        from track_card import angular_error
        from track_card_v4 import verify_move_arrival

        self.check_mount()
        current, _ = self.arm.tcp()
        if math.dist(current[:3], self.home[:3]) > 2. or angular_error(current, self.home) > 1.:
            self.move_joint(self.home, self.settled_width(), self.object_box)
        self.arm.require_path_start(self.home)
        self.validate_same(self.observe(), .010)
        plan = self.plan
        pre, target = as_pose(plan.T_tcp), as_pose(plan.T_tcp)
        pre[2] += grasp.APPROACH_HEIGHT_M * 1000.
        raised = target.copy()
        raised[2] += PLACE_LIFT_HEIGHT_M * 1000.
        expected = plan.grip_width_m * 1000.
        opening = plan.open_width_m * 1000.

        # Pre-verify that the unknown-object bin center is reachable & collision-free BEFORE touching the object.
        home_wp = self.current_waypoint()
        raised_options = list(self.arm.camera_ik_options(raised, home_wp.joints, (home_wp.solution, home_wp.solution ^ 1)))
        if raised_options:
            _, raised_sol, raised_q = min(raised_options, key=lambda option: option[0])
            raised_seed = JointWaypoint(raised, raised_q, raised_sol)
        else:
            raised_seed = home_wp
        object_xy = np.asarray(self.candidate.centroid, float)[:2]
        place_above, place_target, yaw_offset, _ = self.plan_placement(plan.T_tcp, object_xy, expected, raised_seed)
        zone_center_mm = np.asarray(self.workcell.zone.center(), float) * 1000.
        print(
            f"[적재 계획] 보관함 정중앙 ({zone_center_mm[0]:.1f}, {zone_center_mm[1]:.1f}, {zone_center_mm[2]:.1f}) mm · "
            f"yaw {yaw_offset:+.0f}° · 상공 Z {place_above[2]:.1f} mm → 적재 Z {place_target[2]:.1f} mm",
            flush=True,
        )

        # Set the existing driver's contact-force steps while away from the object.
        self.arm.gripper(str(round(opening * 10)))
        for _ in range(16):
            self.arm.gripper("d")
        for _ in range(4):
            self.arm.gripper("i")
        actual_open = self.settled_width()
        if abs(actual_open - opening) > 7.:
            raise RuntimeError("RG2 벌림 폭이 지령과 일치하지 않습니다.")
        self.move_joint(pre, opening, self.object_box)
        if not self.arm.check_segments(pre, (target, raised), deadline=time.monotonic() + 12.):
            raise RuntimeError("파지와 상승의 직선 경로 검사 시간을 초과했습니다.")
        self.session.update(message="파지 위치에 접근해 10 N으로 닫습니다.")
        self.arm.move(target, speed_mm_s=8.)
        verify_move_arrival(self.arm, target)
        upper_tol = 22. if getattr(plan, "fallback", False) else 18.
        held_width = close_with_feedback(self.arm, self.settled_width, expected, actual_open, upper_tol_mm=upper_tol)
        self.session.update(message=f"파지 폭 확인 · 12.5 N에서 {PLACE_LIFT_HEIGHT_M * 1000:.0f} mm 들어 올립니다.")
        self.arm.move(raised, speed_mm_s=12.)
        verify_move_arrival(self.arm, raised)
        lifted_width = require_grip_width(self.settled_width(), expected, upper_tol_mm=upper_tol)
        if abs(lifted_width - held_width) > 4.:
            raise RuntimeError("들어 올린 뒤 파지 폭이 바뀌어 유지 여부를 확인할 수 없습니다.")

        # Carry to the unknown-object bin center and place gently.
        self.session.update(message="미확인 물체 보관함 상공으로 이동합니다.")
        raised_wp = self.current_waypoint()
        place_wp = self.plan_place_approach(place_above, place_target, held_width, raised_wp)
        self.move_joint(place_above, held_width, planned=place_wp, previous=raised_wp)
        carry_width = require_grip_width(self.settled_width(), expected, upper_tol_mm=upper_tol)
        if abs(carry_width - held_width) > 5.:
            raise RuntimeError("이동 중 파지 폭이 크게 변해 적재를 중단했습니다.")
        if not self.arm.check_segments(place_above, (place_target, place_above), deadline=time.monotonic() + 12.):
            raise RuntimeError("보관함 적재 하강 및 후퇴의 직선 경로 검사 시간을 초과했습니다.")
        self.session.update(message="보관함 정중앙에 물체를 내려놓습니다.")
        self.arm.move(place_target, speed_mm_s=10.)
        verify_move_arrival(self.arm, place_target)
        release_open = min(105., max(opening, held_width + 15.))
        self.arm.gripper(str(round(release_open * 10)))
        released_width = self.settled_width()
        if released_width < held_width + 3.:
            raise RuntimeError("적재 위치에서 RG2가 충분히 열리지 않았습니다.")
        self.session.update(message="물체를 내려놓았습니다 · 상공으로 후퇴합니다.")
        self.arm.move(place_above, speed_mm_s=15.)
        verify_move_arrival(self.arm, place_above)
        self.session.update(message="적재 완료 · 기본 관측 자세로 복귀합니다.")
        self.move_joint(self.home, released_width)
        self.last_place_info = {
            "T_tcp_pick": np.asarray(plan.T_tcp, float).tolist(),
            "T_tcp_place": as_matrix(place_target).tolist(),
            "place_above": [float(v) for v in place_above],
            "place_target": [float(v) for v in place_target],
            "grip_width_m": float(plan.grip_width_m),
            "open_width_m": float(plan.open_width_m),
            "yaw_offset_deg": float(yaw_offset),
        }
        self.plan = None
        self.session.update(
            status="complete", phase="ready", can_scan=False, can_lift=False, lift_started=False,
            message="미확인 물체 보관함 정중앙 적재 완료 · 다음 물체를 올린 뒤 물체 분류를 누르세요.",
        )

    def finish_held_place(self, scan_cache_path=None):
        """Lift an already-grasped object from the current TCP pose and place it at the unknown-bin center."""
        from track_card_v4 import verify_move_arrival

        self.check_mount()
        if scan_cache_path is not None and Path(scan_cache_path).exists():
            self.load_scan_cache(scan_cache_path)
        else:
            self.floor = (np.array([0., 0., 1.]), -0.015)
            self.home = list(as_pose(grasp.tcp_pose_from_flange(robot.flange_pose(LAB_TRAY_SCAN_JOINTS))))

        current_tcp, _ = self.arm.tcp()
        held_width = self.settled_width()
        if held_width < 4.0:
            raise RuntimeError(f"현재 RG2에 물체가 잡혀 있지 않은 것 같습니다(폭 {held_width:.1f} mm).")
        self.arm.gripper("i")  # ensure firm 12.5 N hold before lifting
        time.sleep(0.35)
        held_width = self.settled_width()

        T_pick = as_matrix(current_tcp)
        raised = list(current_tcp)
        raised[2] += PLACE_LIFT_HEIGHT_M * 1000.0
        object_xy = (
            np.asarray(self.candidate.centroid, float)[:2]
            if getattr(self, "candidate", None) is not None
            else T_pick[:2, 3].copy()
        )
        start_wp = self.current_waypoint()
        raised_options = list(self.arm.camera_ik_options(raised, start_wp.joints, (start_wp.solution, start_wp.solution ^ 1)))
        if raised_options:
            _, raised_sol, raised_q = min(raised_options, key=lambda option: option[0])
            raised_seed = JointWaypoint(raised, raised_q, raised_sol)
        else:
            raised_seed = start_wp
        place_above, place_target, yaw_offset, _ = self.plan_placement(T_pick, object_xy, held_width, raised_seed)
        zone_center_mm = np.asarray(self.workcell.zone.center(), float) * 1000.0
        print(
            f"[파지 물체 적재] 현재 폭 {held_width:.1f} mm → 보관함 정중앙 "
            f"({zone_center_mm[0]:.1f}, {zone_center_mm[1]:.1f}, {zone_center_mm[2]:.1f}) mm · "
            f"yaw {yaw_offset:+.0f}° · 상공 Z {place_above[2]:.1f} → 적재 Z {place_target[2]:.1f} mm",
            flush=True,
        )
        if not self.arm.check_segments(current_tcp, (raised,), deadline=time.monotonic() + 12.):
            raise RuntimeError("들어 올리기 직선 경로 검사 시간을 초과했습니다.")
        self.arm.move(raised, speed_mm_s=12.)
        verify_move_arrival(self.arm, raised)
        lifted_width = self.settled_width()
        if abs(lifted_width - held_width) > 5.:
            raise RuntimeError(f"들어 올린 뒤 파지 폭이 크게 변했습니다({held_width:.1f} → {lifted_width:.1f} mm).")

        raised_wp = self.current_waypoint()
        place_wp = self.plan_place_approach(place_above, place_target, lifted_width, raised_wp)
        self.move_joint(place_above, lifted_width, planned=place_wp, previous=raised_wp)
        carry_width = self.settled_width()
        if abs(carry_width - held_width) > 6.:
            raise RuntimeError(f"이동 중 파지 폭이 크게 변했습니다({held_width:.1f} → {carry_width:.1f} mm).")
        if not self.arm.check_segments(place_above, (place_target, place_above), deadline=time.monotonic() + 12.):
            raise RuntimeError("보관함 적재 하강 및 후퇴의 직선 경로 검사 시간을 초과했습니다.")
        self.arm.move(place_target, speed_mm_s=10.)
        verify_move_arrival(self.arm, place_target)
        release_open = min(105., max(55., held_width + 20.))
        self.arm.gripper(str(round(release_open * 10)))
        released_width = self.settled_width()
        if released_width < held_width + 3.:
            raise RuntimeError("적재 위치에서 RG2가 충분히 열리지 않았습니다.")
        self.arm.move(place_above, speed_mm_s=15.)
        verify_move_arrival(self.arm, place_above)
        self.move_joint(self.home, released_width)
        self.last_place_info = {
            "T_tcp_pick": T_pick.tolist(),
            "T_tcp_place": as_matrix(place_target).tolist(),
            "place_above": [float(v) for v in place_above],
            "place_target": [float(v) for v in place_target],
            "grip_width_m": float(held_width / 1000.0),
            "open_width_m": float(release_open / 1000.0),
            "yaw_offset_deg": float(yaw_offset),
        }
        print("[적재 완료] 타공판 정중앙에 물체를 내려놓고 관측 자세로 복귀했습니다.", flush=True)

    def detect_unknown_on_tray(self):
        """Inspect the tray at tray_scan and report whether an unregistered object remains."""
        self.check_mount()
        width = self.settled_width()
        if width > 65.0:  # drawer(False) pulse(2) leaves RG2 wide open (~110 mm); tuck to 55 mm so fingers stay clear of FOV
            self.arm.gripper(str(lab.RG2_IDLE_OPENING))
            width = self.settled_width()
        self.move_to_tray_scan(width)
        try:
            image, _, _, self.floor, self.floor_band_m, candidate = self.observe(show_candidate=True)
        except RuntimeError as error:
            if any(tag in str(error) for tag in ("NO_CANDIDATE", "NO_OBJECT", "EMPTY")):
                return False, None, None, "트레이에 남은 미확인 물체 없음"
            raise
        self.candidate = candidate
        is_known, _, _, cls_summary = self.classify_candidate(image, candidate)
        self.last_classification = cls_summary
        if is_known:
            return False, candidate, image, cls_summary
        return True, candidate, image, cls_summary

    def store_record_to_bin(self, *, owner_id, owner_name, task, store):
        """Persist scanned point cloud, 2D outline, metadata, and grasp plan into UnknownBinStore."""
        from scripts.lab_unknown_bin_store import extract_outline_and_cloud

        cloud_pts = self.last_cloud if self.last_cloud is not None else getattr(self.candidate, "points_base", np.empty((0, 3)))
        outline_mm, cloud_mm, dims_mm = extract_outline_and_cloud(cloud_pts, self.floor)
        return store.add_item(
            owner_id=owner_id,
            owner_name=owner_name,
            task=task,
            classification=self.last_classification or "미확인 물체",
            crop_jpeg=self.last_crop,
            outline_mm=outline_mm,
            cloud_mm=cloud_mm,
            dimensions_mm=dims_mm,
            grasp_plan=self.last_place_info,
        )


def run_integrated_unknown_storage(
    robot_arm,
    vision,
    calibration,
    teaching,
    *,
    db_path,
    owner_id,
    owner_name,
    task,
    panel=None,
    tell=None,
    item_conf=0.50,
    scan_cache=DEFAULT_SCAN_CACHE,
):
    """After registered items are stored, detect, 3D-scan, grasp, place, and log any unknown tray object."""
    from lab_model_layout import TABLE_PICK_CORNERS
    from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path

    mount = np.asarray(calibration, float).copy()
    if np.linalg.norm(mount[:3, 3]) > 2.0:
        mount[:3, 3] /= 1000.0
    tray_scan = (teaching or {}).get("tray_scan")
    corners = np.asarray([
        (teaching or {}).get(name, {"tcp": default})["tcp"][:3]
        for name, default in zip(("tray_corner_a", "tray_corner_b"), TABLE_PICK_CORNERS)
    ], float) / 1000.0

    source = getattr(vision, "_source", None)
    if source is None:
        raise RuntimeError("RealSense 카메라가 열려 있지 않아 미확인 물체 스캔을 실행할 수 없습니다.")
    item_model = getattr(vision, "_item_model", None)
    model_lock = getattr(vision, "_lock", None)
    session = RealSession(scan_only=False)
    bench = Bench(
        robot_arm, source, mount, corners, session,
        tray_scan=tray_scan, scan_cache=scan_cache,
        item_model=item_model, item_conf=item_conf,
        model_lock=model_lock,
    )
    try:
        is_unknown, _, _, summary = bench.detect_unknown_on_tray()
        if not is_unknown:
            print(f"[미확인 물체 확인] {summary}", flush=True)
            return {"detected": False, "stored": False, "summary": summary}
        print(f"[미확인 물체 확인] {summary} · 별도 보관 절차를 시작합니다.", flush=True)
        if panel is not None:
            panel.update(phase="working", step="unknown_scan")
        if tell is not None:
            tell(UNKNOWN_STORAGE_TTS)
        bench.scan()
        if panel is not None:
            panel.update(phase="working", step="unknown_store")
        bench.lift()
        store = UnknownBinStore(unknown_bin_store_path(db_path))
        record = bench.store_record_to_bin(
            owner_id=owner_id,
            owner_name=owner_name,
            task=task,
            store=store,
        )
        print(
            f"[미인증 보관함 기록] {record['item_id']} · {owner_name} ({task}) · "
            f"점군 {len(record['cloud_mm'])}점 · 외곽선 {len(record['outline_mm'])}점",
            flush=True,
        )
        return {"detected": True, "stored": True, "record": record}
    finally:
        bench.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--scan-only", action="store_true")
    parser.add_argument("--reuse-scan", action="store_true",
                        help="마지막으로 저장된 스캔·파지 결과를 불러와 재스캔 없이 바로 파지·적재 대기")
    parser.add_argument("--replan", action="store_true",
                        help="--reuse-scan 시 저장된 점군으로 파지 자세를 다시 계산")
    parser.add_argument("--auto-place", action="store_true",
                        help="--reuse-scan 과 함께 사용: 웹 클릭 없이 즉시 파지 후 타공판 정중앙 적재·HMI 기록")
    parser.add_argument("--quick-pick-place", action="store_true",
                        help="현재 트레이 물체를 단컷(1프레임) 깊이 스캔 후 즉시 파지 계산 → 타공판 정중앙 적재·HMI 기록")
    parser.add_argument("--finish-held-place", action="store_true",
                        help="현재 그리퍼에 이미 잡혀 있는 물체를 들어 올려 타공판 정중앙에 적재·HMI 기록 후 복귀")
    parser.add_argument("--db", type=Path, default=Path.home() / ".local/state/lockerbot/lab.sqlite3",
                        help="미인증 보관함 기록을 저장할 DB 기준 경로")
    parser.add_argument("--owner", default="jihwan",
                        help="미인증 보관함 기록 사용자 ID (jihwan/seungmuk/soeun/hojin)")
    parser.add_argument("--task", default="CHECK_IN", choices=("CHECK_IN", "RETURN"),
                        help="미인증 보관함 기록 업무 구분")
    parser.add_argument("--scan-cache", type=Path, default=DEFAULT_SCAN_CACHE)
    parser.add_argument("--item-weights", type=Path, default=lab.ITEM_WEIGHTS,
                        help="등록 물품 분류용 YOLO-seg 모델 경로")
    parser.add_argument("--item-conf", type=float, default=0.50,
                        help="이 신뢰도 이상이면 등록 물품으로 판정해 미확인 스캔 생략")
    parser.add_argument("--no-item-model", action="store_true",
                        help="물품 분류 모델 없이 모든 물체를 미확인 물체로 스캔")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--teaching", type=Path, default=lab.LAB_CONFIG / "lab-teaching.json")
    parser.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    args = parser.parse_args(argv)
    lab.configure_imports()
    from lab_card_geometry import RealSenseSource
    from lab_model_layout import TABLE_PICK_CORNERS
    from track_card import load_calibration
    from track_card_v4 import stop_if_needed

    mount = load_calibration(args.calibration).copy()
    mount[:3, 3] /= 1000.
    teaching = lab.load_teaching(args.teaching)
    tray_scan = teaching.get("tray_scan")
    corners = np.asarray([teaching.get(name, {"tcp": default})["tcp"][:3]
                          for name, default in zip(("tray_corner_a", "tray_corner_b"), TABLE_PICK_CORNERS)]) / 1000.
    item_model = None
    if not args.no_item_model and not args.quick_pick_place and not args.finish_held_place and not args.reuse_scan and args.item_weights.exists():
        from ultralytics import YOLO
        item_model = YOLO(str(args.item_weights))
        print(f"[물품 분류 모델] {args.item_weights} (기준 {args.item_conf:.0%})", flush=True)
    elif not args.no_item_model and not args.quick_pick_place and not args.finish_held_place and not args.reuse_scan:
        print(f"[경고] 물품 분류 모델이 없습니다: {args.item_weights}", flush=True)
    session = RealSession(scan_only=args.scan_only)
    server = web.create_server(session, args.port)
    arm = source = http = None
    try:
        arm = lab.open_robot(args)
        source = RealSenseSource(width=848, height=480)
        bench = Bench(arm, source, mount, corners, session, tray_scan=tray_scan,
                      scan_cache=args.scan_cache, item_model=item_model, item_conf=args.item_conf)
        if args.finish_held_place or args.quick_pick_place or (args.reuse_scan and args.auto_place):
            from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path
            import lab_dialog

            if args.finish_held_place:
                bench.finish_held_place(args.scan_cache)
            else:
                if args.quick_pick_place:
                    bench.quick_scan_for_place()
                else:
                    bench.load_scan_cache(args.scan_cache, replan=args.replan)
                bench.lift()
            store = UnknownBinStore(unknown_bin_store_path(args.db))
            owner_name = lab_dialog.display_name(args.owner)
            record = bench.store_record_to_bin(
                owner_id=args.owner,
                owner_name=owner_name,
                task=args.task,
                store=store,
            )
            print(
                f"[적재·기록 완료] {record['item_id']} · {owner_name} ({args.task}) · "
                f"점군 {len(record['cloud_mm'])}점 · 외곽선 {len(record['outline_mm'])}점",
                flush=True,
            )
            return
        if args.reuse_scan:
            bench.load_scan_cache(args.scan_cache, replan=args.replan)
        http = Thread(target=server.serve_forever, daemon=True)
        http.start()
        url = f"http://127.0.0.1:{server.server_port}/"
        if args.reuse_scan:
            print(f"저장된 스캔 결과를 불러왔습니다. 확인 후 파지·적재를 누르세요. {url}", flush=True)
        else:
            print(f"물체 분류를 누르면 트레이 관측 자세로 이동해 물체를 판별합니다. {url}", flush=True)
        if not args.no_browser:
            Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        handlers = {"inspect": bench.inspect, "scan": bench.scan, "lift": bench.lift}
        while True:
            action = session.actions.get()
            try:
                handlers[action]()
            except Exception as error:
                print(f"[실기 중단] {error}", flush=True)
                try:
                    stop_if_needed(arm)
                except RuntimeError as stop_error:
                    print(f"[로봇 상태] {stop_error}", flush=True)
                session.update(status="failed", can_scan=False, can_lift=False, message=str(error))
    except KeyboardInterrupt:
        if arm is not None:
            stop_if_needed(arm)
    finally:
        if http is not None:
            server.shutdown()
        server.server_close()
        if source is not None:
            source.release()
        if arm is not None:
            arm.close()


if __name__ == "__main__":
    main()
