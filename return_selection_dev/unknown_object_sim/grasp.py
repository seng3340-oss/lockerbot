"""RG2 two-pad top-down grasp synthesis from the *measured* fused cloud (no truth input).

For every closing direction (yaw), lateral offset and pad height the module:

1. measures the object width between the two pads from the cloud points inside the 21 mm wide pad window;
2. scores the likely contact area: each pad (21 x ``PAD_HEIGHT_M`` mm) is split into 3 mm cells (last row clipped to the 14 mm pad height) and a cell counts only if a
   measured surface point lies within 2.5 mm of the pad plane AND faces the pad (normal within 50 deg of the closing axis);
   the grasp score uses the *smaller* of the two areas (contact area is kept separate from clearance);
3. checks aperture (``RG2`` stroke from the URDF finger meshes), the vertical approach and the closing sweep of the real RG2 /
   bracket / camera-box / wrist surface samples against the measured cloud, the tray floor and the neighbouring
   registered items;
4. solves IK on the real M0609 chain for the grasp, pre-grasp and lift flange poses and checks arm clearance.

Every rejection is counted by reason (``stats``). Nothing here reads simulator truth; ``audit_against_truth`` is the
separate, clearly labelled evaluation step that does.

Physical limits (also in ``summary()['limits']``): the pad is modelled as a flat 21 x 14 mm patch (rubber deformation,
friction, mass and real centre of gravity are not simulated); the measured cloud has no underside, so the object is
assumed to rest on the tray floor; finger tip travel follows the URDF mimic joints.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import warnings

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from . import collision as col
from . import geometry as geo
from . import robot as rb

PAD_WIDTH_M = 0.021          # measured (lab_drawer_space.FINGER_LENGTH_MM)
PAD_HEIGHT_M = 0.014         # assumed vertical contact length of a pad
CELL_M = 0.003
PLANE_TOL_M = 0.0025
NORMAL_COS = np.cos(np.radians(50.))
MIN_PAD_AREA_M2 = 40e-6      # simulation default; real threshold to be measured on the robot
MIN_ANTIPODAL = 0.80
MIN_OBJECT_WIDTH_M = 0.014
APERTURE_MARGIN_M = 0.018    # each side, jaws open before the vertical approach (실기 중심 오차 여유 포함)
CLEARANCE_M = 0.003          # gripper surface to measured cloud (approach / closing sweep)
ARM_MARGIN_M = 0.015
TOOL_MARGIN_M = 0.001        # RG2 surfaces to the fixed cell (tray)
APPROACH_HEIGHT_M = 0.10
YAW_STEP_DEG = 15.
LATERAL_STEP_M = 0.004
LIMITS = [
    "pad = flat 21 x 14 mm patch; no rubber deformation, friction, mass or centre-of-gravity simulation",
    "contact area is geometric (measured cloud within 2.5 mm of the pad plane and facing it), not a force measurement",
    "object underside is not measured; the object is assumed to rest on the fitted tray floor",
    "collision = sampled surfaces (about 6-10 mm spacing) of arm/RG2/bracket/camera box vs cloud and cell; no self-collision",
    "finger tip height follows the URDF mimic joints (tips rise as the jaws open)",
]

_TIP_TABLE = None


def _tip_table():
    """(width_m, tip_z_in_flange_m) of the inner-finger tips along the tool axis, from the RG2 finger STL."""
    global _TIP_TABLE
    if _TIP_TABLE is None:
        vertices = np.asarray(rb.geo.read_mesh(rb.RG2_MESHES / "inner_finger.stl").vertices)
        base = rb._TOOL0 @ rb._RG2_BASE
        rows = []
        for width in np.linspace(0.0, 0.103, 40):
            parts = rb.rg2_part_transforms(width)
            left = geo.apply(base @ parts["left:inner_finger"], vertices)
            right = geo.apply(base @ parts["right:inner_finger"], vertices)
            rows.append((width, max(left[:, 2].max(), right[:, 2].max())))
        _TIP_TABLE = np.array(rows)
    return _TIP_TABLE


def tip_z(width_m):
    table = _tip_table()
    return float(np.interp(width_m, table[:, 0], table[:, 1]))


def flange_for_grasp(xy, yaw_rad, pad_bottom_z, width_m):
    """Flange pose for a vertical grasp: tool axis down, closing axis (flange x) along ``yaw``, pad bottom at ``pad_bottom_z``."""
    x = np.array([np.cos(yaw_rad), np.sin(yaw_rad), 0.])
    z = np.array([0., 0., -1.])
    y = np.cross(z, x)
    position = np.array([xy[0], xy[1], pad_bottom_z + tip_z(width_m)])
    return geo.make_transform(np.column_stack((x, y, z)), position)


def tcp_pose_from_flange(T_flange):
    """Controller ``grip`` TCP: flange (raw link_6) rotation, translation = tracked TCP offset expressed through tool0."""
    out = T_flange.copy()
    out[:3, 3] = (T_flange @ rb._TOOL0 @ geo.make_transform(None, rb.TCP_FROM_TOOL0_M))[:3, 3]
    return out


def tool_points(geometry, T_flange, width_m, camera_T_flange):
    """BASE sample points of everything that hangs on the flange: wrist link, bracket, camera box, RG2 (named)."""
    out = {"link_6": geo.apply(T_flange, geometry.links[6])}
    out["bracket"] = geo.apply(T_flange @ rb._TOOL0 @ rb._BRACKET, geometry.bracket_points)
    out["camera"] = geo.apply(T_flange @ camera_T_flange, rb.camera_body_points())
    for name, transform in rb.rg2_part_transforms(width_m).items():
        out["rg2:" + name] = geo.apply(rb.rg2_base_pose(T_flange) @ transform, geometry.rg2_points[name.split(":")[1]])
    return out


@dataclass
class GraspResult:
    T_flange: np.ndarray
    T_tcp: np.ndarray
    yaw_deg: float
    open_width_m: float
    grip_width_m: float
    pad_bottom_z: float
    lateral_m: float
    area_left_m2: float
    area_right_m2: float
    antipodal: float
    contact_centers: np.ndarray          # 2 x 3 (left, right pad)
    pad_patches: np.ndarray              # 2 x 4 x 3 corners
    approach_clearance_m: float
    closing_clearance_m: float
    score: float
    q_grasp: np.ndarray
    q_pregrasp: np.ndarray
    q_lift: np.ndarray
    arm_clearance_m: float
    object_centroid: np.ndarray
    floor_z: float
    stats: dict = field(default_factory=dict)
    alternatives: list = field(default_factory=list)

    def summary(self):
        tcp = self.T_tcp
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")  # gimbal lock at B=180 (tool straight down) is expected
            zyz = Rotation.from_matrix(tcp[:3, :3]).as_euler("ZYZ", degrees=True)
        return {
            "tcp_base_mm": (tcp[:3, 3] * 1000).round(2).tolist(), "tcp_zyz_deg": zyz.round(2).tolist(),
            "flange_base_mm": (self.T_flange[:3, 3] * 1000).round(2).tolist(),
            "closing_axis_yaw_deg": round(self.yaw_deg, 1), "open_width_mm": round(self.open_width_m * 1000, 1),
            "grip_width_mm": round(self.grip_width_m * 1000, 1), "pad_bottom_above_floor_mm": round((self.pad_bottom_z - self.floor_z) * 1000, 1),
            "pad_contact_area_mm2": {"left": round(self.area_left_m2 * 1e6, 1), "right": round(self.area_right_m2 * 1e6, 1),
                                     "min": round(min(self.area_left_m2, self.area_right_m2) * 1e6, 1)},
            "antipodal_cos": round(self.antipodal, 3),
            "contact_centers_mm": (self.contact_centers * 1000).round(1).tolist(),
            "approach_clearance_mm": round(self.approach_clearance_m * 1000, 2),
            "closing_clearance_mm": round(self.closing_clearance_m * 1000, 2),
            "arm_clearance_mm": round(self.arm_clearance_m * 1000, 1),
            "score": round(self.score, 4), "q_grasp_deg": self.q_grasp.round(2).tolist(),
            "rejections": self.stats, "alternatives_checked": self.alternatives, "limits": LIMITS,
        }


def cells_area(ib, iz):
    """Contact area (m^2) of occupied pad cells, clipping the last row to the pad height (21 mm = 7 cells exactly)."""
    cells = set(zip(np.asarray(ib).tolist(), np.asarray(iz).tolist()))
    area = 0.0
    for b, z in cells:
        if 0 <= b < int(round(PAD_WIDTH_M / CELL_M)) and z >= 0:
            height = min(CELL_M, PAD_HEIGHT_M - z * CELL_M)
            if height > 0:
                area += CELL_M * height
    return area


def _pad_cells(points, normals, centre, axis_a, axis_b, a_plane, side, lateral, z_lo, floor_z_of):
    """Contact area (m^2, clipped to the 21 x 14 mm pad), mean facing cosine and mean contact point for one pad plane."""
    sa = (points - centre) @ axis_a
    sb = (points - centre) @ axis_b
    height = floor_z_of(points)
    on_plane = np.abs(sa - a_plane) <= PLANE_TOL_M
    facing = (normals @ (side * axis_a)) >= NORMAL_COS   # object surface at a_min (side=-1) has outward normal -a
    sel = on_plane & facing & (np.abs(sb - lateral) <= PAD_WIDTH_M / 2.) & (height >= z_lo) & (height <= z_lo + PAD_HEIGHT_M)
    if not sel.any():
        return 0, 0.0, None
    ib = np.floor((sb[sel] - (lateral - PAD_WIDTH_M / 2.)) / CELL_M).astype(int)
    iz = np.floor((height[sel] - z_lo) / CELL_M).astype(int)
    cos = float(np.mean(normals[sel] @ (side * axis_a)))
    return cells_area(ib, iz), cos, points[sel].mean(axis=0)


def plan_grasp(scanner, points, normals, stats=None, *, max_checked=60, keep_alternatives=3):
    """Best feasible RG2 top-down grasp for the measured object cloud, or None (reasons in ``stats``)."""
    stats = stats if stats is not None else {}
    reasons = stats.setdefault("rejections", {})
    def reject(reason):
        reasons[reason] = reasons.get(reason, 0) + 1

    points, normals = np.asarray(points, float), np.asarray(normals, float)
    if len(points) < 200:
        reject("TOO_FEW_POINTS")
        return None
    plane_n, plane_d = scanner.floor_plane
    floor_z_of = lambda p: p @ plane_n + plane_d      # height above fitted floor
    centroid = points.mean(axis=0)
    floor_z = -(plane_n[0] * centroid[0] + plane_n[1] * centroid[1] + plane_d) / plane_n[2]
    top = float(floor_z_of(points).max())
    min_w, max_w = rb.finger_width_range()
    max_w = min(max_w, 0.104)
    geometry, workcell = scanner.geometry, scanner.workcell
    camera_T_flange = scanner.cal.T_flange_cam_cal
    tree = cKDTree(points)

    candidates = []
    z_levels = [z for z in np.arange(0.002, max(0.0031, top - 0.004), 0.004)]
    extent = float(np.ptp(points[:, :2], axis=0).max()) / 2. + 0.01
    laterals = np.arange(-min(extent, 0.03), min(extent, 0.03) + 1e-9, LATERAL_STEP_M)
    for yaw_deg in np.arange(0., 360., YAW_STEP_DEG):
        yaw = np.radians(yaw_deg)
        axis_a = np.array([np.cos(yaw), np.sin(yaw), 0.])
        axis_b = np.cross([0., 0., -1.], axis_a)           # flange y
        sa_all = (points - centroid) @ axis_a
        sb_all = (points - centroid) @ axis_b
        height = floor_z_of(points)
        for lateral in laterals:
            in_window = np.abs(sb_all - lateral) <= PAD_WIDTH_M / 2.
            if in_window.sum() < 10:
                continue
            for z_lo in z_levels:
                band = in_window & (height >= z_lo) & (height <= z_lo + PAD_HEIGHT_M)
                if band.sum() < 10:
                    reject("NO_POINTS_IN_PAD_BAND")
                    continue
                chosen = None
                last_reason = "PAD_CONTACT_AREA_TOO_SMALL"
                for q_lo, q_hi in ((0.5, 99.5), (2.5, 97.5)):
                    a_min, a_max = np.percentile(sa_all[band], [q_lo, q_hi])
                    width = float(a_max - a_min)
                    if width < MIN_OBJECT_WIDTH_M or width + 2 * 0.002 > max_w - 2 * 0.004:
                        last_reason = "WIDTH_OUT_OF_APERTURE"
                        continue
                    area_l, cl, pl = _pad_cells(points, normals, centroid, axis_a, axis_b, a_min, -1, lateral, z_lo, floor_z_of)
                    area_r, cr, pr = _pad_cells(points, normals, centroid, axis_a, axis_b, a_max, +1, lateral, z_lo, floor_z_of)
                    if min(area_l, area_r) < MIN_PAD_AREA_M2:
                        last_reason = "PAD_CONTACT_AREA_TOO_SMALL"
                        continue
                    chosen = (a_min, a_max, width, area_l, cl, pl, area_r, cr, pr)
                    break
                if chosen is None:
                    reject(last_reason)
                    continue
                a_min, a_max, width, area_l, cl, pl, area_r, cr, pr = chosen
                antipodal = min(cl, cr)
                if antipodal < MIN_ANTIPODAL:
                    reject("NOT_ANTIPODAL")
                    continue
                a_mid = (a_min + a_max) / 2.
                offset = np.hypot(a_mid, lateral)   # grasp centre to cloud centroid (xy)
                score = min(area_l, area_r) * 1e6 * antipodal * np.exp(-(offset / 0.02) ** 2)
                candidates.append(dict(yaw_deg=float(yaw_deg), axis_a=axis_a, axis_b=axis_b, lateral=float(lateral), z_lo=float(z_lo),
                                       a_min=float(a_min), a_max=float(a_max), width=width, area_l=area_l, area_r=area_r,
                                       antipodal=antipodal, score=float(score), a_mid=float(a_mid),
                                       centers=np.array([pl, pr])))
    stats["candidates_scored"] = len(candidates)
    if not candidates:
        return None
    ordered_candidates = _interleave_candidates_by_height(candidates)

    neighbours = _neighbour_boxes(scanner)
    checked, results = 0, []
    seen = set()
    for cand in ordered_candidates:
        key = (round(cand["yaw_deg"]), round(cand["lateral"], 3), round(cand["z_lo"], 3))
        if key in seen:
            continue
        seen.add(key)
        if checked >= max_checked or len(results) >= keep_alternatives + 1:
            break
        checked += 1
        outcome = _check_candidate(scanner, cand, points, tree, centroid, floor_z, camera_T_flange, neighbours, reject)
        if outcome is not None:
            results.append(outcome)
    stats["candidates_checked_for_clearance_ik"] = checked
    if not results:
        return None
    results.sort(key=lambda r: -r.score)
    best = results[0]
    best.stats = dict(reasons)
    best.alternatives = [{"yaw_deg": round(r.yaw_deg, 1), "score": round(r.score, 3),
                          "min_area_mm2": round(min(r.area_left_m2, r.area_right_m2) * 1e6, 1)} for r in results[1:]]
    return best


def _interleave_candidates_by_height(candidates):
    """Order candidates round-robin across height tiers (highest score per z_lo tier, upper heights first)."""
    tiers = {}
    for cand in candidates:
        tiers.setdefault(round(cand["z_lo"], 3), []).append(cand)
    queues = []
    for key in sorted(tiers, reverse=True):
        bucket = tiers[key]
        bucket.sort(key=lambda c: -c["score"])
        queues.append(bucket)
    ordered = []
    idx = 0
    while True:
        added = False
        for bucket in queues:
            if idx < len(bucket):
                ordered.append(bucket[idx])
                added = True
        if not added:
            break
        idx += 1
    return ordered


def _neighbour_boxes(scanner, margin=0.010):
    boxes = []
    for label, mesh in getattr(scanner, "registered", []):
        lo, hi = mesh.get_min_bound() - margin, mesh.get_max_bound() + margin
        boxes.append(((lo + hi) / 2., hi - lo))
    return boxes


def _check_candidate(scanner, cand, points, tree, centroid, floor_z, camera_T_flange, neighbours, reject):
    geometry = scanner.geometry
    width = cand["width"]
    open_width = min(0.104, width + 2 * APERTURE_MARGIN_M)
    grip_width = width
    xy = centroid[:2] + cand["axis_a"][:2] * cand["a_mid"] + cand["axis_b"][:2] * cand["lateral"]
    yaw = np.radians(cand["yaw_deg"])
    pad_bottom = floor_z + cand["z_lo"]
    T_grasp = flange_for_grasp(xy, yaw, pad_bottom, grip_width)
    T_pre = T_grasp.copy()
    T_pre[2, 3] += APPROACH_HEIGHT_M

    # vertical approach with jaws open: every sample of the hanging hardware vs the cloud, the floor and neighbours
    approach_min = np.inf
    for lift in np.linspace(APPROACH_HEIGHT_M, 0.0, 9):
        T = T_grasp.copy()
        T[2, 3] += lift
        parts = tool_points(geometry, T, open_width, camera_T_flange)
        allp = np.vstack(list(parts.values()))
        distance, _ = tree.query(allp)
        approach_min = min(approach_min, float(distance.min()))
        if distance.min() < CLEARANCE_M:
            reject("COLLISION_APPROACH")
            return None
        if _below_floor(allp, scanner) or _hits_neighbour(allp, neighbours):
            reject("FLOOR_OR_NEIGHBOUR_APPROACH")
            return None
    # closing sweep: from the open width down to 4 mm above the object width; flange fixed at the grasp height
    closing_min = np.inf
    plane_n, plane_d = scanner.floor_plane
    axis_a_2d = cand["axis_a"][:2]
    axis_b_2d = cand["axis_b"][:2]
    for w in np.linspace(open_width, min(open_width, grip_width + 0.004), 6):
        parts = tool_points(geometry, T_grasp, w, camera_T_flange)
        allp = np.vstack(list(parts.values()))
        if w <= grip_width + 0.008:
            # Ignore inner_finger samples contacting points inside the target pad pocket (TSDF radial noise <= 5 mm).
            step_min = np.inf
            for pname, ppts in parts.items():
                d_part, idx_part = tree.query(ppts)
                if pname.endswith("inner_finger"):
                    hit = d_part < 0.002
                    if np.any(hit):
                        obj_hits = points[idx_part[hit]]
                        rel = obj_hits - centroid
                        sb_hit = np.abs(rel[:, :2] @ axis_b_2d - cand["lateral"])
                        sa_hit = rel[:, :2] @ axis_a_2d - cand["a_mid"]
                        h_hit = obj_hits @ plane_n + plane_d
                        in_pad_pocket = (
                            (sb_hit <= PAD_WIDTH_M * 0.5 + 0.004)
                            & (h_hit >= cand["z_lo"] - 0.003)
                            & (h_hit <= cand["z_lo"] + PAD_HEIGHT_M + 0.004)
                            & (np.abs(sa_hit) <= grip_width * 0.5 + 0.005)
                        )
                        if not np.all(in_pad_pocket):
                            step_min = min(step_min, float(d_part[hit][~in_pad_pocket].min()))
                    if np.any(~hit):
                        step_min = min(step_min, float(d_part[~hit].min()))
                else:
                    step_min = min(step_min, float(d_part.min()))
        else:
            d_all, _ = tree.query(allp)
            step_min = float(d_all.min())
        closing_min = min(closing_min, step_min)
        if step_min < 0.002:
            reject("COLLISION_CLOSING")
            return None
        if _below_floor(allp, scanner) or _hits_neighbour(allp, neighbours):
            reject("FLOOR_OR_NEIGHBOUR_CLOSING")
            return None
    # IK on the real chain: grasp, pre-grasp, lift (flange poses), with the previous solution as seed
    seeds = ([scanner.q_current] if getattr(scanner, "q_current", None) is not None else []) + list(rb.HOME_SEEDS_DEG)
    solved = {}
    for name, T in (("grasp", T_grasp), ("pre", T_pre)):
        solution = rb.solve_ik(T, seeds)
        if solution is None:
            reject("IK_UNREACHABLE")
            return None
        solved[name] = solution[0]
        seeds = [solution[0]] + seeds
    arm_clear = np.inf
    for name, q, width in (("pre", solved["pre"], open_width), ("grasp", solved["grasp"], open_width)):
        clearance = _arm_clearance(scanner, q, width, camera_T_flange)
        arm_clear = min(arm_clear, clearance)
        if clearance < 0.0:
            reject("ARM_COLLISION")
            return None
    n_tcp = tcp_pose_from_flange(T_grasp)
    patches = _pad_patches(T_grasp, grip_width)
    return GraspResult(
        T_flange=T_grasp, T_tcp=n_tcp, yaw_deg=cand["yaw_deg"], open_width_m=open_width, grip_width_m=grip_width,
        pad_bottom_z=pad_bottom, lateral_m=cand["lateral"], area_left_m2=cand["area_l"], area_right_m2=cand["area_r"],
        antipodal=cand["antipodal"], contact_centers=cand["centers"], pad_patches=patches,
        approach_clearance_m=approach_min, closing_clearance_m=closing_min, score=cand["score"],
        q_grasp=solved["grasp"], q_pregrasp=solved["pre"], q_lift=solved["pre"], arm_clearance_m=arm_clear,
        object_centroid=centroid, floor_z=floor_z)


def _below_floor(points, scanner):
    n, d = scanner.floor_plane
    return bool((points @ n + d).min() < 0.0005)


def _hits_neighbour(points, boxes):
    for center, size in boxes:
        if (col.box_signed_distance(points, center, size) < 0).any():
            return True
    return False


def _arm_clearance(scanner, q, width, camera_T_flange):
    """Arm/bracket/camera vs the cell with ARM_MARGIN_M, RG2 surfaces with TOOL_MARGIN_M. Returns slack (>=0 passes)."""
    parts = scanner.geometry.robot_points(q, width, camera_T_flange)
    slack = np.inf
    for name, pts in parts.items():
        if name in col.BASE_MOUNTED:
            continue
        margin = TOOL_MARGIN_M if name.startswith("rg2") else ARM_MARGIN_M
        slack = min(slack, float(scanner.world_planner.distance(pts).min() - margin))
    return slack


def _pad_patches(T_flange, width):
    """Pad contact patch corners (BASE) for the closed-on-object width: [left, right] x 4 corners."""
    z_tip = tip_z(width)
    corners = []
    for sign in (-1., 1.):
        local = np.array([[sign * width / 2., -PAD_WIDTH_M / 2., z_tip - PAD_HEIGHT_M], [sign * width / 2., PAD_WIDTH_M / 2., z_tip - PAD_HEIGHT_M],
                          [sign * width / 2., PAD_WIDTH_M / 2., z_tip], [sign * width / 2., -PAD_WIDTH_M / 2., z_tip]])
        corners.append(geo.apply(T_flange, local))
    return np.array(corners)


# ---------------------------------------------------------------------------------- evaluation (uses truth)
def audit_against_truth(scanner, result, truth_mesh_placed, samples=6000):
    """EVALUATION ONLY: does the planned grasp work against the simulator's true object?

    Checks (a) the true object surface measured against the pad planes (true contact cells), (b) hardware-to-true-mesh
    clearance on the approach and closing sweep. Returns a dict with ``passed``.
    """
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(truth_mesh_placed))
    def dist(points):
        return scene.compute_distance(o3d.core.Tensor(np.asarray(points, np.float32))).numpy()
    camera_T_flange = scanner.cal.T_flange_cam_true
    approach_min = np.inf
    for lift in np.linspace(APPROACH_HEIGHT_M, 0.0, 9):
        T = result.T_flange.copy()
        T[2, 3] += lift
        allp = np.vstack(list(tool_points(scanner.geometry, T, result.open_width_m, camera_T_flange).values()))
        approach_min = min(approach_min, float(dist(allp).min()))
    closing_min = np.inf
    for w in np.linspace(result.open_width_m, min(result.open_width_m, result.grip_width_m + 0.004), 6):
        allp = np.vstack(list(tool_points(scanner.geometry, result.T_flange, w, camera_T_flange).values()))
        closing_min = min(closing_min, float(dist(allp).min()))
    # true contact: sample the true surface, count pad cells like the planner does but on truth
    pts = geo.sample_surface(truth_mesh_placed, samples, 5)
    nrm = _vertex_normals_for(truth_mesh_placed, pts)
    x_f, y_f = result.T_flange[:3, 0], result.T_flange[:3, 1]
    centre = result.T_flange[:3, 3]
    n_plane, d_plane = scanner.floor_plane
    areas = []
    true_floor = result.floor_z
    for side, plane in ((-1., -result.grip_width_m / 2.), (+1., result.grip_width_m / 2.)):
        sa, sb = (pts - centre) @ x_f, (pts - centre) @ y_f
        height = pts[:, 2] - true_floor
        z_lo = result.pad_bottom_z - true_floor
        sel = ((np.abs(sa - plane) <= PLANE_TOL_M) & (np.abs(sb) <= PAD_WIDTH_M / 2.) & (height >= z_lo) & (height <= z_lo + PAD_HEIGHT_M)
               & (nrm @ (side * x_f) >= NORMAL_COS))
        areas.append(cells_area(np.floor((sb[sel] + PAD_WIDTH_M / 2.) / CELL_M).astype(int),
                                np.floor((height[sel] - z_lo) / CELL_M).astype(int)) if sel.any() else 0.0)
    # the planned width was measured; true object may be a bit wider/narrower than the pads at the planned height
    truth_gap = _true_width_between_pads(pts, centre, x_f, y_f, result)
    passed = bool(approach_min > 0.0005 and closing_min > 0.0 and min(areas) >= 0.5 * MIN_PAD_AREA_M2)
    return {"passed": passed, "true_approach_clearance_mm": round(approach_min * 1000, 2),
            "true_closing_clearance_mm": round(closing_min * 1000, 2),
            "true_pad_contact_area_mm2": {"left": round(areas[0] * 1e6, 1), "right": round(areas[1] * 1e6, 1)},
            "true_width_mm": round(truth_gap * 1000, 2), "planned_width_mm": round(result.grip_width_m * 1000, 2),
            "note": "evaluation against simulator truth, geometric only (no contact physics)"}


def _vertex_normals_for(mesh, points):
    import open3d as o3d
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    ans = scene.compute_closest_points(o3d.core.Tensor(np.asarray(points, np.float32)))
    tri_normals = np.asarray(mesh.triangle_normals)
    return tri_normals[ans["primitive_ids"].numpy()]


def _true_width_between_pads(points, centre, x_f, y_f, result):
    sa, sb = (points - centre) @ x_f, (points - centre) @ y_f
    height = points[:, 2] - result.floor_z
    z_lo = result.pad_bottom_z - result.floor_z
    sel = (np.abs(sb) <= PAD_WIDTH_M / 2.) & (height >= z_lo) & (height <= z_lo + PAD_HEIGHT_M)
    return float(sa[sel].max() - sa[sel].min()) if sel.any() else 0.0
