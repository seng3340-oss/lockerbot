"""Lift / carry / lower / release of the planned grasp into the marked rectangle on the drawer table.

What is *actually checked* (and what is not), per phase:

* ZONE GATES (no guess): the marker rectangle lies on the existing support top with an edge margin; it is disjoint from the
  XY envelope swept by the drawer fronts/handles (model 118 mm, recorded 155 mm, measured open floor) plus a margin; and it keeps
  a 3D clearance to everything the robot sweeps while executing the *recorded* drawer open/close program (IK-resolved).
* PATH: transit from the last scan pose to the pre-grasp pose (joint-linear, measured cloud kept 10 mm clear), then grasp -> lift -> transfer -> lower -> retreat solved with IK on the real M0609 chain. Vertical legs are Cartesian
  (10 mm IK steps), the transfer is joint-linear; every sample is checked for joint limits and for clearance of the arm,
  bracket, camera box and RG2 surfaces against the cell and neighbouring items, with the carried measured cloud included.
* PLACEMENT FOOTPRINT: convex hull of the carried measured cloud (+5 mm tolerance) must be entirely inside the zone (with margin)
  and disjoint from the drawer sweep. Then the same footprint is audited on the simulator truth.
* LIFT / RELEASE evidence: the grasp is first audited against the true mesh; only a passing grasp is lifted, the true object is
  carried rigidly with the flange and its clearance along the transfer is measured; release happens ``RELEASE_GAP_M`` above the
  surface and the settle is a quasi-static support check (centre of mass inside the bottom support polygon).

NOT simulated: contact dynamics, friction/slip in the pads, bouncing, motion speed/inertia, arm self-collision, cable. The
"drop" is a 3 mm quasi-static release, not rigid-body physics. A failed gate is reported as failure; nothing is retried
silently.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, cKDTree
from scipy.spatial.transform import Rotation

from . import collision as col
from . import geometry as geo
from . import grasp as gr
from . import robot as rb

RELEASE_GAP_M = 0.003
EDGE_MARGIN_M = 0.020          # zone to support edge
DRAWER_SWEEP_MARGIN_M = 0.060  # zone / footprint to the drawer sweep envelope
FOOTPRINT_TOLERANCE_M = 0.005  # placement position tolerance ring added to the footprint
ZONE_FOOTPRINT_MARGIN_M = 0.005
ROBOT_OPS_CLEARANCE_M = 0.050
LIFT_HEIGHT_M = 0.10
HELD_MARGIN_M = 0.001
LIMITS = [
    "holding is evaluated geometrically; the carried object is rigidly attached in the simulation",
    "release is a 3 mm quasi-static settle check, not rigid-body dynamics; no bounce/slip/friction",
    "robot clearance uses sampled surfaces (6-10 mm spacing), not exact mesh-mesh; no arm self-collision; no velocity/inertia",
    "Cartesian legs are IK-sampled every 10 mm; the transfer is joint-linear (MoveJ-like), checked every 2 deg",
    "drawer-operation keep-out uses the recorded program (155 mm) plus the legacy 118 mm model and the measured open floor",
]
RECORDED = Path(__file__).resolve().parents[1] / "drawer_teaching/recorded_motion.json"


@dataclass
class PlaceResult:
    success: bool
    status: str
    phases: list = field(default_factory=list)
    gates: dict = field(default_factory=dict)
    paths: dict = field(default_factory=dict)          # phase -> TCP xyz list (m)
    joint_paths: dict = field(default_factory=dict)    # phase -> joint samples (deg), for offline playback
    placed_cloud: np.ndarray | None = None
    placed_truth_footprint: np.ndarray | None = None
    target_footprint: np.ndarray | None = None
    place_flange: np.ndarray | None = None
    evidence: dict = field(default_factory=dict)

    def summary(self):
        return {"success": self.success, "status": self.status, "phases": self.phases, "gates": self.gates,
                "evidence": self.evidence, "limits": LIMITS}


def _tcp_to_flange(T_tcp):
    return T_tcp @ geo.invert(rb._TOOL0 @ geo.make_transform(None, rb.TCP_FROM_TOOL0_M))


def _hull_polygon(xy):
    hull = ConvexHull(xy)
    return xy[hull.vertices]


def _poly_inside_rect(poly, zone, margin):
    return bool(zone.contains_xy(poly, margin=margin).all())


def _poly_rect_gap(poly, rect):
    """Minimum XY distance from polygon vertices to rectangle (0 if any vertex inside, negative depth ignored)."""
    x0, x1, y0, y1 = rect
    dx = np.maximum(np.maximum(x0 - poly[:, 0], poly[:, 0] - x1), 0.)
    dy = np.maximum(np.maximum(y0 - poly[:, 1], poly[:, 1] - y1), 0.)
    return float(np.hypot(dx, dy).min())


# ------------------------------------------------------------------------------ drawer-operation keep-out
def drawer_operation_sweep(geometry, camera_T_flange, step_deg=4.0):
    """Surface samples of the robot along the recorded drawer program."""
    steps = json.loads(RECORDED.read_text())["steps"]
    q_prev, chunks, n_configs = None, [], 0

    def sample(q, width=0.02):
        nonlocal n_configs
        parts = geometry.robot_points(q, width, camera_T_flange)
        chunks.append(np.vstack(list(parts.values())))
        n_configs += 1

    for step in steps:
        if step["kind"] == "MOVE_JOINT_ABSOLUTE":
            q = np.array(step["joint_deg"], float)
            for qi in (col.interpolate_joints(q_prev, q, step_deg) if q_prev is not None else [q]):
                sample(qi)
            q_prev = q
        elif step["kind"] == "MOVE_LINE_RELATIVE_BASE" and q_prev is not None:
            delta = np.array(step["delta_mm_zyz_deg"][:3], float) / 1000.
            T0 = rb.tcp_pose(q_prev)
            length = np.linalg.norm(delta)
            seed = q_prev
            for f in np.linspace(0, 1, max(2, int(np.ceil(length / 0.02)) + 1)):
                T = T0.copy()
                T[:3, 3] += delta * f
                solution = rb.solve_ik(_tcp_to_flange(T), [seed], tol_mm=1.0, tol_deg=0.5)
                if solution is None:
                    raise RuntimeError("recorded drawer MoveL could not be resolved by IK")
                seed = solution[0]
                sample(seed)
            q_prev = seed
    return np.vstack(chunks), n_configs


def zone_gates(scanner):
    """Footprint-independent zone gates. Returns a dict with numbers and booleans (``passed``)."""
    wc, zone = scanner.workcell, scanner.workcell.zone
    inner_lo, inner_hi = wc.support_xy_min + EDGE_MARGIN_M, wc.support_xy_max - EDGE_MARGIN_M
    on_support = bool(zone.x_min >= inner_lo[0] and zone.x_max <= inner_hi[0] and zone.y_min >= inner_lo[1] and zone.y_max <= inner_hi[1]
                      and zone.z >= wc.support_top_z - 1e-9)
    sweep = wc.drawer_sweep_xy()
    gap = max(zone.x_min - sweep[1], sweep[0] - zone.x_max, zone.y_min - sweep[3], sweep[2] - zone.y_max)
    points, n_configs = drawer_operation_sweep(scanner.geometry, scanner.cal.T_flange_cam_cal)
    slab_c = np.array([(zone.x_min + zone.x_max) / 2., (zone.y_min + zone.y_max) / 2., zone.z + 0.05])
    slab_s = np.array([zone.x_max - zone.x_min, zone.y_max - zone.y_min, 0.10])
    robot_gap = float(col.box_signed_distance(points, slab_c, slab_s).min())
    passed = bool(on_support and gap >= DRAWER_SWEEP_MARGIN_M and robot_gap >= ROBOT_OPS_CLEARANCE_M)
    return {"passed": passed, "on_support_with_edge_margin": on_support, "edge_margin_mm": EDGE_MARGIN_M * 1000,
            "drawer_sweep_xy_m": [round(v, 4) for v in sweep], "zone_to_drawer_sweep_gap_mm": round(gap * 1000, 1),
            "required_gap_mm": DRAWER_SWEEP_MARGIN_M * 1000,
            "zone_to_recorded_drawer_program_robot_gap_mm": round(robot_gap * 1000, 1),
            "required_robot_gap_mm": ROBOT_OPS_CLEARANCE_M * 1000, "program_configs_sampled": n_configs,
            "zone_xy_m": [zone.x_min, zone.x_max, zone.y_min, zone.y_max], "zone_z_m": zone.z}


# ------------------------------------------------------------------------------ path building
def _world_with_neighbours(scanner):
    boxes = {n: (c, s) for n, (c, s, _) in scanner.workcell.boxes().items()}
    for i, (label, mesh) in enumerate(getattr(scanner, "registered", [])):
        lo, hi = mesh.get_min_bound(), mesh.get_max_bound()
        boxes[f"registered_{i}_{label}"] = ((lo + hi) / 2., hi - lo)
    return col.MeshWorld(meshes=scanner.workcell.zone_meshes(), boxes=boxes)


class _Checker:
    def __init__(self, scanner, held_points, T_flange_ref, world):
        self.scanner, self.world = scanner, world
        self.camera_T = scanner.cal.T_flange_cam_cal
        self.held_local = geo.apply(geo.invert(T_flange_ref), held_points)   # carried cloud in the flange frame
        self.min_clear = {"arm": np.inf, "rg2": np.inf, "held": np.inf}

    def clearance(self, q, width, with_held=True):
        parts = self.scanner.geometry.robot_points(q, width, self.camera_T)
        T = rb.flange_pose(q)
        worst = np.inf
        self.last_violation = ("", 0.0)
        for name, pts in parts.items():
            if name in col.BASE_MOUNTED:
                continue
            is_rg2 = name.startswith("rg2")
            d = self.world.distance(pts).min()
            self.min_clear["rg2" if is_rg2 else "arm"] = min(self.min_clear["rg2" if is_rg2 else "arm"], float(d))
            slack = d - (gr.TOOL_MARGIN_M if is_rg2 else gr.ARM_MARGIN_M)
            if slack < worst:
                worst, self.last_violation = slack, (name, float(d))
        if with_held:
            d = self.world.distance(geo.apply(T, self.held_local)).min()
            self.min_clear["held"] = min(self.min_clear["held"], float(d))
            if d - HELD_MARGIN_M < worst:
                worst, self.last_violation = d - HELD_MARGIN_M, ("held_object", float(d))
        return float(worst)

    def cartesian(self, T_a, T_b, q_seed, width, step=0.010, with_held=True):
        distance = np.linalg.norm(T_b[:3, 3] - T_a[:3, 3])
        qs, seed = [], q_seed
        for f in np.linspace(0, 1, max(2, int(np.ceil(distance / step)) + 1)):
            T = T_a.copy()
            T[:3, 3] = T_a[:3, 3] + (T_b[:3, 3] - T_a[:3, 3]) * f
            solution = rb.solve_ik(T, [seed], tol_mm=0.5, tol_deg=0.2)
            if solution is None:
                return None, "IK_FAILED_ALONG_LEG"
            q = solution[0]
            if np.max(np.abs(q - seed)) > 25.:
                return None, "JOINT_JUMP_ALONG_LEG"
            slack = self.clearance(q, width, with_held)
            if slack < 0:
                return None, f"COLLISION_ALONG_LEG:{self.last_violation[0]}@{self.last_violation[1] * 1000:.1f}mm"
            qs.append(q)
            seed = q
        return qs, "OK"

    def joint_move(self, q_a, q_b, width, obstacle_points=None, obstacle_clearance=0.010, with_held=True):
        """Joint-linear move, checked every 2 deg. ``obstacle_points`` (the measured object cloud) are kept clear of every robot
        surface sample by ``obstacle_clearance`` (used for the unheld transit so the wrist cannot pass through the target)."""
        samples = col.interpolate_joints(q_a, q_b, 2.0)
        tree = cKDTree(obstacle_points) if obstacle_points is not None else None
        for q in samples:
            if not rb.within_limits(q, 0.0):
                return None, "JOINT_LIMIT"
            if tree is not None:
                allp = np.vstack([p for n, p in self.scanner.geometry.robot_points(q, width, self.camera_T).items() if n not in col.BASE_MOUNTED])
                if tree.query(allp)[0].min() < obstacle_clearance:
                    return None, "COLLISION_WITH_TARGET_OBJECT"
            if self.clearance(q, width, with_held) < 0:
                return None, f"COLLISION_ALONG_TRANSFER:{self.last_violation[0]}@{self.last_violation[1] * 1000:.1f}mm"
        return samples, "OK"


def _truth_object(scanner):
    for p in scanner.world.placements:
        if not p.obj.registered_class:
            return p
    return None


def _hull_com(vertices):
    hull = ConvexHull(vertices)
    interior = vertices.mean(axis=0)
    total, acc = 0.0, np.zeros(3)
    for simplex in hull.simplices:
        a, b, c = vertices[simplex]
        vol = abs(np.dot(a - interior, np.cross(b - interior, c - interior))) / 6.
        total += vol
        acc += vol * (a + b + c + interior) / 4.
    return acc / total


def simulate_place(scanner, grasp, points):
    """Lift the object with the planned grasp and place it in the marked rectangle; honest status, evidence per phase."""
    zone, wc = scanner.workcell.zone, scanner.workcell
    result = PlaceResult(False, "NOT_RUN")
    gates = zone_gates(scanner)
    result.gates["zone"] = gates
    if not gates["passed"]:
        result.status = "ZONE_GATE_FAILED"
        return result

    # ---- 0. the grasp must hold on the TRUE object before anything is lifted (evaluation of the planner's grasp)
    truth = _truth_object(scanner)
    if truth is None:
        result.status = "NO_TRUTH_OBJECT_TO_AUDIT"
        return result
    audit = gr.audit_against_truth(scanner, grasp, truth.mesh())
    result.evidence["grasp_audit"] = audit
    result.phases.append({"phase": "grasp_closure_audit", "ok": audit["passed"]})
    if not audit["passed"]:
        result.status = "GRASP_AUDIT_FAILED"
        return result

    points = np.asarray(points, float)
    world = _world_with_neighbours(scanner)
    T_g = grasp.T_flange
    checker = _Checker(scanner, points, T_g, world)
    centroid = grasp.object_centroid
    bottom_gap_target = zone.z + RELEASE_GAP_M

    # ---- choose the placement yaw: footprint entirely inside the zone, disjoint from the drawer sweep
    sweep = wc.drawer_sweep_xy()
    chosen = None
    tried = []
    for dpsi in sorted(np.arange(-180, 181, 30), key=lambda v: (abs(v), v)):
        R = geo.make_transform(Rotation.from_euler("z", np.radians(dpsi)).as_matrix())
        to_origin = geo.make_transform(None, [-centroid[0], -centroid[1], 0.0])
        T_move = geo.make_transform(None, [zone.center()[0], zone.center()[1], 0.0]) @ R @ to_origin
        T_move[2, 3] += bottom_gap_target - grasp.floor_z   # bottom of the cloud frame: floor_z -> zone surface + gap
        moved = geo.apply(T_move, points)
        poly = _hull_polygon(moved[:, :2])
        centre = poly.mean(axis=0)
        grown = centre + (poly - centre) * (1 + FOOTPRINT_TOLERANCE_M / max(1e-6, np.linalg.norm(poly - centre, axis=1).max()))
        inside = _poly_inside_rect(grown, zone, ZONE_FOOTPRINT_MARGIN_M)
        gap = _poly_rect_gap(grown, sweep)
        tried.append({"dpsi_deg": float(dpsi), "inside_zone": inside, "gap_to_drawer_sweep_mm": round(gap * 1000, 1)})
        if inside and gap >= DRAWER_SWEEP_MARGIN_M:
            chosen = (float(dpsi), T_move, moved, poly)
            break
    result.evidence["yaw_candidates"] = tried[:4]
    if chosen is None:
        result.status = "FOOTPRINT_DOES_NOT_FIT_ZONE"
        return result
    dpsi, T_move, moved, poly = chosen
    result.target_footprint = poly
    result.placed_cloud = moved
    T_place = T_move @ T_g
    result.place_flange = T_place
    width_open, width_grip = grasp.open_width_m, grasp.grip_width_m
    wc_planner = scanner.world_planner

    def tcp(q):
        return rb.tcp_pose(q)[:3, 3]

    # ---- legs
    def record(name, qs, ok, reason, width):
        result.phases.append({"phase": name, "ok": ok, "reason": reason, "samples": len(qs) if qs else 0, "width_mm": round(width * 1000, 1)})
        if qs:
            result.paths[name] = [tcp(q).round(4).tolist() for q in qs]
            result.joint_paths[name] = np.asarray(qs).copy()

    # 0) unheld transit from where the last scan left the arm to the pre-grasp pose (target cloud = obstacle)
    q_now = getattr(scanner, "q_current", None)
    if q_now is None:
        record("transit_to_pregrasp", None, False, "NO_CURRENT_JOINT_STATE", width_open)
        result.status = "TRANSIT_NO_CURRENT_JOINT_STATE"
        return result
    qs, reason = checker.joint_move(np.asarray(q_now, float), grasp.q_pregrasp, width_open, obstacle_points=points, with_held=False)
    record("transit_to_pregrasp", qs, qs is not None, reason, width_open)
    if qs is None:
        result.status = "TRANSIT_" + reason
        return result
    result.evidence["transit_max_joint_change_deg"] = round(float(np.max(np.abs(np.asarray(grasp.q_pregrasp) - q_now))), 1)
    # a) pre-grasp -> grasp (open, no held object); b) close; c) lift (held)
    T_pre = T_g.copy()
    T_pre[2, 3] += gr.APPROACH_HEIGHT_M
    qs, reason = checker.cartesian(T_pre, T_g, grasp.q_pregrasp, width_open, with_held=False)
    record("approach_down", qs, qs is not None, reason, width_open)
    if qs is None:
        result.status = "APPROACH_" + reason
        return result
    q_grasp = qs[-1]
    T_lift = T_g.copy()
    T_lift[2, 3] += LIFT_HEIGHT_M
    qs, reason = checker.cartesian(T_g, T_lift, q_grasp, width_grip)
    record("lift", qs, qs is not None, reason, width_grip)
    if qs is None:
        result.status = "LIFT_" + reason
        return result
    q_lift = qs[-1]
    # carry height: above everything the object could hit between pick and zone
    T_above = T_place.copy()
    T_above[2, 3] += LIFT_HEIGHT_M
    solution = rb.solve_ik(T_above, [q_lift] + list(rb.HOME_SEEDS_DEG), tol_mm=0.5, tol_deg=0.2)
    if solution is None:
        record("transfer", None, False, "IK_UNREACHABLE_ABOVE_ZONE", width_grip)
        result.status = "PLACE_IK_UNREACHABLE"
        return result
    q_above = solution[0]
    samples, reason = checker.joint_move(q_lift, q_above, width_grip)
    record("transfer", samples, samples is not None, reason, width_grip)
    if samples is None:
        result.status = "TRANSFER_" + reason
        return result
    jump = float(np.max(np.abs(q_above - q_lift)))
    result.evidence["transfer_max_joint_change_deg"] = round(jump, 1)
    transfer_flanges = [rb.flange_pose(q) for q in samples]
    qs, reason = checker.cartesian(T_above, T_place, q_above, width_grip)
    record("lower", qs, qs is not None, reason, width_grip)
    if qs is None:
        result.status = "LOWER_" + reason
        return result
    q_place = qs[-1]
    T_retreat = T_place.copy()
    T_retreat[2, 3] += LIFT_HEIGHT_M
    qs, reason = checker.cartesian(T_place, T_retreat, q_place, width_open, with_held=False)
    record("release_retreat", qs, qs is not None, reason, width_open)
    if qs is None:
        result.status = "RETREAT_" + reason
        return result
    result.evidence["min_clearance_mm"] = {k: round(v * 1000, 1) for k, v in checker.min_clear.items()}
    result.evidence["place_q_deg"] = q_place.round(2).tolist()
    result.evidence["place_tcp_base_mm"] = (tcp(q_place) * 1000).round(1).tolist()
    result.evidence["placement_yaw_change_deg"] = dpsi

    # ---- truth side: true object carried rigidly; release gap; settle; footprint audit
    truth_vertices = np.asarray(truth.mesh().vertices)
    sample_points = geo.sample_surface(truth.mesh(), 2500, 9)
    carried_min = np.inf
    for T_f in transfer_flanges:
        pts = geo.apply(T_f @ geo.invert(T_g), sample_points)
        carried_min = min(carried_min, float(world.distance(pts).min()))
    result.evidence["truth_carry_min_clearance_to_cell_mm"] = round(carried_min * 1000, 2)
    if carried_min < 0.0005:
        result.phases.append({"phase": "truth_carry", "ok": False})
        result.status = "TRUE_OBJECT_COLLIDES_DURING_CARRY"
        return result
    final_truth = geo.apply(T_move, truth_vertices)
    bottom_z = float(final_truth[:, 2].min())
    release_gap = bottom_z - zone.z
    sole = final_truth[final_truth[:, 2] < bottom_z + 0.0005]
    com = _hull_com(final_truth)
    if len(sole) >= 3 and np.ptp(sole[:, :2], axis=0).min() > 1e-4:
        sole_poly = _hull_polygon(sole[:, :2])
        edges = np.roll(sole_poly, -1, axis=0) - sole_poly   # scipy hull vertices are counter-clockwise
        margin = float(min(np.cross(edges[i], com[:2] - sole_poly[i]) / np.linalg.norm(edges[i]) for i in range(len(edges))))
        stable = margin > 0
    else:
        margin, stable = -1.0, False
    truth_poly = _hull_polygon(final_truth[:, :2])
    in_zone_truth = _poly_inside_rect(truth_poly, zone, 0.0)
    gap_truth = _poly_rect_gap(truth_poly, sweep)
    result.placed_truth_footprint = truth_poly
    result.evidence["release"] = {"release_gap_mm": round(release_gap * 1000, 2), "com_support_margin_mm": round(margin * 1000, 2),
                                  "quasi_static_stable": bool(stable), "truth_footprint_in_zone": bool(in_zone_truth),
                                  "truth_footprint_gap_to_drawer_sweep_mm": round(gap_truth * 1000, 1),
                                  "truth_footprint_zone_margin_mm": round(float(zone.edge_clearance(truth_poly).min()) * 1000, 1)}
    result.gates["footprint"] = {"measured_hull_inside_zone": True, "truth_hull_inside_zone": bool(in_zone_truth),
                                 "disjoint_from_drawer_sweep": bool(gap_truth >= DRAWER_SWEEP_MARGIN_M)}
    result.phases.append({"phase": "release_settle_audit", "ok": bool(stable and in_zone_truth and gap_truth >= DRAWER_SWEEP_MARGIN_M)})
    if not stable:
        result.status = "PLACED_UNSTABLE"
    elif not in_zone_truth:
        result.status = "TRUE_FOOTPRINT_OUTSIDE_ZONE"
    elif gap_truth < DRAWER_SWEEP_MARGIN_M:
        result.status = "TRUE_FOOTPRINT_NEAR_DRAWER_SWEEP"
    else:
        result.status, result.success = "PLACED_IN_ZONE", True
    return result
