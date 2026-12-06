"""Camera-first object-centred orbit: camera poses on an outer arc, RG2 inboard, flange poses via the hand-eye transform.

Design (docs: LockerBot 미확인 물체 스캔 및 파지 설계, "카메라가 바깥쪽을 도는 원호 스캔"):
1. the camera pose on the arc is generated first (optical axis through the object centre, camera outside);
2. the roll about the optical axis is chosen so the RG2 / TCP lies inboard (smallest TCP horizontal radius);
3. flange pose = camera pose @ inv(hand-eye); the flange pose is solved with IK on the real M0609 chain;
4. every waypoint and every interpolated joint sample is checked against joint limits and cell clearance, and the
   gripper/bracket may not hide the target (occlusion test); roll is adjusted only if that fails.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import collision as col
from . import geometry as geo
from . import render as rn
from . import robot as rb

SCAN_WIDTH_M = 0.060  # RG2 opening while scanning
ARC_STEP_DEG = 12.
ARC_HALF_SPAN_DEG = 108.


def base_facing_azimuth(center):
    return float(np.degrees(np.arctan2(-center[1], -center[0])))


def arc_offsets(step_deg, half_span_deg):
    return np.arange(step_deg, half_span_deg + 1e-9, step_deg)


@dataclass
class ViewSpec:
    azimuth_deg: float
    tilt_deg: float      # optical axis angle from straight down
    distance_m: float
    roll_deg: float | None = None  # None = inboard roll


@dataclass
class ViewPose:
    spec: ViewSpec
    roll_deg: float
    T_base_cam: np.ndarray
    T_base_flange: np.ndarray
    q_deg: np.ndarray | None = None
    ok: bool = False
    reason: str = ""
    tcp_radius_m: float = 0.0
    flange_radius_m: float = 0.0
    clearance_m: float = np.nan


def camera_pose(center, azimuth_deg, tilt_deg, distance_m, roll_deg):
    """Optical-frame camera pose on the outer arc looking at ``center``. Roll about the optical axis (deg)."""
    az, tilt = np.radians(azimuth_deg), np.radians(tilt_deg)
    outward = np.array([np.sin(tilt) * np.cos(az), np.sin(tilt) * np.sin(az), np.cos(tilt)])
    forward = -outward
    rotation = geo.look_at_rotation(forward, roll=np.radians(roll_deg))
    return geo.make_transform(rotation, np.asarray(center, float) + distance_m * outward)


def flange_from_camera(T_base_cam, T_flange_cam):
    return T_base_cam @ geo.invert(T_flange_cam)


def tcp_from_flange(T_flange):
    return T_flange @ rb._TOOL0 @ geo.make_transform(None, rb.TCP_FROM_TOOL0_M)


def roll_table(center, tilt_deg, distance_m, T_flange_cam, step_deg=5.0):
    """(roll_deg, tcp_radius, flange_radius) for rolls 0..360 at azimuth 0 (radii do not depend on azimuth)."""
    rows = []
    for roll in np.arange(0., 360., step_deg):
        T_cam = camera_pose(center, 0.0, tilt_deg, distance_m, roll)
        T_flange = flange_from_camera(T_cam, T_flange_cam)
        tcp = tcp_from_flange(T_flange)
        axis = np.asarray(center[:2])
        rows.append((float(roll), float(np.linalg.norm(tcp[:2, 3] - axis)), float(np.linalg.norm(T_flange[:2, 3] - axis))))
    return rows


def inboard_roll(center, tilt_deg, distance_m, T_flange_cam):
    return min(roll_table(center, tilt_deg, distance_m, T_flange_cam), key=lambda row: row[1])[0]


def occluded_by_tool(geometry, q_deg, camera, T_base_cam, center, radius_m, camera_T_flange, width_m=SCAN_WIDTH_M):
    """True if the RG2/bracket hides the sphere (centre, radius) from the camera."""
    parts = geometry.robot_points(q_deg, width_m, None, include_arm=False)
    points = np.vstack(list(parts.values()))
    u, v, z = rn.project(points, camera, T_base_cam)
    cu, cv_, cz = rn.project(np.atleast_2d(center), camera, T_base_cam)
    if cz[0] <= 0:
        return True
    radius_px = camera.fx * radius_m / cz[0]
    near = (z > 0) & (z < cz[0] + radius_m) & (np.hypot(u - cu[0], v - cv_[0]) < radius_px)
    return bool(near.any())


class OrbitPlanner:
    def __init__(self, workcell, geometry, world, camera, T_flange_cam, *, margin_m=0.020, max_joint_jump_deg=70.):
        self.workcell, self.geometry, self.world = workcell, geometry, world
        self.camera, self.T_flange_cam = camera, T_flange_cam
        self.margin, self.max_jump = margin_m, max_joint_jump_deg

    def solve_view(self, center, spec, seed_q=None, target_radius_m=0.04, roll_offsets=(0., 20., -20., 40., -40.)):
        """Pose one view: inboard roll first, adjust roll only if occlusion / IK / clearance fail."""
        base_roll = spec.roll_deg if spec.roll_deg is not None else inboard_roll(center, spec.tilt_deg, spec.distance_m, self.T_flange_cam)
        last = None
        for offset in roll_offsets:
            roll = base_roll + offset
            T_cam = camera_pose(center, spec.azimuth_deg, spec.tilt_deg, spec.distance_m, roll)
            T_flange = flange_from_camera(T_cam, self.T_flange_cam)
            tcp = tcp_from_flange(T_flange)
            view = ViewPose(spec, roll, T_cam, T_flange, tcp_radius_m=float(np.linalg.norm(tcp[:2, 3] - center[:2])),
                            flange_radius_m=float(np.linalg.norm(T_flange[:2, 3] - center[:2])))
            seeds = ([seed_q] if seed_q is not None else []) + list(rb.HOME_SEEDS_DEG)
            solution = rb.solve_ik(T_flange, seeds)
            if solution is None:
                view.reason = "IK_UNREACHABLE"
                last = last or view
                continue
            q = solution[0]
            if seed_q is not None and np.max(np.abs(q - seed_q)) > self.max_jump:
                view.reason, view.q_deg = "JOINT_JUMP", q
                last = last or view
                continue
            clearance, part = col.configuration_clearance(self.world, self.geometry, q, SCAN_WIDTH_M, self.T_flange_cam)
            view.q_deg, view.clearance_m = q, clearance
            if clearance < self.margin:
                view.reason = f"COLLISION:{part}"
                last = last or view
                continue
            if occluded_by_tool(self.geometry, q, self.camera, T_cam, center, target_radius_m, self.T_flange_cam):
                view.reason = "TOOL_OCCLUDES_TARGET"
                last = last or view
                continue
            view.ok, view.reason = True, "OK" if offset == 0 else f"OK(roll {offset:+.0f})"
            return view
        return last

    def solve_camera_pose(self, T_cam, seed_q, look_point, look_radius_m, roll_offsets=(0., 90., -90., 180.),
                          max_jump_deg=90.):
        """IK + clearance + tool-occlusion for an arbitrary optical-frame camera pose (Next-Best-Scan candidates).

        For an area sensor the roll about the optical axis does not change what is measured, so every roll offset is
        tried and the valid solution with the *smallest joint motion* from ``seed_q`` is returned (J4/J6 are unwrapped
        by +-360 deg toward the current joints first). Solutions that would turn any joint by more than
        ``max_jump_deg`` are rejected: a joint-linear move between them swings the wrist around (JOINT_JUMP).
        """
        best, last = None, None
        for offset in roll_offsets:
            T = T_cam.copy()
            if offset:
                T[:3, :3] = T_cam[:3, :3] @ geo.rotation_z(np.radians(offset))
            T_flange = flange_from_camera(T, self.T_flange_cam)
            spec = ViewSpec(float(np.degrees(np.arctan2(T[1, 3] - look_point[1], T[0, 3] - look_point[0]))),
                            float(np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1)))),
                            float(np.linalg.norm(T[:3, 3] - look_point)), offset)
            view = ViewPose(spec, offset, T, T_flange)
            seeds = ([seed_q] if seed_q is not None else []) + list(rb.HOME_SEEDS_DEG)[:2]
            solution = rb.solve_ik(T_flange, seeds, max_nfev=40)
            if solution is None:
                view.reason = "IK_UNREACHABLE"
                last = last or view
                continue
            q = np.array(solution[0], float)
            if seed_q is not None:
                for axis in (3, 5):   # same flange pose, nearest winding of the continuous wrist joints
                    nearest = seed_q[axis] + np.remainder(q[axis] - seed_q[axis] + 180., 360.) - 180.
                    if rb.JOINT_LIMITS_DEG[axis, 0] <= nearest <= rb.JOINT_LIMITS_DEG[axis, 1]:
                        q[axis] = nearest
            jump = float(np.max(np.abs(q - seed_q))) if seed_q is not None else 0.0
            view.q_deg = q
            if jump > max_jump_deg:
                view.reason = f"JOINT_JUMP:{jump:.0f}"
                last = view
                continue
            if best is not None and jump >= best[0]:
                continue        # cannot beat the current best; skip the costly checks
            clearance, part = col.configuration_clearance(self.world, self.geometry, q, SCAN_WIDTH_M, self.T_flange_cam)
            view.clearance_m = clearance
            if clearance < self.margin:
                view.reason = f"COLLISION:{part}"
                last = view
                continue
            if occluded_by_tool(self.geometry, q, self.camera, T, look_point, look_radius_m, self.T_flange_cam):
                view.reason = "TOOL_OCCLUDES_TARGET"
                last = view
                continue
            view.ok = True
            view.reason = ("OK" if offset == 0 else f"OK(roll {offset:+.0f})") + f" max joint {jump:.0f} deg"
            best = (jump, view)
        return best[1] if best else last

    def plan_arc(self, center, base_azimuth_deg, tilt_deg, distance_m, *, step_deg=12., half_span_deg=120., seed_q=None):
        """Reachable contiguous arc around ``base_azimuth_deg`` (both directions). Returns (views, rejected)."""
        views, rejected = {}, []
        start = self.solve_view(center, ViewSpec(base_azimuth_deg, tilt_deg, distance_m), seed_q)
        if start is None or not start.ok:
            return [], [start] if start else []
        views[0.0] = start
        for sign in (+1, -1):
            previous = start
            for offset in arc_offsets(step_deg, half_span_deg):
                spec = ViewSpec(base_azimuth_deg + sign * offset, tilt_deg, distance_m)
                view = self.solve_view(center, spec, previous.q_deg)
                if view is None or not view.ok:
                    rejected.append(view)
                    break
                ok, clearance, where = col.path_clearance(
                    self.world, self.geometry, previous.q_deg, view.q_deg, SCAN_WIDTH_M, self.T_flange_cam,
                    margin_m=self.margin)
                if not ok:
                    view.ok, view.reason = False, f"PATH_COLLISION:{where[0]}@{where[1]:.2f}"
                    rejected.append(view)
                    break
                views[sign * offset] = view
                previous = view
        ordered = [views[k] for k in sorted(views)]
        return ordered, rejected

    def path_samples(self, views, per_segment=2):
        """Joint-linear samples between consecutive checked views: [(q, azimuth_deg_estimate)]."""
        out = []
        for a, b in zip(views[:-1], views[1:]):
            for i in range(per_segment):
                f = i / per_segment
                out.append((a.q_deg + (b.q_deg - a.q_deg) * f, a.spec.azimuth_deg + (b.spec.azimuth_deg - a.spec.azimuth_deg) * f))
        out.append((views[-1].q_deg, views[-1].spec.azimuth_deg))
        return out
