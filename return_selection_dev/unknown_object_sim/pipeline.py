"""Scan stage of the experiment: overview detection, camera-first orbit traversal with rendered depth frames, fusion,
coverage-driven extra views. Grasp and placement live in ``grasp.py`` / ``place.py``.

Truth boundary: ``World`` owns the simulator truth (meshes that are rendered / collided). Everything after rendering
(``Scanner``) receives only depth frames, the *recorded* robot joints (with encoder noise and timestamp latency) and the
*calibrated* hand-eye / intrinsics; it never touches ``World.truth``.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from . import collision as col
from . import fusion as fu
from . import geometry as geo
from . import objects as ob
from . import orbit as orb
from . import perception as pc
from . import render as rn
from . import robot as rb
from . import scene as sc


# Taubin iterations for the displayed surface only (web / RViz); grasp planning reads the raw fused values.
DISPLAY_SMOOTHING = 10


def lift_position_only(q_from, target_xyz, tol_m=0.002):
    """Joint configuration near ``q_from`` whose flange reaches ``target_xyz``; orientation is only softly kept."""
    from scipy.optimize import least_squares
    R0 = rb.flange_pose(q_from)[:3, :3]
    lower, upper = rb.JOINT_LIMITS_DEG[:, 0] + 0.2, rb.JOINT_LIMITS_DEG[:, 1] - 0.2

    def residual(q_deg):
        pose = rb.flange_pose(q_deg)
        drift = geo.rotation_angle(pose[:3, :3], R0)
        return np.concatenate((pose[:3, 3] - target_xyz, [0.01 * drift]))

    start = np.clip(q_from, lower + 1e-6, upper - 1e-6)
    result = least_squares(residual, start, bounds=(lower, upper), max_nfev=200, diff_step=1e-3)
    position_error = np.linalg.norm(rb.flange_pose(result.x)[:3, 3] - target_xyz)
    return np.asarray(result.x, float) if position_error <= tol_m else None


@dataclass
class Calibration:
    """What the pipeline believes (calibrated) vs what the simulator renders with (true)."""
    T_flange_cam_cal: np.ndarray
    T_flange_cam_true: np.ndarray
    camera_cal: rb.CameraModel
    camera_true: rb.CameraModel
    latency_s: float = 0.008
    encoder_noise_deg: float = 0.01
    description: dict = field(default_factory=dict)


def make_calibration(seed, *, mount_error_mm=1.5, mount_error_deg=0.25, intrinsic_error=0.003, principal_px=0.6, latency_s=0.008):
    rng = np.random.default_rng(seed + 7919)
    cal = rb.load_hand_eye()
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    direction = rng.normal(size=3)
    direction /= np.linalg.norm(direction)
    delta = geo.make_transform(Rotation.from_rotvec(axis * np.radians(mount_error_deg)).as_matrix(), direction * mount_error_mm / 1000.)
    true = cal @ delta
    camera_cal = rb.CameraModel()
    camera_true = rb.CameraModel(fx=camera_cal.fx * (1 + intrinsic_error), fy=camera_cal.fy * (1 - intrinsic_error * 0.7),
                                 cx=camera_cal.cx + principal_px, cy=camera_cal.cy - principal_px)
    return Calibration(cal, true, camera_cal, camera_true, latency_s, 0.01, dict(
        mount_error_mm=mount_error_mm, mount_error_deg=mount_error_deg, intrinsic_error=intrinsic_error,
        principal_px=principal_px, latency_s=latency_s,
        note="true mount/intrinsics differ from the calibrated values the pipeline uses (seeded)"))


@dataclass
class Placement:
    obj: ob.TruthObject
    x: float
    y: float
    yaw: float
    z: float

    def mesh(self):
        return self.obj.placed_mesh(self.x, self.y, self.z, self.yaw)


class World:
    """Simulator-side truth: cell + placed objects. Used for rendering, collision audit and evaluation only."""

    def __init__(self, workcell, placements):
        self.workcell = workcell
        self.placements = placements

    def object_meshes(self):
        return {f"obj:{p.obj.name}": p.mesh() for p in self.placements}

    def render_meshes(self, tool_meshes):
        meshes = dict(self.workcell.box_meshes())
        meshes.update(self.workcell.zone_meshes())
        meshes.update(self.object_meshes())
        meshes.update({f"tool:{k}": v for k, v in tool_meshes.items()})
        return meshes

    def mesh_names(self, tool_meshes):
        return list(self.render_meshes(tool_meshes))


def place_objects(workcell, specs, seed):
    """Place objects on the tray without overlap. ``specs`` = list of (TruthObject, (x, y) or None, yaw or None)."""
    rng = np.random.default_rng(seed + 31)
    placed = []
    lo, hi = workcell.tray_xy_min + 0.05, workcell.tray_xy_max - 0.05
    for obj, xy, yaw in specs:
        footprint = max(obj.meta["bbox_m"][:2]) / 2. + 0.015
        for _ in range(200):
            x, y = xy if xy is not None else (rng.uniform(lo[0], hi[0]), rng.uniform(lo[1], hi[1]))
            if all(np.hypot(x - p.x, y - p.y) > footprint + max(p.obj.meta["bbox_m"][:2]) / 2. + 0.02 for p in placed):
                break
            if xy is not None:
                raise ValueError("requested object position overlaps another object")
        else:
            raise RuntimeError("could not place all objects on the tray")
        placed.append(Placement(obj, float(x), float(y), float(yaw if yaw is not None else rng.uniform(0, 2 * np.pi)), workcell.tray_top_z))
    return placed


@dataclass
class FrameRecord:
    index: int
    kind: str                # overview | orbit | extra
    t: float
    q_true_deg: np.ndarray
    q_rec_deg: np.ndarray
    T_est: np.ndarray        # pipeline pose: FK(recorded q) @ calibrated hand-eye
    T_true: np.ndarray
    depth_mm: np.ndarray
    used_for_fusion: bool = False
    azimuth_deg: float = 0.0
    tilt_deg: float = 0.0
    note: str = ""


class Scanner:
    def __init__(self, world, geometry, calibration, config, rng, *, on_progress=None, on_move=None, on_frame=None):
        self.world, self.geometry, self.cal, self.cfg, self.rng = world, geometry, calibration, config, rng
        self.on_progress = on_progress
        self.on_move, self.on_frame = on_move, on_frame
        self.workcell = world.workcell
        self.renderer = rn.DepthRenderer(calibration.camera_true, rn.NoiseModel(), seed=config["seed"])
        self.world_planner = col.workcell_world(self.workcell)  # the planner only knows the fixed cell
        self.planner = orb.OrbitPlanner(self.workcell, geometry, self.world_planner, calibration.camera_cal,
                                        calibration.T_flange_cam_cal)
        self.frames: list[FrameRecord] = []
        self.events: list[dict] = []
        self.registered = [(p.obj.registered_class, p.mesh()) for p in world.placements if p.obj.registered_class]
        self.detector = pc.MockRegisteredDetector(self.registered) if self.registered else None
        self.q_current = None

    def log(self, stage, status, **data):
        self.events.append({"stage": stage, "status": status, **data})

    def progress(self, phase, points=None, surface=None, filled=None):
        if self.on_progress is not None:
            if filled is None:
                self.on_progress(phase, len(getattr(self, "used", ())), points, surface)
            else:
                self.on_progress(phase, len(getattr(self, "used", ())), points, surface, filled)

    # --------------------------------------------------------------------------- frame capture
    def capture(self, q_true, q_rec, kind, t, azimuth=0.0, tilt=0.0, note="", *, travel_s=None):
        if self.on_move is not None:
            self.on_move(q_true, kind, travel_s)
        T_true = rb.flange_pose(q_true) @ self.cal.T_flange_cam_true
        tool = self.geometry.tool_meshes(q_true, orb.SCAN_WIDTH_M)
        frame = self.renderer.render(T_true, self.world.render_meshes(tool))
        T_est = rb.flange_pose(q_rec) @ self.cal.T_flange_cam_cal
        record = FrameRecord(len(self.frames), kind, t, np.asarray(q_true), np.asarray(q_rec), T_est, T_true, frame.depth_mm,
                             azimuth_deg=azimuth, tilt_deg=tilt, note=note)
        self.frames.append(record)
        if self.on_frame is not None:
            self.on_frame(record)
        return record

    def recorded_q(self, q_true, dq_dt):
        noise = self.rng.normal(size=6) * self.cal.encoder_noise_deg
        return np.asarray(q_true) - np.asarray(dq_dt) * self.cal.latency_s + noise

    # --------------------------------------------------------------------------- return to the tray scan pose
    def return_path(self, q_home, lift_m=0.10, joint_speed_deg_s=30.0, max_jump_deg=180.0):
        """Lift the flange straight up, then go directly to ``q_home``; [(q_deg, seconds)] or None if not safe.

        Both segments are joint-linear and checked like every scan move (every interpolated sample against the cell
        and the scanned object's envelope, with the planner margin). None means the caller should fall back to
        retracing the already-checked scan path.
        """
        if self.q_current is None:
            return None
        q_now = np.asarray(self.q_current, float)
        here = rb.flange_pose(q_now)
        back = -(here @ self.cal.T_flange_cam_cal)[:3, 2]        # away from the object along the optical axis
        up = np.array([0., 0., 1.])
        # straight up first; a pose at a wrist limit may only retreat by backing off along the view axis
        retreats = [("up", up), ("up_back", (up + back) / np.linalg.norm(up + back)), ("back", back)]
        q_lift = None
        for name, direction in retreats:
            if direction[2] < 0.2:               # never retreat downward toward the tray
                continue
            lifted = here.copy()
            lifted[:3, 3] += lift_m * direction
            solution = rb.solve_ik(lifted, [q_now], max_nfev=60)
            if solution is not None:
                q_lift = np.array(solution[0], float)
                break
        if q_lift is None:
            # the last scan pose can sit at a wrist limit: lift the flange position only and let the orientation relax
            # (nothing is measured on the way back, the camera may tilt)
            name, q_lift = "up_free_orientation", lift_position_only(q_now, here[:3, 3] + lift_m * up)
        if q_lift is None:
            self.log("return", "LIFT_UNREACHABLE")
            return None
        steps = []
        for start, goal, segment in ((q_now, q_lift, "lift"), (q_lift, np.asarray(q_home, float), "to_tray_scan")):
            jump = float(np.max(np.abs(goal - start)))
            if segment == "lift" and jump > 45.0 or jump > max_jump_deg:
                self.log("return", "JOINT_JUMP", segment=segment, max_joint_deg=round(jump, 1))
                return None
            world = getattr(self, "object_world", self.world_planner)   # cell + scanned object envelope
            ok, clearance, where = col.path_clearance(world, self.geometry, start, goal, orb.SCAN_WIDTH_M,
                                                      self.cal.T_flange_cam_cal, margin_m=self.planner.margin)
            if not ok:
                self.log("return", "PATH_COLLISION", segment=segment, where=where, clearance_mm=round(clearance * 1000, 1))
                return None
            steps.append((goal, max(0.6, jump / joint_speed_deg_s)))
        self.log("return", "LIFT_THEN_DIRECT", lift_mm=round(lift_m * 1000), direction=name)
        return steps

    # --------------------------------------------------------------------------- stage 1: overview
    def overview_view(self):
        center = np.array([*self.workcell.tray_center[:2], self.workcell.tray_top_z])
        base_az = np.degrees(np.arctan2(-center[1], -center[0]))
        view = self.planner.solve_view(center, orb.ViewSpec(base_az, 30., 0.50), target_radius_m=0.10)
        return view, base_az

    def overview(self):
        view, base_az = self.overview_view()
        if view is None or not view.ok:
            self.log("overview", "UNREACHABLE", reason=getattr(view, "reason", "none"))
            return None, None
        self.q_current = view.q_deg
        record = self.capture(view.q_deg, self.recorded_q(view.q_deg, 0 * view.q_deg), "overview", 0.0, base_az, 30.,
                              "tray overview for detection")
        polygon = np.array([[*self.workcell.tray_xy_min], [self.workcell.tray_xy_max[0], self.workcell.tray_xy_min[1]],
                            [*self.workcell.tray_xy_max], [self.workcell.tray_xy_min[0], self.workcell.tray_xy_max[1]]])
        # shrink by 6 mm: the taught region is the tray floor inside the rim
        polygon = polygon.mean(axis=0) + (polygon - polygon.mean(axis=0)) * 0.94
        detection = pc.find_candidates(record.depth_mm, self.cal.camera_cal, record.T_est, polygon, self.workcell.tray_top_z,
                                       detector=self.detector, seed=self.cfg["seed"])
        self.tray_polygon = polygon
        self.log("detect", detection.status, candidates=[c.summary() for c in detection.candidates],
                 tray_valid_ratio=round(detection.tray_valid_ratio, 3), floor_rms_mm=round(detection.floor_rms_m * 1000, 2))
        return detection, base_az

    # --------------------------------------------------------------------------- stage 2: orbit
    def orbit(self, candidate, detection, base_az):
        cfg = self.cfg
        normal, d = detection.floor_plane
        floor_z_at = lambda xy: -(normal[0] * xy[0] + normal[1] * xy[1] + d) / normal[2]
        center_xy = candidate.centroid[:2]
        floor_z = floor_z_at(center_xy)
        height = candidate.height_m
        center = np.array([*center_xy, floor_z + 0.5 * height])
        self.target_center, self.floor_plane, self.object_height = center, detection.floor_plane, height
        radius = float(np.max(candidate.extent_m[:2]) / 2. + 0.02)
        self.target_radius = radius
        base_az = orb.base_facing_azimuth(center)
        views, rejected = self.planner.plan_arc(center, base_az, cfg["tilt_deg"], cfg["distance_m"],
                                                step_deg=cfg["arc_step_deg"], half_span_deg=cfg["arc_half_span_deg"],
                                                seed_q=self.q_current)
        self.arc_views, self.arc_rejected = views, rejected
        self.log("orbit_plan", "OK" if len(views) >= 3 else "ARC_UNREACHABLE", n_views=len(views),
                 azimuth_range_deg=[round(views[0].spec.azimuth_deg, 1), round(views[-1].spec.azimuth_deg, 1)] if views else None,
                 rolls_deg=sorted({round(v.roll_deg, 1) for v in views}),
                 rejected=[{"azimuth_deg": round(r.spec.azimuth_deg, 1), "reason": r.reason} for r in rejected if r is not None],
                 tcp_radius_mm=[round(v.tcp_radius_m * 1000, 1) for v in views[:1]],
                 flange_radius_mm=[round(v.flange_radius_m * 1000, 1) for v in views[:1]])
        if len(views) < 3:
            return False
        # traverse from the end nearest the current joints; samples are joint-linear between checked waypoints
        if np.max(np.abs(views[0].q_deg - self.q_current)) > np.max(np.abs(views[-1].q_deg - self.q_current)):
            views = views[::-1]
        samples = self.planner.path_samples(views, per_segment=cfg["frames_per_segment"])
        # move to start (checked): joint-linear approach from the overview pose
        ok, clearance, where = col.path_clearance(self.world_planner, self.geometry, self.q_current, samples[0][0],
                                                  orb.SCAN_WIDTH_M, self.cal.T_flange_cam_cal, margin_m=self.planner.margin)
        self.log("approach_to_arc", "OK" if ok else "PATH_COLLISION", clearance_mm=round(clearance * 1000, 1), where=where)
        if not ok:
            return False
        self.build_fusion(candidate)
        self.fuse_keyframe(self.frames[0])
        qs = np.array([q for q, _ in samples])
        tcp_path = np.array([rb.flange_pose(q)[:3, 3] for q in qs])
        seg = np.linalg.norm(np.diff(tcp_path, axis=0), axis=1)
        t = np.concatenate(([0.], np.cumsum(seg / cfg["camera_speed_mps"])))
        dq_dt = np.gradient(qs, t, axis=0) if len(t) > 2 else np.zeros_like(qs)
        self.arc_duration_s = float(t[-1])
        for i, (q, az) in enumerate(samples):
            record = self.capture(q, self.recorded_q(q, dq_dt[i]), "orbit", float(t[i]), az, cfg["tilt_deg"],
                                  "continuous traversal sample", travel_s=float(t[i] - t[i-1]) if i else None)
            self.fuse_keyframe(record)
        self.q_current = qs[-1]
        self.log("orbit_capture", "OK", frames=len(samples), duration_s=round(self.arc_duration_s, 2),
                 camera_speed_mm_s=round(cfg["camera_speed_mps"] * 1000, 1), latency_ms=self.cal.latency_s * 1000,
                 flange_path_mm=round(float(seg.sum() * 1000), 1))
        return True

    # --------------------------------------------------------------------------- stage 3: fusion + coverage
    def build_fusion(self, candidate):
        cfg = self.cfg
        cam = self.cal.camera_cal
        r = self.target_radius + 0.01
        self.tsdf = fu.TsdfFusion(cam, self.target_center, r + 0.015, self.floor_plane, voxel_m=cfg["tsdf_voxel_m"],
                                trunc_m=3. * cfg["tsdf_voxel_m"])
        extent = candidate.extent_m
        top = candidate.height_m
        lo = np.array([self.target_center[0] - extent[0] / 2 - 0.008, self.target_center[1] - extent[1] / 2 - 0.008, 0])
        hi = np.array([self.target_center[0] + extent[0] / 2 + 0.008, self.target_center[1] + extent[1] / 2 + 0.008, 0])
        # z bounds from the plane: grid spans floor .. top + margin around the candidate (plane is near-horizontal)
        floor_z = float(self.target_center[2] - 0.5 * self.object_height)
        lo[2], hi[2] = floor_z - 0.002, floor_z + top + 0.010
        self.coverage = fu.CoverageGrid(lo, hi, self.floor_plane, voxel_m=cfg["coverage_voxel_m"])
        self.used = []

    def roi_valid_ratio(self, record):
        cam = self.cal.camera_cal
        u, v, z = rn.project(self.target_center[None], cam, record.T_est)
        if z[0] <= 0:
            return 0.0
        rad = max(4, int(cam.fx * self.target_radius / z[0]))
        u0, v0 = int(u[0]), int(v[0])
        if not (0 <= u0 < cam.width and 0 <= v0 < cam.height):
            return 0.0
        patch = record.depth_mm[max(0, v0 - rad):v0 + rad, max(0, u0 - rad):u0 + rad]
        return float((patch > 0).mean()) if patch.size else 0.0

    def fuse_keyframe(self, record):
        """Integrate a frame if it has usable depth and adds a new viewpoint."""
        cfg = self.cfg
        ratio = self.roi_valid_ratio(record)
        if ratio < cfg["min_roi_valid_ratio"]:
            record.note += f" | skipped: roi valid {ratio:.2f}"
            return
        if self.used:
            last = self.frames[self.used[-1]]
            moved = np.linalg.norm(record.T_est[:3, 3] - last.T_est[:3, 3])
            turned = abs(record.azimuth_deg - last.azimuth_deg)
            if moved < cfg["keyframe_min_move_m"] and turned < cfg["keyframe_min_azimuth_deg"]:
                record.note += " | skipped: redundant viewpoint"
                return
        self.integrate(record)

    def integrate(self, record):
        self.tsdf.integrate(record.depth_mm, record.T_est)
        self.coverage.integrate(record.depth_mm, self.cal.camera_cal, record.T_est)
        record.used_for_fusion = True
        self.used.append(record.index)
        if self.on_progress is not None:
            self.progress(record.kind, self.tsdf.object_cloud()[0], self.tsdf.object_mesh(smooth_iterations=DISPLAY_SMOOTHING),
                          self.tsdf.filled_mesh(smooth_iterations=DISPLAY_SMOOTHING))
