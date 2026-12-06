"""M0609 + RG2 + RealSense bracket model: forward/inverse kinematics, camera mount and sampled collision geometry.

Reuses the tracked nominal M0609 chain from ``scripts/lab_arm_clearance.py`` (the same chain whose FK reproduces the
recorded ``grip`` TCP of home_v3.json to ~0.05 mm) and the tracked meshes of ``ws_dsr`` (Doosan collision DAEs, OnRobot
RG2 STLs, ``mount_bracket.stl``). Frames follow the controller convention verified against the recorded poses:
**flange = the raw URDF ``link_6`` frame**, ``grip`` TCP = tracked ``TCP_FROM_TOOL0_MM`` (about 250 mm along the tool axis), camera pose = flange @ the stored
hand-eye ``T_flange_color_optical``.

Not modelled / approximated (printed in every run report): motor/cable geometry, the D435i body is a box, RG2 finger
pads are the collision STL of the inner finger (no rubber deformation), controller joint dynamics.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from . import geometry as geo

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import lab_arm_clearance as _arm  # noqa: E402  (tracked FK chain; reused, not copied)

DESCRIPTION = ROOT / "ws_dsr/src/doosan-robot2/dsr_description2/meshes/m0609_collision"
RG2_MESHES = ROOT / "ws_dsr/src/onrobot-ros2/onrobot_rg_description/meshes/rg2/collision"
BRACKET_STL = ROOT / "ws_dsr/src/rg2/m0609_rg2_bringup/meshes/mount_bracket.stl"
HAND_EYE_JSON = ROOT / "return_selection_dev/cv_realsense_test/camera_robot_geometry.json"

TCP_FROM_TOOL0_M = np.array(_arm.TCP_FROM_TOOL0_MM) / 1000.  # tracked grip TCP, measured against home_v3.json (nominal 250 mm)
# URDF joint limits are +-360 deg (J3 +-150) in the repo; these are the stricter values used to accept IK solutions.
JOINT_LIMITS_DEG = np.array([[-360., 360.], [-95., 95.], [-135., 135.], [-360., 360.], [-135., 135.], [-360., 360.]])
HOME_SEEDS_DEG = (
    (1.26, 24.57, 133.11, 2.07, -87.15, 88.52),   # home_v3.json (recorded, with its grip TCP)
    (-50.75, 5.41, 75.59, -2.23, 97.93, -48.84),  # recorded drawer program, safe point
    (0., 30., 90., 0., 60., 0.),
    (30., 20., 100., 0., 60., 0.),
    (-30., 20., 100., 0., 60., 0.),
)
LINK_MESHES = {  # link index -> collision DAEs (m0609.urdf; link 0 is fixed to BASE)
    0: ("MF0609_0_0",), 1: ("MF0609_1_0",), 2: ("MF0609_2_0", "MF0609_2_1", "MF0609_2_2"), 3: ("MF0609_3_0",),
    4: ("MF0609_4_0", "MF0609_4_1"), 5: ("MF0609_5_0",), 6: ("MF0609_6_0",),
}
_TOOL0 = geo.make_transform(Rotation.from_euler("xyz", [3.1415926535, -1.570796327, 0.]).as_matrix())
_RG2_BASE = geo.make_transform(Rotation.from_euler("xyz", [1.5708, 0., 1.5708]).as_matrix(), (0.004, 0., 0.))
_BRACKET = geo.make_transform(Rotation.from_euler("xyz", [0., -1.5708, 1.5708]).as_matrix(), (-0.002, 0., -0.01))


def _rpy(r, p, y):
    return Rotation.from_euler("xyz", [r, p, y]).as_matrix()


def load_hand_eye(path=HAND_EYE_JSON):
    data = json.loads(Path(path).read_text())
    if not data.get("calibration_confirmed"):
        raise RuntimeError("카메라 보정값이 확인된 상태가 아닙니다.")
    return np.array(data["T_flange_color_optical"], float)  # translation already in metres


# Fixed joint-origin transforms of the chain, built once (the per-call Rotation.from_euler dominated IK time).
_FIXED = [geo.make_transform(_rpy(*rpy), xyz) for xyz, rpy in _arm._CHAIN]
# Exact upper bound of the flange distance from the shoulder point on the J1 axis (triangle inequality over the
# chain: link_2 sits 6.2 mm off the axis, then 411 + 368 + 121 mm). Poses farther away have no IK solution.
SHOULDER_M = np.array(_arm._CHAIN[0][0], float)
REACH_MAX_M = float(sum(np.linalg.norm(xyz) for xyz, _ in _arm._CHAIN[1:]))


def link_frames(q_deg):
    """BASE-frame 4x4 transforms of link_0..link_6 (metres). link_6 is the flange."""
    pose = np.eye(4)
    frames = [pose]
    angles = np.radians(np.asarray(q_deg, float))
    for fixed, angle in zip(_FIXED, angles):
        c, s = np.cos(angle), np.sin(angle)
        joint = np.array([[c, -s, 0., 0.], [s, c, 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
        pose = pose @ fixed @ joint
        frames.append(pose)
    return frames


def maybe_reachable(target_flange):
    """Cheap necessary condition for IK (never rejects a reachable pose)."""
    return float(np.linalg.norm(np.asarray(target_flange)[:3, 3] - SHOULDER_M)) <= REACH_MAX_M


def flange_pose(q_deg):
    return link_frames(q_deg)[-1]


def tcp_pose(q_deg):
    return flange_pose(q_deg) @ _TOOL0 @ geo.make_transform(None, TCP_FROM_TOOL0_M)


def rg2_base_pose(flange):
    return flange @ _TOOL0 @ _RG2_BASE


def within_limits(q_deg, margin=0.5):
    q = np.asarray(q_deg, float)
    return bool(np.all(q >= JOINT_LIMITS_DEG[:, 0] + margin) and np.all(q <= JOINT_LIMITS_DEG[:, 1] - margin))


def solve_ik(target_flange, seeds=None, *, tol_mm=0.3, tol_deg=0.1, max_nfev=60):
    """Damped least-squares IK for the flange pose. Returns (q_deg, error_mm, error_deg) or None.

    Seeds are tried in order until a pose meets the tolerance and joint limits. Pass the previous solution first
    to favor continuity.
    """
    target = np.asarray(target_flange, float)
    seeds = [np.asarray(s, float) for s in (seeds if seeds is not None else HOME_SEEDS_DEG)]
    lower, upper = JOINT_LIMITS_DEG[:, 0] + 0.2, JOINT_LIMITS_DEG[:, 1] - 0.2

    if not maybe_reachable(target):
        return None

    def residual(q):
        pose = flange_pose(q)
        dr = Rotation.from_matrix(pose[:3, :3].T @ target[:3, :3]).as_rotvec()
        return np.concatenate((pose[:3, 3] - target[:3, 3], 0.15 * dr))

    def jacobian(q_rad):
        """Geometric Jacobian of the revolute chain (all joints turn about their local z): position rows
        z_i x (p - o_i); orientation rows -R^T z_i, the derivative of the flange-frame rotation error (exact at the
        solution, where the convergence tolerance is checked)."""
        frames = link_frames(np.degrees(q_rad))
        p = frames[-1][:3, 3]
        R = frames[-1][:3, :3]
        J = np.zeros((6, 6))
        for i in range(6):
            z, o = frames[i + 1][:3, 2], frames[i + 1][:3, 3]
            J[:3, i] = np.cross(z, p - o)
            J[3:, i] = -0.15 * (R.T @ z)
        return J

    for seed in seeds:
        start = np.clip(seed, lower + 1e-6, upper - 1e-6)
        result = least_squares(lambda q_rad: residual(np.degrees(q_rad)), np.radians(start), jac=jacobian,
                               bounds=(np.radians(lower), np.radians(upper)), max_nfev=max_nfev, xtol=1e-10, ftol=1e-10)
        q = np.degrees(result.x)
        pose = flange_pose(q)
        err_mm = float(np.linalg.norm(pose[:3, 3] - target[:3, 3]) * 1000.)
        err_deg = float(np.degrees(geo.rotation_angle(pose[:3, :3], target[:3, :3])))
        if err_mm <= tol_mm and err_deg <= tol_deg:
            return q, err_mm, err_deg
    return None


class RobotGeometry:
    """Sampled collision surfaces (link frame) of the arm, bracket, camera box and RG2."""

    def __init__(self, points_per_link=900, seed=3):
        self.links = {}
        rng = np.random.default_rng(seed)
        for index, names in LINK_MESHES.items():
            meshes = [geo.read_mesh(DESCRIPTION / f"{name}.dae", 0.001) for name in names]
            self.links[index] = geo.sample_surface(geo.merge_meshes(meshes), points_per_link, int(rng.integers(1 << 30)))
        # tool side: bracket (tool0 frame) and RG2 parts (RG2 base frame)
        self.bracket = geo.read_mesh(BRACKET_STL, 0.001)
        self.bracket_points = geo.sample_surface(self.bracket, 500, 11)
        self.rg2_meshes = {name: geo.read_mesh(RG2_MESHES / f"{name}.stl") for name in
                           ("base_link", "outer_knuckle", "inner_knuckle", "inner_finger")}
        self.rg2_points = {name: geo.sample_surface(mesh, 300 if name != "base_link" else 700, 21 + i)
                           for i, (name, mesh) in enumerate(self.rg2_meshes.items())}

    def robot_points(self, q_deg, width_m=0.08, camera_T_flange=None, include_arm=True):
        """Named BASE-frame surface samples for one configuration."""
        frames = link_frames(q_deg)
        out = {}
        if include_arm:
            for index, points in self.links.items():
                out[f"link_{index}"] = geo.apply(frames[index], points)
        flange = frames[-1]
        out["bracket"] = geo.apply(flange @ _TOOL0 @ _BRACKET, self.bracket_points)
        for name, transform in rg2_part_transforms(width_m).items():
            part = name.split(":")[1]
            out["rg2:" + name] = geo.apply(rg2_base_pose(flange) @ transform, self.rg2_points[part])
        if camera_T_flange is not None:
            out["camera"] = geo.apply(flange @ camera_T_flange, camera_body_points())
        return out


    def tool_meshes(self, q_deg, width_m=0.06, with_arm=False):
        """BASE-frame meshes of bracket + RG2 (+ optional wrist link) for rendering occlusion."""
        frames = link_frames(q_deg)
        flange = frames[-1]
        meshes = {"bracket": geo.transform_mesh(self.bracket, flange @ _TOOL0 @ _BRACKET)}
        for name, transform in rg2_part_transforms(width_m).items():
            part = name.split(":")[1]
            meshes["rg2:" + name] = geo.transform_mesh(self.rg2_meshes[part], rg2_base_pose(flange) @ transform)
        return meshes


def camera_body_points():
    """D435i body (90 x 25 x 25 mm box, optical-frame axes) sampled on its surface; approximation."""
    # In the colour-optical frame the 90 mm axis is x (right), 25 mm height is y, depth z (behind the lens).
    box = geo.box_mesh((0.090, 0.025, 0.025), center=(0.0, 0.0, -0.0125))
    return geo.sample_surface(box, 300, 5)


# --------------------------------------------------------------------------------------------- RG2 jaws
_FINGER_Y, _FINGER_Z = 0.017178, 0.125797
_INNER_FINGER_OFFSET = np.array([0., -(0.056770 - 0.017178), 0.163974 - 0.125797])
_INNER_KNUCKLE_Y, _INNER_KNUCKLE_Z = 0.007678, 0.1422970


def _rx(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _finger_transforms(theta):
    """RG2-base-frame transforms (outer knuckle, inner finger, inner knuckle) per side, from the URDF joints."""
    out = {}
    for side, reflect in (("left", 1.0), ("right", -1.0)):
        yaw = Rotation.from_euler("z", 0. if side == "left" else np.pi).as_matrix()
        outer_rotation = _rx(-theta) if side == "left" else yaw @ _rx(-theta)
        outer = geo.make_transform(outer_rotation, (0., -reflect * _FINGER_Y, _FINGER_Z))
        out[f"{side}:outer_knuckle"] = outer
        out[f"{side}:inner_finger"] = outer @ geo.make_transform(_rx(theta), _INNER_FINGER_OFFSET)
        knuckle_yaw = Rotation.from_euler("z", 0. if side == "left" else -np.pi).as_matrix()
        out[f"{side}:inner_knuckle"] = geo.make_transform(
            knuckle_yaw @ _rx(-theta), (0., reflect * -_INNER_KNUCKLE_Y, _INNER_KNUCKLE_Z))
    return out


def rg2_part_transforms(width_m):
    """RG2-base-frame transforms of the moving parts for a pad opening of ``width_m`` (mimic joints per URDF)."""
    parts = _finger_transforms(finger_angle_for_width(width_m))
    parts["base:base_link"] = np.eye(4)
    return parts


_WIDTH_TABLE = None


def _build_width_table():
    """Pad inner-face separation (m) for a grid of finger angles, from the inner_finger collision STL tips."""
    global _WIDTH_TABLE
    vertices = np.asarray(geo.read_mesh(RG2_MESHES / "inner_finger.stl").vertices)
    rows = []
    for theta in np.linspace(-0.5585, 0.7854, 120):
        parts = _finger_transforms(theta)
        pl = geo.apply(parts["left:inner_finger"], vertices)
        pr = geo.apply(parts["right:inner_finger"], vertices)
        tip = max(pl[:, 2].max(), pr[:, 2].max())
        left_face = pl[pl[:, 2] > tip - 0.012][:, 1].max()
        right_face = pr[pr[:, 2] > tip - 0.012][:, 1].min()
        rows.append((theta, right_face - left_face))
    _WIDTH_TABLE = np.array(rows)
    return _WIDTH_TABLE


def finger_angle_for_width(width_m):
    table = _WIDTH_TABLE if _WIDTH_TABLE is not None else _build_width_table()
    order = np.argsort(table[:, 1])
    return float(np.interp(width_m, table[order, 1], table[order, 0]))


def finger_width_range():
    table = _WIDTH_TABLE if _WIDTH_TABLE is not None else _build_width_table()
    return float(table[:, 1].min()), float(table[:, 1].max())


# ---------------------------------------------------------------------------------------------- camera
class CameraModel:
    """D435i colour-aligned depth camera: nominal pinhole intrinsics and the stored hand-eye transform."""

    def __init__(self, width=848, height=480, fx=617.0, fy=617.0, cx=423.5, cy=239.5, min_depth=0.20, max_depth=1.20):
        self.width, self.height = width, height
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.min_depth, self.max_depth = min_depth, max_depth

    def scaled(self, factor):
        return CameraModel(int(self.width * factor), int(self.height * factor), self.fx * factor, self.fy * factor,
                           self.cx * factor, self.cy * factor, self.min_depth, self.max_depth)

    def matrix(self):
        return np.array([[self.fx, 0., self.cx], [0., self.fy, self.cy], [0., 0., 1.]])

    def to_dict(self):
        return dict(width=self.width, height=self.height, fx=self.fx, fy=self.fy, cx=self.cx, cy=self.cy,
                    min_depth_m=self.min_depth, max_depth_m=self.max_depth)
