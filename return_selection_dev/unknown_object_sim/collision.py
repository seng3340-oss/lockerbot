"""Environment clearance for robot configurations: sampled robot surface points vs. mesh signed distance (Open3D).

This is *geometric* clearance of the full arm + bracket + RG2 + camera box against the cell meshes. It is not contact
physics and not an exact mesh-mesh test: robot surfaces are represented by ~9 000 area-weighted surface samples
(spacing about 6-10 mm), so a ``margin`` larger than that spacing is required for a trustworthy pass.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from . import robot as rb

BASE_MOUNTED = ("link_0", "link_1")  # touch the table by construction
SELF_COLLISION_PAIRS = (
    (("link_0", "link_1"), ("link_3", "link_4", "link_5", "link_6", "bracket", "camera")),
    (("link_2",), ("link_4", "link_5", "link_6", "bracket", "camera")),
    (("link_3",), ("link_5", "link_6", "bracket", "camera")),
)


def box_signed_distance(points, center, size):
    """Exact signed distance (positive outside) of points to an axis-aligned box."""
    q = np.abs(np.asarray(points, float) - np.asarray(center, float)) - np.asarray(size, float) / 2.
    outside = np.linalg.norm(np.maximum(q, 0.), axis=1)
    inside = np.minimum(q.max(axis=1), 0.)
    return outside + inside


class MeshWorld:
    """Union of obstacles: the signed distance is the MINIMUM over the components.

    Axis-aligned boxes (the cell fixture) use the exact analytic signed distance. Every mesh gets its own Open3D
    scene, because one scene holding overlapping closed meshes decides inside/outside by intersection parity and could
    report positive clearance for a point inside two overlapping solids. ``signed=False`` (non-watertight meshes such
    as unions of overlapping hulls) falls back to unsigned proximity for that mesh, which only detects points closer
    than the margin, not deep penetration; callers use it for sampled-surface checks with a margin, never alone.
    """

    def __init__(self, meshes=None, boxes=None, signed=True):
        self.scenes, self.boxes, self.signed = [], [], signed
        for name, mesh in (meshes or {}).items():
            scene = o3d.t.geometry.RaycastingScene()
            scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
            self.scenes.append((name, scene))
        for name, (center, size) in (boxes or {}).items():
            self.boxes.append((name, np.asarray(center, float), np.asarray(size, float)))
        self.names = [n for n, _ in self.scenes] + [n for n, _, _ in self.boxes]

    def distances_by_component(self, points):
        points = np.asarray(points, float)
        tensor = o3d.core.Tensor(points.astype(np.float32))
        out = []
        for name, scene in self.scenes:
            d = scene.compute_signed_distance(tensor).numpy() if self.signed else scene.compute_distance(tensor).numpy()
            out.append((name, d))
        for name, center, size in self.boxes:
            out.append((name, box_signed_distance(points, center, size)))
        return out

    def distance(self, points):
        parts = self.distances_by_component(points)
        return np.min([d for _, d in parts], axis=0)

    def closest_name(self, points):
        parts = self.distances_by_component(points)
        stack = np.array([d for _, d in parts])
        return [parts[i][0] for i in stack.argmin(axis=0)]


def workcell_world(workcell, extra_meshes=None, drawer_open_m=(0., 0.), exclude=()):
    boxes = {n: (c, s) for n, (c, s, _) in workcell.boxes(drawer_open_m).items() if n not in exclude}
    meshes = {n: mesh for n, mesh in workcell.zone_meshes().items() if n not in exclude}
    meshes.update(extra_meshes or {})
    return MeshWorld(meshes=meshes, boxes=boxes)


def configuration_clearance(world, geometry, q_deg, width_m, camera_T_flange, *, extra_points=None, ignore=BASE_MOUNTED):
    """Return (min_clearance_m, part_name_with_min). Negative = penetration. ``extra_points`` = held object samples."""
    parts = geometry.robot_points(q_deg, width_m, camera_T_flange)
    if extra_points is not None:
        parts["held_object"] = extra_points
    names = [p for p in parts if p not in ignore]
    batch = np.vstack([parts[p] for p in names])
    distance = world.distance(batch)  # one batch per configuration
    edges = np.cumsum([0] + [len(parts[p]) for p in names])
    mins = [distance[edges[i]:edges[i + 1]].min() for i in range(len(names))]
    i = int(np.argmin(mins))
    return float(mins[i]), names[i]


def interpolate_joints(q_from, q_to, max_step_deg=2.0):
    q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
    steps = max(1, int(np.ceil(np.max(np.abs(q_to - q_from)) / max_step_deg)))
    return [q_from + (q_to - q_from) * (i / steps) for i in range(steps + 1)]


def path_clearance(world, geometry, q_from, q_to, width_m, camera_T_flange, *, margin_m, max_step_deg=2.0,
                   extra_points_fn=None, check_model_limits=True):
    """Check every interpolated joint sample. Returns (ok, min_clearance_m, where) where ``where`` = (part, fraction)."""
    samples = interpolate_joints(q_from, q_to, max_step_deg)
    worst = (np.inf, "", 0.0)
    for index, q in enumerate(samples):
        if check_model_limits and not rb.within_limits(q, margin=0.0):
            return False, -np.inf, ("joint_limit", index / max(1, len(samples) - 1))
        extra = extra_points_fn(q) if extra_points_fn else None
        clearance, part = configuration_clearance(world, geometry, q, width_m, camera_T_flange, extra_points=extra)
        if clearance < worst[0]:
            worst = (clearance, part, index / max(1, len(samples) - 1))
    return worst[0] >= margin_m, worst[0], (worst[1], worst[2])


def self_collision_clearance(geometry, q_deg, width_m, camera_T_flange):
    """Return (min_distance_m, pair_label) across non-adjacent robot links and tool parts."""
    parts = geometry.robot_points(q_deg, width_m, camera_T_flange)
    rg2_keys = tuple(name for name in parts if name.startswith("rg2:"))
    worst = (np.inf, "")
    for group_a, group_b in SELF_COLLISION_PAIRS:
        pts_a = [parts[k] for k in group_a if k in parts]
        pts_b = [parts[k] for k in (*group_b, *rg2_keys) if k in parts]
        if not pts_a or not pts_b:
            continue
        dist = float(cKDTree(np.vstack(pts_a)).query(np.vstack(pts_b))[0].min())
        if dist < worst[0]:
            worst = (dist, f"{group_a[0]}↔{group_b[0]}")
    return worst


def self_collision_free(geometry, q_from, q_to, width_m, camera_T_flange, *, margin_m=0.025, max_step_deg=4.0):
    """Check every interpolated joint sample for non-adjacent link self-collision."""
    for q in interpolate_joints(q_from, q_to, max_step_deg):
        dist, pair = self_collision_clearance(geometry, q, width_m, camera_T_flange)
        if dist < margin_m:
            return False, dist, pair
    return True, np.inf, ""
