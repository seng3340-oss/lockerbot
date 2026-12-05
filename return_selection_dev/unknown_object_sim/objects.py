"""Seeded generator of small irregular grippable objects, plus registered fixture items for the mock detector.

Objects are closed triangle meshes in an object frame (+Z up, resting on a flat bottom at Z=0, XY centred on the
bottom-footprint centroid). The generator output is *ground truth*: the perception/fusion/grasp pipeline never reads
it; only the renderer (to synthesise depth), the physics-side world audit and the evaluation do.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import open3d as o3d
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from . import geometry as geo

KINDS = ("pebble", "two_lobe", "mushroom", "oversize",
         "bolt", "battery", "tape_roll", "cup", "mouse", "glasses_case", "marker_pen")
# Everyday objects a person could leave on the tray (all fit the RG2 opening). ``oversize`` is a negative test only.
EVERYDAY_KINDS = ("bolt", "battery", "tape_roll", "cup", "mouse", "glasses_case", "marker_pen", "mushroom")
# Registered items of drawer_storage_config.json (width x depth x height, mm) used as the mock detector's classes.
REGISTERED = {
    "car_key": (0.040, 0.083, 0.017),
    "candy_can": (0.040, 0.076, 0.020),
    "lip_balm": (0.018, 0.075, 0.018),
    "ear_phone_case": (0.054, 0.054, 0.022),
}


@dataclass
class TruthObject:
    name: str
    kind: str
    seed: int
    mesh: o3d.geometry.TriangleMesh  # object frame
    registered_class: str | None = None  # set only for the mock-detector fixtures
    meta: dict = field(default_factory=dict)

    def placed_mesh(self, x, y, z, yaw):
        transform = geo.make_transform(Rotation.from_euler("z", yaw).as_matrix(), (x, y, z))
        return geo.transform_mesh(self.mesh, transform)

    def hull_vertices(self):
        return np.asarray(self.mesh.vertices)


def _hull_mesh(points):
    hull = ConvexHull(points)
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(points)
    triangles = hull.simplices.copy()
    centroid = points.mean(axis=0)
    for i, tri in enumerate(triangles):  # orient outward
        a, b, c = points[tri]
        if np.dot(np.cross(b - a, c - a), a - centroid) < 0:
            triangles[i] = tri[[0, 2, 1]]
    mesh.triangles = o3d.utility.Vector3iVector(triangles)
    mesh.remove_unreferenced_vertices()
    return mesh


def _pebble(rng, length, width, height, flat_bottom=True, squareness=4.0):
    """Irregular rounded block: hull of a jittered superellipsoid (flat-ish sides) with a flat bottom at z=0."""
    count = 220
    u = rng.uniform(-np.pi / 2, np.pi / 2, count)
    v = rng.uniform(-np.pi, np.pi, count)
    e = 2.0 / squareness
    spow = lambda x: np.sign(x) * np.abs(x) ** e
    unit = np.column_stack((spow(np.cos(u)) * spow(np.cos(v)), spow(np.cos(u)) * spow(np.sin(v)), spow(np.sin(u))))
    unit *= 1.0 + rng.uniform(-0.07, 0.07, size=(count, 1))
    # irregularity: a gentle shear/taper so no two faces are parallel
    unit[:, 0] *= 1.0 + 0.10 * unit[:, 2] + 0.06 * unit[:, 1]
    unit[:, 1] *= 1.0 - 0.08 * unit[:, 2]
    points = unit * np.array([length / 2., width / 2., height / 2.])
    points[:, 2] += height / 2.
    if flat_bottom:
        points[:, 2] = np.maximum(points[:, 2], 0.0)
    return points


def _recentre(mesh):
    vertices = np.asarray(mesh.vertices)
    bottom = vertices[vertices[:, 2] < 1e-6]
    shift = np.array([bottom[:, 0].mean(), bottom[:, 1].mean(), 0.]) if len(bottom) else np.zeros(3)
    mesh.translate(-shift)
    return mesh


def _rounded_disc(rng, radius_x, radius_y, z0, z1):
    angles = np.linspace(0, 2 * np.pi, 28, endpoint=False)
    wobble = 1 + rng.uniform(-0.06, 0.06, size=angles.shape)
    ring = np.column_stack((radius_x * wobble * np.cos(angles), radius_y * wobble * np.sin(angles)))
    top = np.column_stack((ring * 0.93, np.full(len(angles), z1)))
    low = np.column_stack((ring, np.full(len(angles), z0 + 0.002)))
    return np.vstack((np.column_stack((ring, np.full(len(angles), z0))), low, top))


def _cylinder_points(radius, z0, z1, sides=28, radius_top=None):
    angles = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    top = radius if radius_top is None else radius_top
    return np.vstack([np.column_stack((r * np.cos(angles), r * np.sin(angles), np.full(sides, z)))
                      for r, z in ((radius, z0), (top, z1))])


def _lay_down(points, yaw=0.0):
    """Rotate parts built along +Z so their axis is horizontal (+X), resting on z=0."""
    rotation = Rotation.from_euler("zy", [yaw, 90.0], degrees=True)
    return rotation.apply(points)


def _rest_on_floor(mesh):
    mesh.translate((0., 0., -mesh.get_min_bound()[2]))
    return mesh


def _ring_segments(rng, r_in, r_out, height, segments=20):
    """Closed annulus (tape roll) as overlapping convex wedges: keeps the central hole open."""
    parts = []
    step = 2 * np.pi / segments
    for i in range(segments):
        a0, a1 = i * step - 0.02, (i + 1) * step + 0.02
        pts = []
        for a in (a0, a1):
            for r in (r_in, r_out):
                for z in (0., height):
                    pts.append((r * np.cos(a), r * np.sin(a), z))
        parts.append(_hull_mesh(np.asarray(pts)))
    return geo.merge_meshes(parts)


def _everyday(kind, rng):
    if kind == "bolt":  # hex bolt lying on its side: head overhangs the shank
        head_r, head_h = rng.uniform(0.0085, 0.011), rng.uniform(0.006, 0.008)
        shank_r, shank_l = rng.uniform(0.004, 0.005), rng.uniform(0.030, 0.045)
        head = _lay_down(_cylinder_points(head_r, 0., head_h, sides=6))
        shank = _lay_down(_cylinder_points(shank_r, head_h - 0.001, head_h + shank_l, sides=20))
        mesh = geo.merge_meshes([_hull_mesh(head), _hull_mesh(shank)])
        return _rest_on_floor(mesh)
    if kind == "battery":  # AA/C cell lying down, with the + nub
        r, length = rng.uniform(0.007, 0.0125), rng.uniform(0.048, 0.060)
        body = _lay_down(_cylinder_points(r, 0., length))
        nub = _lay_down(_cylinder_points(r * 0.35, length - 0.001, length + 0.0015, sides=14))
        return _rest_on_floor(geo.merge_meshes([_hull_mesh(body), _hull_mesh(nub)]))
    if kind == "tape_roll":
        r_out = rng.uniform(0.026, 0.034)
        return _ring_segments(rng, r_out - rng.uniform(0.008, 0.013), r_out, rng.uniform(0.012, 0.019))
    if kind == "cup":  # small paper/espresso cup, slightly tapered, with a handle
        r0, h = rng.uniform(0.022, 0.027), rng.uniform(0.045, 0.060)
        body = _hull_mesh(_cylinder_points(r0, 0., h, radius_top=r0 * rng.uniform(1.08, 1.18)))
        parts = [body]
        loop_r = h * 0.28
        for a in np.linspace(-np.pi / 2, np.pi / 2, 9):
            cx = r0 * 1.05 + loop_r * np.cos(a) * 0.8
            cz = h * 0.5 + loop_r * np.sin(a)
            parts.append(geo.box_mesh((0.006, 0.006, 0.008), center=(cx, 0., cz)))
        return geo.merge_meshes(parts)
    if kind == "mouse":
        return _hull_mesh(_pebble(rng, rng.uniform(0.095, 0.110), rng.uniform(0.055, 0.065), rng.uniform(0.032, 0.040),
                                  squareness=2.6))
    if kind == "glasses_case":
        return _hull_mesh(_pebble(rng, rng.uniform(0.140, 0.155), rng.uniform(0.050, 0.060), rng.uniform(0.032, 0.040),
                                  squareness=3.2))
    if kind == "marker_pen":  # pen lying down with a wider cap and a clip
        r, length = rng.uniform(0.0065, 0.0085), rng.uniform(0.110, 0.130)
        barrel = _lay_down(_cylinder_points(r, 0., length * 0.7))
        cap = _lay_down(_cylinder_points(r * 1.15, length * 0.69, length))
        cap_mesh = _hull_mesh(cap)
        lo, hi = cap_mesh.get_min_bound(), cap_mesh.get_max_bound()
        clip = geo.box_mesh((0.7 * (hi[0] - lo[0]), 0.003, 0.003),
                            center=((lo[0] + hi[0]) / 2., 0., hi[2] + 0.0012))
        return _rest_on_floor(geo.merge_meshes([_hull_mesh(barrel), cap_mesh, clip]))
    raise ValueError(kind)


def generate_object(kind, seed, name=None):
    """One object of ``kind`` ('pebble' | 'two_lobe' | 'mushroom' | 'oversize') from ``seed`` (deterministic)."""
    rng = np.random.default_rng(seed)
    meta = {"kind": kind, "seed": int(seed)}
    if kind == "pebble":
        points = _pebble(rng, rng.uniform(0.040, 0.058), rng.uniform(0.028, 0.040), rng.uniform(0.022, 0.032))
        mesh = _hull_mesh(points)
    elif kind == "two_lobe":
        a = _pebble(rng, rng.uniform(0.030, 0.038), rng.uniform(0.026, 0.032), rng.uniform(0.024, 0.030))
        b = _pebble(rng, rng.uniform(0.026, 0.034), rng.uniform(0.024, 0.030), rng.uniform(0.018, 0.026))
        b[:, 0] += rng.uniform(0.026, 0.032)
        b[:, 1] += rng.uniform(-0.006, 0.006)
        mesh = geo.merge_meshes([_hull_mesh(a), _hull_mesh(b)])  # overlapping closed lobes
    elif kind == "mushroom":
        stem_r = rng.uniform(0.0085, 0.0105)
        stem_h = rng.uniform(0.020, 0.024)
        cap_h = rng.uniform(0.009, 0.012)
        cap_rx, cap_ry = rng.uniform(0.022, 0.026), rng.uniform(0.020, 0.024)
        angles = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        stem = np.vstack([np.column_stack((stem_r * np.cos(angles), stem_r * np.sin(angles), np.full(24, z)))
                          for z in (0.0, stem_h + 0.001)])
        cap = _rounded_disc(rng, cap_rx, cap_ry, stem_h, stem_h + cap_h)
        mesh = geo.merge_meshes([_hull_mesh(stem), _hull_mesh(cap)])
        meta.update(stem_radius_m=float(stem_r), stem_height_m=float(stem_h), cap_height_m=float(cap_h),
                    overhang_m=float(min(cap_rx, cap_ry) - stem_r))
    elif kind == "oversize":
        points = _pebble(rng, rng.uniform(0.125, 0.140), rng.uniform(0.120, 0.135), rng.uniform(0.035, 0.045))
        mesh = _hull_mesh(points)
    elif kind in KINDS:
        mesh = _everyday(kind, rng)
    else:
        raise ValueError(f"unknown object kind {kind!r}")
    mesh = _recentre(mesh)
    mesh.compute_triangle_normals()
    lo, hi = mesh.get_min_bound(), mesh.get_max_bound()
    meta["bbox_m"] = [float(v) for v in hi - lo]
    return TruthObject(name or f"{kind}_{seed}", kind, int(seed), mesh, None, meta)


def registered_item(label, seed=0):
    """A box for a registered class (mock detector fixture)."""
    width, depth, height = REGISTERED[label]
    mesh = geo.box_mesh((width, depth, height), center=(0., 0., height / 2.))
    mesh.compute_triangle_normals()
    return TruthObject(f"{label}_{seed}", "registered", seed, mesh, label, {"bbox_m": [width, depth, height]})


def surface_points(mesh, count=4000, seed=0):
    return geo.sample_surface(mesh, count, seed)
