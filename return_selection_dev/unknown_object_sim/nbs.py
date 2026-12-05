"""Next-Best-Scan planning after S. Kriegel, "Autonomous 3D Modeling of Unknown Objects for Active Scene
Exploration", PhD thesis, TU München 2015, chapter 4 (https://elib.dlr.de/97250/1/kriegel15_finalsubmission.pdf).

The thesis loop (Fig. 4.1): scan -> update mesh + probabilistic voxel space (PVS) -> scan candidates from the mesh
(Boundary Search, or Hole Rescan once coverage stagnates) -> occlusion / collision replanning -> NBS by a utility
that mixes exploration entropy and surface quality -> process control (terminate on estimated mesh coverage and
point density, switch to Hole Rescan when coverage grows < 1 %, abort after n_abort scans).

What is taken literally (equation numbers of the thesis):
* border edges = edges with one triangle (4.1); boundary walk with angle threshold alpha_t = 45 deg, penalty rho_t
  and minimum length b_min (Alg. 1, 4.3); boundary centre vertex (4.4);
* surface trend: weighted least-squares quadratic patch z = f(x, y) over the boundary region (4.5-4.11);
* viewpoint: step along the patch into the unknown area until the overlap o = l_o / l_b is reached (4.14), view
  along the inverse patch normal (4.13) at the optimal sensor distance d_s, s_x = d_b x s_z, s_y = s_x x s_z,
  s_p = p - d_s s_z (4.15-4.18); sharp-corner rule: planar region (PCA of normals, lambda2, lambda3 <= 0.09) ->
  rotate the candidate 45 deg about the boundary (4.19-4.21, Fig. 4.7);
* Hole Rescan: closed border-edge loops with h_min..h_max edges, PCA hole normal, 200 sphere samples tested for an
  occlusion-free view, the sample at 20 % of the distance range to the PCA normal is chosen (Alg. 2, 4.22-4.23);
* replanning: rotate about s_x / s_y by 0, +-10 .. +-40 deg, occlusion check first (>= 50 % of the boundary visible),
  then reachability / collision (Alg. 3, 4.29);
* utility f = (1 - w) e_v + w (modelling term), w = n_s / (n_s + n_q), n_q = 5 (4.30-4.31); e_v = entropy of the
  voxels a ray crosses until an occupied voxel, normalised by the non-free voxel count, every voxel counted once per
  candidate, every k-th ray only (4.32); incidence >= 70 deg contributes no quality (4.33);
* coverage estimate c_m = A_filled / (A_filled + A_empty), hole area by fans from the hole centre (4.35-4.37).

Where the LockerBot setup forces a deviation (each one is also logged):
* sensor: a D435 area camera, not a laser stripe profiler. A scan is one view (the thesis' NBV special case, Sec. 4.3);
  roll about the optical axis is free and is only used when the thesis orientation is not reachable;
* the thesis classifies left/right/top/bottom in the sensor frame of the *last* scan. Our first scan is a whole arc
  of keyframes, so the boundary type is classified in a surface-aligned frame (up = world up projected on the local
  tangent plane), i.e. the frame of a sensor looking straight at that surface;
* the baseline l_b of the overlap is the object's footprint on the image row, not the full FOV: a 5 cm object fills
  only a small part of the D435 FOV, the full-FOV ratio would always read "no overlap";
* PVS probabilities: the thesis uses a Bayesian MURIEL update with a laser sensor model. We have per-voxel free/hit
  counts from the coverage grid and convert them with fixed log-odds increments (OctoMap-style), which the thesis
  names as the simpler alternative (Sec. 3.3.2);
* point density d_i: the thesis uses neighbour counts of its streaming mesher. Our mesh comes from the TSDF, so the
  per-voxel density is the saturation of the Curless-Levoy fusion weight;
* quality term: the printed (4.30)/(4.33) would *lower* the utility of views that see many border edges, while the
  text says the modelling part should prefer "previously scanned voxels with poor mesh quality". We implement the
  text: need_i = lambda b_i + (1 - lambda)(1 - d_i) for incidence < 70 deg, utility adds sum(need_i) / N_v;
* the boundary-region weight (4.11) is printed as the distance to the boundary while the text says closer vertices
  weigh more; we use 1 on the boundary and 1 / (1 + d / voxel) inside, following the text;
* the object stands on the tray and cannot be seen from below (thesis assumption, Sec. 4.1): border edges on the
  floor cut are not boundaries and never count as holes.
"""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, field, replace

import numpy as np
import open3d as o3d

from . import geometry as geo
from . import render as rn

PARAMS = {
    # boundary search (Alg. 1). Our TSDF mesh edges are ~1.5 mm, objects 2-15 cm: l_B = l_e * b_min ~ 15 mm
    "alpha_t_deg": 45.0,
    "rho_t": 5,
    "b_min": 10,
    "region_fraction": 0.3,       # inward depth of the boundary region, fraction of the mesh expansion (Sec. 4.2.2)
    # viewpoint calculation (Sec. 4.3.1)
    "overlap": 0.2,               # o: 20 % of the baseline must view the previous mesh (Kriegel et al. 2011)
    "max_trend_angle_deg": 60.0,  # max angle between the boundary normal and the stepped patch normal
    "planar_eigen": 0.09,         # lambda2, lambda3 <= 0.09 -> planar region (sharp-corner rule)
    "corner_rotation_deg": 45.0,
    # Hole Rescan (Sec. 4.4)
    "h_min": 6,
    "h_max": 80,                  # Hole Rescan is for the *small* holes left in a fairly complete model
    "hole_samples": 200,
    # NBS selection (Sec. 4.5.3)
    "feature_voxel_m": 0.005,     # l_v = 5 mm (Tab. 4.3)
    "lambda": 0.7,                # quality weight (Tab. 4.3/4.4)
    "n_q": 5,
    "max_incidence_deg": 70.0,
    "ray_stride_px": 6,
    "weight_full": 3.0,           # TSDF weight treated as fully sampled (density proxy = 1)
    # process control (Sec. 4.6) -- the bottom is excluded here, so the thesis' 80 % (5 of 6 cube sides) maps to
    # an almost complete visible surface
    "coverage_target": 0.92,
    "density_target": 0.2,        # d_m (Tab. 4.3)
    "stagnation": 0.01,           # (4.38)
    "n_abort": 10,                # extra scans after the initial arc
    "replan_steps_deg": (0., 10., -10., 20., -20., 30., -30., 40., -40.),
    "max_replanned_candidates": 8,
    "max_variants_ik": 6,         # Alg. 3 variants per candidate that get an IK / collision check
    "plan_time_s": 25.0,          # reachability search budget per scan; the best candidates are tried first
    "travel_cost": 0.08,          # gamma of the Morrison-style travel penalty (utility units per viewing distance)
}


# ----------------------------------------------------------------------------------------------- mesh helpers
@dataclass
class MeshInfo:
    vertices: np.ndarray
    triangles: np.ndarray
    normals: np.ndarray
    border: np.ndarray            # (k, 2) directed border half-edges (a -> b as in their only triangle)
    neighbours: list              # vertex adjacency
    floor_vertex: np.ndarray      # vertex lies on the floor cut
    weight: np.ndarray            # TSDF weight at each vertex


def mesh_info(vertices, triangles, tsdf, floor_band_m):
    mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(triangles))
    mesh.compute_vertex_normals()
    normals = np.asarray(mesh.vertex_normals).copy()
    # Marching Cubes winding is consistent; make sure it is outward (the TSDF is positive in front of the surface,
    # so its gradient points out of the object) by a majority vote over well-observed vertices
    sdf = tsdf.sdf.reshape(tsdf.shape)
    grad = np.stack(np.gradient(sdf), axis=-1)
    gidx = np.clip(np.floor((vertices - tsdf.lo) / tsdf.voxel).astype(int), 0, np.array(tsdf.shape) - 1)
    observed = tsdf.weight.reshape(tsdf.shape)[tuple(gidx.T)] > 1.0
    if observed.any() and np.median(np.sum(normals[observed] * grad[tuple(gidx[observed].T)], axis=1)) < 0:
        normals = -normals
    half = np.vstack([triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]])
    key = np.sort(half, axis=1)
    _, inverse, counts = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    border = half[counts[inverse.ravel()] == 1]
    neighbours = [set() for _ in range(len(vertices))]
    for a, b in half:
        neighbours[a].add(b)
        neighbours[b].add(a)
    height = vertices @ tsdf.normal + tsdf.d
    floor_vertex = height < floor_band_m
    idx = np.floor((vertices - tsdf.lo) / tsdf.voxel).astype(int)
    idx = np.clip(idx, 0, np.array(tsdf.shape) - 1)
    flat = np.ravel_multi_index(idx.T, tsdf.shape)
    return MeshInfo(vertices, triangles, normals, border, neighbours, floor_vertex, tsdf.weight[flat])


def border_components(info):
    """Connected components of non-floor border edges: (list of edge index arrays)."""
    keep = ~(info.floor_vertex[info.border[:, 0]] & info.floor_vertex[info.border[:, 1]])
    edges = np.nonzero(keep)[0]
    by_vertex = defaultdict(list)
    for e in edges:
        a, b = info.border[e]
        by_vertex[a].append(e)
        by_vertex[b].append(e)
    seen, comps = set(), []
    for e in edges:
        if e in seen:
            continue
        stack, comp = [e], []
        seen.add(e)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for v in info.border[cur]:
                for other in by_vertex[v]:
                    if other not in seen:
                        seen.add(other)
                        stack.append(other)
        comps.append(np.array(comp))
    return comps, by_vertex


def fan_area(points, center):
    """(4.37): triangles from the hole centre to every consecutive vertex pair (open chains are fanned too)."""
    if len(points) < 2:
        return 0.0
    a = points - center
    b = np.roll(points, -1, axis=0) - center
    return float(0.5 * np.linalg.norm(np.cross(a, b), axis=1).sum())


def ordered_chain(info, comp, by_vertex):
    """Vertices of a border component in walk order (loops and open chains)."""
    comp_set = set(comp.tolist())
    degree = defaultdict(int)
    for e in comp:
        for v in info.border[e]:
            degree[v] += 1
    start = next((v for v, d in degree.items() if d == 1), info.border[comp[0]][0])
    order, used, current = [start], set(), start
    while True:
        nxt = None
        for e in by_vertex[current]:
            if e in comp_set and e not in used:
                used.add(e)
                a, b = info.border[e]
                nxt = b if a == current else a
                break
        if nxt is None or nxt == start:
            break
        order.append(nxt)
        current = nxt
    return np.array(order)


def coverage_estimate(info, comps, by_vertex):
    """(4.35)-(4.37) estimated mesh coverage, plus every border component with its fan area."""
    v, t = info.vertices, info.triangles
    filled = float(0.5 * np.linalg.norm(np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), axis=1).sum())
    holes = []
    for comp in comps:
        chain = ordered_chain(info, comp, by_vertex)
        pts = v[chain]
        center = pts.mean(axis=0)
        holes.append({"edges": comp, "chain": chain, "center": center, "area": fan_area(pts, center)})
    empty = sum(h["area"] for h in holes)
    coverage = filled / (filled + empty) if filled + empty > 0 else 0.0
    return coverage, filled, empty, holes


# --------------------------------------------------------------------------------------------- boundary search
def surface_frame(normal):
    """Sensor-like frame looking straight at a surface with this outward normal: (x right, y up-ish, z view)."""
    z = -normal / np.linalg.norm(normal)
    up = np.array([0., 0., 1.]) - z * z[2]
    if np.linalg.norm(up) < 1e-3:  # horizontal surface seen from above: use world x as "up" in the image
        up = np.array([1., 0., 0.]) - z * z[0]
    y = up / np.linalg.norm(up)
    x = np.cross(y, z)
    return x, y, z


def detect_boundaries(info, comps, by_vertex, p):
    """Alg. 1: split each border chain into boundaries of consistent orientation (boundary type)."""
    alpha_t = np.radians(p["alpha_t_deg"])
    boundaries = []
    for comp in comps:
        chain = ordered_chain(info, comp, by_vertex)
        if len(chain) < p["b_min"] + 1:
            continue
        verts = info.vertices[chain]
        dirs = np.diff(verts, axis=0)
        assigned = np.zeros(len(dirs), bool)
        for start in range(len(dirs)):
            if assigned[start]:
                continue
            nrm = info.normals[chain[start]]
            sx, sy, _ = surface_frame(nrm)
            d0 = dirs[start] / (np.linalg.norm(dirs[start]) + 1e-12)
            # boundary type: left/right edges run along s_y, top/bottom along s_x (Tab. 4.1); the axis keeps the
            # walking sense of the first edge, so the angle (4.3) is taken on *directed* edges as in the thesis
            axis = sy if abs(d0 @ sy) >= abs(d0 @ sx) else sx
            axis = axis if d0 @ axis >= 0 else -axis
            members, penalty = [start], 0
            for j in range(start + 1, len(dirs)):
                if assigned[j]:
                    break
                dj = dirs[j] / (np.linalg.norm(dirs[j]) + 1e-12)
                alpha = np.arccos(np.clip(float(dj @ axis), -1., 1.))
                penalty = penalty + 1 if alpha > alpha_t else 0
                if penalty > p["rho_t"]:
                    break
                members.append(j)
            while len(members) > 1 and penalty > 0:   # drop the trailing edges that only accumulated penalty
                members.pop()
                penalty -= 1
            if len(members) >= p["b_min"]:
                vidx = chain[members[0]:members[-1] + 2]
                path = np.linalg.norm(np.diff(verts[members[0]:members[-1] + 2], axis=0), axis=1).sum()
                chord = np.linalg.norm(verts[members[-1] + 1] - verts[members[0]])
                assigned[members] = True
                if chord >= 0.5 * path:      # a boundary has one orientation; closed little loops are holes
                    boundaries.append(vidx)
    return boundaries


def boundary_region(info, bverts, p, mesh_extent):
    """Region growing from the boundary centre into the known mesh, limited by a box (Sec. 4.2.2)."""
    v = info.vertices
    first, last = v[bverts[0]], v[bverts[-1]]
    d_b = last - first
    length = np.linalg.norm(d_b)
    if length < 1e-6:
        return None
    d_b /= length
    c_b = bverts[len(bverts) // 2]                     # (4.4)
    centroid_b = v[bverts].mean(axis=0)
    depth = max(p["region_fraction"] * mesh_extent, 0.006)
    s = (v - first) @ d_b
    region, queue, seen = [], deque([c_b]), {c_b}
    on_boundary = set(bverts.tolist())
    while queue:
        cur = queue.popleft()
        region.append(cur)
        for nb in info.neighbours[cur]:
            if nb in seen:
                continue
            seen.add(nb)
            if -0.1 * length <= s[nb] <= 1.1 * length and np.linalg.norm(v[nb] - centroid_b) <= depth + 0.6 * length:
                queue.append(nb)
    region = np.array(region)
    if len(region) < 12:
        return None
    dist = np.min(np.linalg.norm(v[region][:, None] - v[bverts][None], axis=2), axis=1)
    weights = np.where(np.isin(region, list(on_boundary)), 1.0, 1.0 / (1.0 + dist / 0.002))
    return region, weights, d_b, c_b


def fit_quadric(points, weights):
    """(4.6)-(4.10): weighted least squares z = a1 x^2 + a2 xy + a3 y^2 + a4 x + a5 y + a6 (SVD solve)."""
    x, y, z = points.T
    X = np.column_stack((x * x, x * y, y * y, x, y, np.ones_like(x)))
    w = np.sqrt(weights)
    a, *_ = np.linalg.lstsq(X * w[:, None], z * w, rcond=None)
    return a


def quad(a, x, y):
    return a[0] * x * x + a[1] * x * y + a[2] * y * y + a[3] * x + a[4] * y + a[5]


def quad_normal(a, x, y):
    """(4.13) n = (df/dx, df/dy, -1): points from the surface toward the sensor (sensor looks along +z)."""
    n = np.array([2 * a[0] * x + a[1] * y + a[3], a[1] * x + 2 * a[2] * y + a[4], -1.0])
    return n / np.linalg.norm(n)


# ------------------------------------------------------------------------------------------- scan candidates
@dataclass
class Candidate:
    T_cam: np.ndarray             # optical frame (x right, y down, z view)
    target: np.ndarray            # surface point the view is planned for (p_i or hole centre)
    look_points: np.ndarray       # boundary / hole vertices that must be visible (occlusion test)
    kind: str                     # "boundary" | "boundary_corner" | "hole"
    info: dict = field(default_factory=dict)


def view_matrix(s_z, d_b, target, d_s):
    """(4.15)-(4.18) with the thesis axes (s_y along the boundary), converted to our optical frame."""
    s_z = s_z / np.linalg.norm(s_z)
    s_x = np.cross(d_b, s_z)
    if np.linalg.norm(s_x) < 1e-6:
        s_x = np.cross([0., 0., 1.], s_z)
    s_x /= np.linalg.norm(s_x)
    # the thesis frame (x left, y up) is mirrored with respect to our optical frame (x right, y down); keep the
    # rotation proper: s_y = s_z x s_x
    s_y = np.cross(s_z, s_x)
    s_p = target - d_s * s_z
    return geo.make_transform(np.column_stack((s_x, s_y, s_z)), s_p)


def overlap_ratio(T_cam, camera, known_points, roi_points, known_normals=None):
    """(4.14) o = l_o / l_b along the image baseline (row through the principal point); l_b = object footprint.
    Only known surface that faces the candidate counts as overlap (back faces are not seen by it)."""
    band = 10.0
    if known_normals is not None:
        facing = np.sum(known_normals * (T_cam[:3, 3] - known_points), axis=1) > 0
        known_points = known_points[facing]
    u, v, z = rn.project(known_points, camera, T_cam)
    ru, rv, rz = rn.project(roi_points, camera, T_cam)
    ok_r = (rz > 0) & (np.abs(rv - camera.cy) < camera.height / 2)
    if not ok_r.any():
        return 0.0
    lo, hi = max(0., ru[ok_r].min()), min(camera.width - 1., ru[ok_r].max())
    if hi <= lo:
        return 0.0
    ok = (z > 0) & (np.abs(v - camera.cy) < band) & (u >= lo) & (u <= hi)
    bins = np.zeros(int(hi - lo) // 4 + 1, bool)
    bins[((u[ok] - lo) // 4).astype(int)] = True
    return float(bins.mean())


def boundary_candidates(info, boundaries, tsdf, coverage, camera, roi_points, p, d_s, mesh_extent):
    out = []
    v = info.vertices
    for bverts in boundaries:
        grown = boundary_region(info, bverts, p, mesh_extent)
        if grown is None:
            continue
        region, weights, d_b, c_b = grown
        n_mean = info.normals[region].mean(axis=0)
        if np.linalg.norm(n_mean) < 1e-6:
            continue
        n_mean /= np.linalg.norm(n_mean)
        # local frame: z = viewing direction onto the region, y = boundary direction, x = toward the unknown area
        z_l = -n_mean
        y_l = d_b - z_l * (d_b @ z_l)
        if np.linalg.norm(y_l) < 1e-6:
            continue
        y_l /= np.linalg.norm(y_l)
        x_l = np.cross(y_l, z_l)
        inward = v[region].mean(axis=0) - v[bverts].mean(axis=0)
        if inward @ x_l > 0:       # x must point away from the known mesh, into the unknown area (Tab. 4.2)
            x_l = -x_l
            y_l = -y_l
        R = np.column_stack((x_l, y_l, z_l))
        origin = v[c_b]
        local = (v[region] - origin) @ R
        a = fit_quadric(local, weights)
        # sharp-corner rule (4.19)-(4.21): planar region + the plane does not continue (its continuation is FREE)
        normals = info.normals[region]
        # the thesis expects lambda1 = 1 for a perfect plane, i.e. the second-moment matrix of the unit normals
        # (with mean removal every plane would give 0, 0, 0 and a cylinder would also pass as planar)
        moment = normals.T @ normals / len(normals)
        eig = np.sort(np.linalg.eigvalsh(moment))[::-1]
        planar = eig[1] <= p["planar_eigen"] and eig[2] <= p["planar_eigen"]
        # step along the patch into the unknown area until the overlap drops to o (Tab. 4.2, 4.14)
        n0 = quad_normal(a, 0.0, 0.0)
        best, x = None, 0.0
        step = tsdf.voxel
        stride = max(1, len(v) // 3000)
        known, known_n = v[::stride], info.normals[::stride]
        for _ in range(int(0.6 * mesh_extent / step) + 2):
            x += step
            z = quad(a, x, 0.0)
            n_i = quad_normal(a, x, 0.0)
            if np.degrees(np.arccos(np.clip(n_i @ n0, -1, 1))) > p["max_trend_angle_deg"]:
                break
            target = origin + R @ np.array([x, 0.0, z])
            s_z = R @ (-n_i)  # viewing direction = inverse patch normal (Sec. 4.3.1)
            # the object stands on the tray: the trend cannot continue below it (views from below are replanned
            # by the Alg. 3 rotations or rejected because the camera would be under the tray)
            if target @ tsdf.normal + tsdf.d < 0.0:
                break
            T = view_matrix(s_z, d_b, target, d_s)
            best = (T, target, x)
            if overlap_ratio(T, camera, known, roi_points, known_n) <= p["overlap"]:
                break
        if best is None:
            continue
        T, target, x = best
        kind = "boundary"
        if planar:
            continued = target + 0.5 * tsdf.voxel * x_l
            if coverage.is_free(continued):
                axis = d_b
                rotated = []
                for sign in (1., -1.):
                    Rr = rotation(axis, sign * np.radians(p["corner_rotation_deg"]))
                    s_z = Rr @ T[:3, 2]
                    rotated.append((float(-(s_z @ x_l)), s_z))
                s_z = max(rotated, key=lambda r: r[0])[1]
                T = view_matrix(s_z, d_b, v[c_b], d_s)
                target = v[c_b]
                kind = "boundary_corner"
        out.append(Candidate(T, target, v[bverts], kind,
                             {"d_b": d_b, "boundary_edges": int(len(bverts) - 1), "trend_step_mm": round(x * 1000, 1),
                              "planar": bool(planar), "eig": [round(float(e), 3) for e in eig]}))
    return out


def rotation(axis, angle):
    """(4.29) rotation about a unit axis."""
    a = axis / np.linalg.norm(axis)
    A = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.outer(a, a) + np.cos(angle) * (np.eye(3) - np.outer(a, a)) + np.sin(angle) * A


def sphere_samples(n):
    k = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * k / n)
    theta = np.pi * (1 + 5 ** 0.5) * k
    return np.column_stack((np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)))


def hole_candidates(info, holes, coverage, p, d_s, object_center):
    """Sec. 4.4 / Alg. 2."""
    out = []
    v = info.vertices
    samples = sphere_samples(p["hole_samples"])
    for hole in holes:
        n_edges = len(hole["edges"])
        if not p["h_min"] <= n_edges <= p["h_max"]:
            continue
        pts = v[hole["chain"]]
        ch = hole["center"]
        cov = np.cov((pts - pts.mean(axis=0)).T)
        w, vec = np.linalg.eigh(cov)
        n_pca = vec[:, 0]
        if n_pca @ (ch - object_center) < 0:
            n_pca = -n_pca
        free = []
        for s in samples:
            if s[2] < -0.05:                   # never from below the tray
                continue
            if coverage.ray_occluded(ch + 0.004 * s, s, d_s):
                continue
            free.append((float(np.linalg.norm(n_pca - s)), s))
        if not free:
            continue
        free.sort(key=lambda f: f[0])
        target_d = free[0][0] + 0.2 * (free[-1][0] - free[0][0])
        n_h = next(s for d, s in free if d >= target_d - 1e-12)
        far = pts[np.argmax(np.linalg.norm(pts - ch, axis=1))]
        d_h = far - ch
        d_h = d_h / (np.linalg.norm(d_h) + 1e-12)
        T = view_matrix(-n_h, d_h, ch, d_s)
        out.append(Candidate(T, ch, pts, "hole", {"d_b": d_h, "hole_edges": int(n_edges), "hole_area_mm2": round(hole["area"] * 1e6, 1)}))
    return out


# -------------------------------------------------------------------------------------------- NBS selection
def voxel_features(info, p):
    """Sec. 4.5.1 per 5 mm voxel: border-edge share b_i, mean density d_i (TSDF weight proxy), mean normal."""
    lv = p["feature_voxel_m"]
    v = info.vertices
    keys = np.floor(v / lv).astype(int)
    feats = {}
    half = np.vstack([info.triangles[:, [0, 1]], info.triangles[:, [1, 2]], info.triangles[:, [2, 0]]])
    mid_keys = np.floor((v[half[:, 0]] + v[half[:, 1]]) / 2 / lv).astype(int)
    border_set = {tuple(sorted(e)) for e in info.border.tolist()}
    is_border = np.array([tuple(sorted(e)) in border_set for e in half.tolist()])
    totals, borders = defaultdict(int), defaultdict(int)
    for k, b in zip(map(tuple, mid_keys), is_border):
        totals[k] += 1
        borders[k] += int(b)
    dens = np.clip(info.weight / p["weight_full"], 0, 1)
    acc = defaultdict(lambda: [np.zeros(3), 0.0, 0])
    for k, n, d in zip(map(tuple, keys), info.normals, dens):
        a = acc[k]
        a[0] += n
        a[1] += d
        a[2] += 1
    for k, (n_sum, d_sum, m) in acc.items():
        n_bar = n_sum / max(np.linalg.norm(n_sum), 1e-9)
        feats[k] = (borders[k] / max(totals[k], 1), d_sum / m, n_bar)
    return feats


def utility(candidate, camera, coverage, feats, p, n_scans):
    """(4.30)-(4.34): exploration entropy + surface-quality need, each voxel counted once per candidate."""
    T = candidate.T_cam
    stride = p["ray_stride_px"]
    us, vs = np.meshgrid(np.arange(0, camera.width, stride), np.arange(0, camera.height, stride))
    rays = np.column_stack(((us.ravel() - camera.cx) / camera.fx, (vs.ravel() - camera.cy) / camera.fy,
                            np.ones(us.size)))
    rays = rays @ T[:3, :3].T
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    origin = T[:3, 3]
    entropy, need, entropy_voxels, quality_voxels = coverage.trace(origin, rays, feats, p)
    n_v = max(coverage.non_free_count(), 1)
    e_v = entropy / n_v
    m_q = need / n_v
    w = n_scans / (n_scans + p["n_q"])
    return (1 - w) * e_v + w * m_q, {"e_v": round(e_v, 4), "need": round(m_q, 4), "w": round(w, 3),
                                     "entropy_voxels": entropy_voxels, "quality_voxels": quality_voxels}


def replanned_views(candidate, coverage, p, d_s, min_visible=0.5, max_variants=12):
    """Alg. 3: rotate the view about s_x then s_y (0, +-10 .. +-40 deg) around the planned surface point; keep the
    variants from which >= 50 % of the boundary / hole points are not occluded (the cheap test comes first, the
    reachability / collision test is done by the caller in the same order)."""
    T = candidate.T_cam
    s_x, s_y, s_z = T[:3, 0], T[:3, 1], T[:3, 2]
    d_b = candidate.info.get("d_b", s_y)
    look = candidate.look_points
    if len(look) > 40:
        look = look[np.linspace(0, len(look) - 1, 40).astype(int)]
    out = []
    for bx in p["replan_steps_deg"]:
        for by in p["replan_steps_deg"]:
            sz = rotation(s_y, np.radians(by)) @ rotation(s_x, np.radians(bx)) @ s_z
            Tv = view_matrix(sz, d_b, candidate.target, d_s)
            if Tv[:3, 3] @ coverage.normal + coverage.d < 0.05:     # camera must stay above the tray
                continue
            visible = coverage.visible_fraction(Tv[:3, 3], look)
            if visible >= min_visible:
                out.append((Tv, bx, by, visible))
                if len(out) >= max_variants:
                    return out
    return out



def rank_candidates(candidates, camera, coverage, feats, p, distance, n_scans, camera_now,
                    *, eligible=None, replan=True):
    """Rank visible scan candidates by extra geometry, surface quality and travel cost."""
    scored = []
    for candidate in candidates:
        variants = (replanned_views(candidate, coverage, p, distance) if replan
                    else [(candidate.T_cam, 0., 0., None)])
        if eligible is not None:
            variants = [variant for variant in variants if eligible(variant[0])]
        if not variants:
            continue
        candidate = replace(candidate, T_cam=variants[0][0])
        gain, parts = utility(candidate, camera, coverage, feats, p, n_scans)
        travel = float(np.linalg.norm(candidate.T_cam[:3, 3] - camera_now)) / distance
        scored.append((gain - p["travel_cost"] * travel, candidate, variants,
                       dict(parts, gain=round(gain, 4), travel=round(travel, 3))))
    return sorted(scored, key=lambda item: -item[0])
