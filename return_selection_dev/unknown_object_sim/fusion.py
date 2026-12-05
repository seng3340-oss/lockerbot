"""Multi-view fusion in the BASE frame: TSDF surface + a transparent, truth-free coverage metric.

Coverage (upper and side surfaces only; the underside cannot be seen from the tray and is out of scope):

* A voxel grid around the measured candidate is carved by every depth frame: voxels in front of the measured surface are
  FREE, voxels at the measured surface are HIT, voxels behind it stay UNKNOWN. Floor pixels only carve, they never hit.
* The *required surface* is the shell of the not-FREE region (faces between a non-free voxel and a FREE/outside voxel,
  face normal not pointing down). Initially that is the whole candidate envelope; every view that really sees a part of
  the object pulls the shell onto the object.
* ``coverage = HIT shell area / shell area``. Anything still UNKNOWN on the shell is an explicit missing region, reported
  per direction sector. No simulator truth is read; coverage is therefore a conservative estimate, not a measurement
  against a ground-truth model.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import open3d as o3d

from . import geometry as geo
from . import render as rn

NEIGHBOURS = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])


class TsdfFusion:
    """Projective weighted TSDF (Curless-Levoy style) on a BASE-frame voxel grid around the candidate.

    Each voxel in a cylinder around the candidate accumulates truncated signed distances along the optical axis.
    Following Curless & Levoy (1996), each observation is weighted by how much the sensor can be trusted there:
    surfaces seen head-on count more than surfaces grazed at a steep angle, samples next to a depth discontinuity
    (object silhouettes, where stereo depth is least reliable) count very little, and the weight tapers off behind the
    measured surface so opposite sides of a thin object do not overwrite each other.
    """

    def __init__(self, camera, roi_center, roi_radius_m, floor_plane, *, voxel_m=0.002, trunc_m=0.006, height_max_m=0.10,
                 min_weight=0.05, edge_jump_m=0.004):
        self.camera = camera
        self.center, self.radius = np.asarray(roi_center, float), roi_radius_m
        self.normal, self.d = floor_plane
        self.height_max, self.voxel, self.trunc = height_max_m, voxel_m, trunc_m
        floor_z = -(self.normal[0] * self.center[0] + self.normal[1] * self.center[1] + self.d) / self.normal[2]
        self.lo = np.array([self.center[0] - roi_radius_m, self.center[1] - roi_radius_m, floor_z - 0.004])
        hi = np.array([self.center[0] + roi_radius_m, self.center[1] + roi_radius_m, floor_z + height_max_m])
        self.shape = np.ceil((hi - self.lo) / voxel_m).astype(int)
        grid = np.stack(np.meshgrid(*[np.arange(n) for n in self.shape], indexing="ij"), axis=-1)
        self.centers = (self.lo + (grid + 0.5) * voxel_m).reshape(-1, 3)
        height = self.centers @ self.normal + self.d
        inside = (np.hypot(self.centers[:, 0] - self.center[0], self.centers[:, 1] - self.center[1]) < roi_radius_m) \
            & (height > -0.004) & (height < height_max_m)
        self.inside = inside
        self.sdf = np.zeros(len(self.centers), np.float32)
        self.weight = np.zeros(len(self.centers), np.float32)
        self.frames = 0
        self.min_weight, self.edge_jump = min_weight, edge_jump_m

    def pixel_confidence(self, depth_mm):
        """Per-pixel observation weight in [min_weight, 1]: incidence angle and distance to depth edges."""
        cam = self.camera
        z = depth_mm.astype(np.float64) / 1000.
        valid = z > 0
        v, u = np.mgrid[0:cam.height, 0:cam.width]
        points = np.stack(((u - cam.cx) / cam.fx * z, (v - cam.cy) / cam.fy * z, z), axis=-1)
        du = np.zeros_like(points)
        dv = np.zeros_like(points)
        k = 4  # wide stencil: per-pixel depth noise would make 1-pixel normals meaningless
        du[:, k:-k] = points[:, 2 * k:] - points[:, :-2 * k]
        dv[k:-k] = points[2 * k:] - points[:-2 * k]
        normal = np.cross(du, dv)
        length = np.linalg.norm(normal, axis=-1)
        ray = points / np.maximum(np.linalg.norm(points, axis=-1, keepdims=True), 1e-9)
        with np.errstate(invalid="ignore", divide="ignore"):
            cosine = np.abs(np.sum(normal * ray, axis=-1)) / length
        cosine = np.nan_to_num(cosine, nan=0.)
        # depth discontinuity: any 8-neighbour differs by more than edge_jump (or is missing)
        padded = np.pad(z, 1, mode="edge")
        jump = np.zeros_like(z)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy or dx:
                    other = padded[1 + dy:1 + dy + z.shape[0], 1 + dx:1 + dx + z.shape[1]]
                    jump = np.maximum(jump, np.where(other > 0, np.abs(other - z), np.inf))
        weight = np.maximum(np.clip(cosine, 0., 1.) ** 2, self.min_weight)
        weight[~valid] = 0.
        return weight.astype(np.float32), (jump > self.edge_jump) & valid

    def integrate(self, depth_mm, T_base_cam):
        cam = self.camera
        confidence, edge = self.pixel_confidence(depth_mm)
        idx = np.nonzero(self.inside)[0]
        u, v, z = rn.project(self.centers[idx], cam, T_base_cam)
        ok = (z > 0.05) & (u >= 0) & (u < cam.width - 1) & (v >= 0) & (v < cam.height - 1)
        idx, u, v, z = idx[ok], u[ok], v[ok], z[ok]
        row, col = np.round(v).astype(int), np.round(u).astype(int)
        measured = depth_mm[row, col].astype(np.float64) / 1000.
        has = measured > 0
        idx, z, measured, row, col = idx[has], z[has], measured[has], row[has], col[has]
        distance = measured - z                     # >0: voxel in front of the surface
        keep = distance > -self.trunc
        idx, distance, row, col = idx[keep], distance[keep], row[keep], col[keep]
        tsdf = np.clip(distance / self.trunc, -1., 1.).astype(np.float32)
        new = confidence[row, col]
        behind = distance < 0                       # taper the weight to zero at -trunc behind the surface
        new[behind] *= np.clip(1. + distance[behind] / self.trunc, 0., 1.).astype(np.float32)
        # Curless & Levoy ramp the weight to zero at depth discontinuities. A silhouette pixel still measures the
        # free space in front of it, but says nothing about the space *behind* the edge: a residual weight there grows
        # a false "skirt" below overhangs (bolt heads, cup rims). Keep its free-space part, drop its behind part.
        new[behind & edge[row, col]] = 0.
        w = self.weight[idx]
        total = w + new
        update = total > 0
        idx, w, new, tsdf, total = idx[update], w[update], new[update], tsdf[update], total[update]
        self.sdf[idx] = (self.sdf[idx] * w + tsdf * new) / total
        self.weight[idx] = total
        self.frames += 1

    def object_cloud(self, floor_clearance_m=0.003):
        """Zero-crossing surface points (linear interpolation along grid axes) with outward normals."""
        sdf = np.where(self.weight > 0, self.sdf, np.nan).reshape(self.shape)
        points, normals = [], []
        grad = np.stack(np.gradient(np.nan_to_num(sdf, nan=1.0), self.voxel), axis=-1)
        centers = self.centers.reshape(*self.shape, 3)
        for axis in range(3):
            a = [slice(None)] * 3
            b = [slice(None)] * 3
            a[axis], b[axis] = slice(0, -1), slice(1, None)
            sa, sb = sdf[tuple(a)], sdf[tuple(b)]
            cross = np.isfinite(sa) & np.isfinite(sb) & (sa * sb < 0) & (np.abs(sa - sb) < 1.5)
            if not cross.any():
                continue
            t = sa[cross] / (sa[cross] - sb[cross])
            pa, pb = centers[tuple(a)][cross], centers[tuple(b)][cross]
            points.append(pa + (pb - pa) * t[:, None])
            ga, gb = grad[tuple(a)][cross], grad[tuple(b)][cross]
            normals.append(ga + (gb - ga) * t[:, None])
        if not points:
            return np.zeros((0, 3)), np.zeros((0, 3))
        points, normals = np.vstack(points), np.vstack(normals)
        norm = np.linalg.norm(normals, axis=1)
        good = norm > 1e-9
        points, normals = points[good], normals[good] / norm[good][:, None]
        keep = points @ self.normal + self.d > floor_clearance_m
        return points[keep], normals[keep]

    def object_mesh(self, floor_clearance_m=0.003, smooth_iterations=0):
        """Extract the zero isosurface using Marching Cubes on the fused voxel values.

        ``smooth_iterations`` > 0 applies Taubin smoothing (volume-preserving) for display only; grasp planning must
        keep using the unsmoothed fused values.
        """
        # Open3D's uniform volume is cubic. Padded and unobserved voxels retain zero weight.
        nx, ny, nz = self.shape
        resolution = int(max(self.shape))
        values = np.zeros((resolution, resolution, resolution, 2))
        values[:nx, :ny, :nz, 0] = self.sdf.reshape(self.shape)
        values[:nx, :ny, :nz, 1] = self.weight.reshape(self.shape)
        volume = o3d.pipelines.integration.UniformTSDFVolume(
            resolution * self.voxel, resolution, self.trunc,
            o3d.pipelines.integration.TSDFVolumeColorType.NoColor, self.lo,
        )
        volume.inject_volume_tsdf(o3d.utility.Vector2dVector(values.reshape(-1, 2)))
        mesh = volume.extract_triangle_mesh()
        vertices = np.asarray(mesh.vertices)
        mesh.remove_vertices_by_mask(vertices @ self.normal + self.d <= floor_clearance_m)
        mesh.remove_unreferenced_vertices()
        if smooth_iterations and len(mesh.triangles):
            mesh = mesh.filter_smooth_taubin(number_of_iterations=smooth_iterations)
        return np.asarray(mesh.vertices).copy(), np.asarray(mesh.triangles).copy()


    def filled_mesh(self, smooth_iterations=0, margin_m=0.004, floor_clearance_m=0.003):
        """Display-only hole filling after Curless & Levoy (1996, "hole filling"): every voxel that was never observed
        (weight 0) inside the object's envelope is treated as *inside*, so the isosurface also runs along the boundary
        between space seen to be empty and space never seen. Returns (vertices, triangles, estimated) where
        ``estimated[t]`` marks triangles that are not backed by a measurement (farther than one voxel from the raw
        surface). Planning and grasping must keep using ``object_mesh()``; the fill is a visual guess.
        """
        raw_v, raw_f = self.object_mesh(floor_clearance_m=floor_clearance_m)
        if not len(raw_f):
            return raw_v, raw_f, np.zeros(len(raw_f), bool)
        lo = raw_v.min(axis=0) - margin_m
        hi = raw_v.max(axis=0) + margin_m
        lo[2] = self.lo[2]                     # the object stands on the tray: unseen space reaches down to it
        unseen = (self.weight == 0) & self.inside
        envelope = np.all((self.centers >= lo) & (self.centers <= hi), axis=1)
        sdf = self.sdf.copy()
        weight = self.weight.copy()
        sdf[unseen & envelope] = -1.0          # never seen next to the object: assume solid
        weight[unseen & envelope] = 1.0
        sdf[unseen & ~envelope] = 1.0          # never seen far from it: assume empty (no phantom blobs)
        weight[unseen & ~envelope] = 1.0
        nx, ny, nz = self.shape
        resolution = int(max(self.shape))
        values = np.zeros((resolution, resolution, resolution, 2))
        values[:nx, :ny, :nz, 0] = sdf.reshape(self.shape)
        values[:nx, :ny, :nz, 1] = weight.reshape(self.shape)
        volume = o3d.pipelines.integration.UniformTSDFVolume(
            resolution * self.voxel, resolution, self.trunc,
            o3d.pipelines.integration.TSDFVolumeColorType.NoColor, self.lo,
        )
        volume.inject_volume_tsdf(o3d.utility.Vector2dVector(values.reshape(-1, 2)))
        mesh = volume.extract_triangle_mesh()
        vertices = np.asarray(mesh.vertices)
        mesh.remove_vertices_by_mask(vertices @ self.normal + self.d <= floor_clearance_m)
        mesh.remove_unreferenced_vertices()
        # drop tiny disconnected pieces (noise specks); keep every piece that carries measured surface
        if len(mesh.triangles):
            clusters, counts, _ = mesh.cluster_connected_triangles()
            clusters, counts = np.asarray(clusters), np.asarray(counts)
            mesh.remove_triangles_by_mask(counts[clusters] < 20)
            mesh.remove_unreferenced_vertices()
        if smooth_iterations and len(mesh.triangles):
            mesh = mesh.filter_smooth_taubin(number_of_iterations=smooth_iterations)
        v, f = np.asarray(mesh.vertices).copy(), np.asarray(mesh.triangles).copy()
        if not len(f):
            return v, f, np.zeros(0, bool)
        scene = o3d.t.geometry.RaycastingScene()
        raw = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(raw_v), o3d.utility.Vector3iVector(raw_f))
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(raw))
        centroids = v[f].mean(axis=1).astype(np.float32)
        distance = scene.compute_distance(o3d.core.Tensor(centroids)).numpy()
        return v, f, distance > 1.0 * self.voxel

@dataclass
class CoverageReport:
    coverage: float
    observed_area_m2: float
    required_area_m2: float
    sectors: dict
    missing_sectors: list
    unresolved_centers: np.ndarray
    unresolved_normals: np.ndarray
    observed_centers: np.ndarray
    frames: int

    def summary(self):
        return {"coverage": round(self.coverage, 4), "observed_cm2": round(self.observed_area_m2 * 1e4, 2),
                "required_cm2": round(self.required_area_m2 * 1e4, 2), "frames": self.frames,
                "sectors": {k: {kk: round(vv, 4) if isinstance(vv, float) else vv for kk, vv in v.items()}
                            for k, v in self.sectors.items()},
                "missing_sectors": self.missing_sectors}


class CoverageGrid:
    def __init__(self, lo, hi, floor_plane, voxel_m=0.0025, n_sectors=8):
        self.voxel = voxel_m
        self.lo = np.asarray(lo, float)
        self.shape = np.ceil((np.asarray(hi, float) - self.lo) / voxel_m).astype(int)
        grid = np.stack(np.meshgrid(*[np.arange(n) for n in self.shape], indexing="ij"), axis=-1)
        self.centers = (self.lo + (grid + 0.5) * voxel_m).reshape(-1, 3)
        self.normal, self.d = floor_plane
        height = self.centers @ self.normal + self.d
        self.domain = (height > 0.5 * voxel_m).reshape(self.shape)
        self.free_obs = np.zeros(self.shape, np.int16)
        self.hit_obs = np.zeros(self.shape, np.int16)
        self.n_sectors = n_sectors
        self.frames = 0
        self.center_xy = (self.lo[:2] + self.shape[:2] * voxel_m / 2.)

    def integrate(self, depth_mm, camera, T_base_cam, sigma0=0.0007, sigma_z2=0.004):
        u, v, z = rn.project(self.centers, camera, T_base_cam)
        inside = (z > 0.05) & (u >= 0) & (u < camera.width - 1) & (v >= 0) & (v < camera.height - 1)
        ui = np.clip(np.round(u).astype(int), 0, camera.width - 1)
        vi = np.clip(np.round(v).astype(int), 0, camera.height - 1)
        measured = depth_mm[vi, ui].astype(float) / 1000.
        has = inside & (measured > 0)
        tol = 0.5 * self.voxel + 2.0 * (sigma0 + sigma_z2 * measured ** 2) + 0.0015
        # floor pixels: the ray's floor-plane depth equals the measurement -> only carve
        cam_origin = T_base_cam[:3, 3]
        ray_dirs = geo.apply(np.eye(4), np.column_stack(((ui - camera.cx) / camera.fx, (vi - camera.cy) / camera.fy, np.ones(len(ui)))) @ T_base_cam[:3, :3].T)
        denom = ray_dirs @ self.normal
        with np.errstate(divide="ignore", invalid="ignore"):
            floor_depth = -(cam_origin @ self.normal + self.d) / denom
        floor_pixel = has & np.isfinite(floor_depth) & (np.abs(floor_depth - measured) < 0.0035 + 2 * (sigma0 + sigma_z2 * measured ** 2))
        free = has & (z < measured - tol)
        hit = has & (np.abs(z - measured) <= tol) & ~floor_pixel
        self.free_obs += free.reshape(self.shape).astype(np.int16)
        self.hit_obs += hit.reshape(self.shape).astype(np.int16)
        self.frames += 1

    def free_mask(self):
        return (self.free_obs >= 2) & (self.hit_obs == 0)

    def shell(self):
        """Faces between non-free domain voxels and free/outside voxels, normal not pointing down."""
        solid = self.domain & ~self.free_mask()
        padded = np.pad(solid, 1, constant_values=False)
        hit = self.hit_obs >= 1
        centers, normals, observed = [], [], []
        index = np.argwhere(solid)
        for n in NEIGHBOURS:
            if n[2] < 0:
                continue
            neighbour = padded[tuple((index + 1 + n).T)]
            face = ~neighbour  # neighbour is free, outside, or below-floor / outside the domain
            if not face.any():
                continue
            sel = index[face]
            centers.append(self.lo + (sel + 0.5) * self.voxel + 0.5 * self.voxel * n)
            normals.append(np.broadcast_to(n, (len(sel), 3)).astype(float))
            observed.append(hit[tuple(sel.T)])
        if not centers:
            return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0, bool)
        return np.vstack(centers), np.vstack(normals), np.concatenate(observed)

    def sector_of(self, centers, normals):
        azimuth = np.degrees(np.arctan2(centers[:, 1] - self.center_xy[1], centers[:, 0] - self.center_xy[0])) % 360.
        sector = (azimuth // (360. / self.n_sectors)).astype(int)
        return np.where(normals[:, 2] > 0.5, -1, sector)  # -1 = top faces

    def report(self):
        centers, normals, observed = self.shell()
        area = self.voxel ** 2
        required = len(centers) * area
        seen = observed.sum() * area
        sectors, missing = {}, []
        sector = self.sector_of(centers, normals) if len(centers) else np.zeros(0, int)
        for key in (-1, *range(self.n_sectors)):
            sel = sector == key
            total, got = int(sel.sum()), int(observed[sel].sum()) if len(centers) else 0
            name = "top" if key < 0 else f"side_{int(key * 360 / self.n_sectors):03d}"
            ratio = got / total if total else 1.0
            sectors[name] = {"faces": total, "observed_faces": got, "coverage": ratio}
            if total and ratio < 0.7:
                missing.append(name)
        coverage = float(seen / required) if required > 0 else 0.0
        return CoverageReport(coverage, float(seen), float(required), sectors, missing,
                              centers[~observed], normals[~observed], centers[observed], self.frames)

    def march_visible(self, points, normals, cam_pos):
        """Occlusion test: True if the segment from face centre to ``cam_pos`` crosses no non-free voxel (nor the floor)."""
        solid = self.domain & ~self.free_mask()
        direction = cam_pos - points
        distance = np.linalg.norm(direction, axis=1)
        direction /= distance[:, None]
        visible = np.ones(len(points), bool)
        step = self.voxel * 0.75
        for k in range(2, 40):
            t = k * step
            sample = points + direction * t[None] if np.ndim(t) else points + direction * t
            idx = np.floor((sample - self.lo) / self.voxel).astype(int)
            in_grid = np.all((idx >= 0) & (idx < self.shape), axis=1)
            hit = np.zeros(len(points), bool)
            hit[in_grid] = solid[tuple(idx[in_grid].T)]
            height = sample @ self.normal + self.d
            hit |= height < 0.0005
            visible &= ~(hit & (t < distance))
        return visible

    # ---- probabilistic voxel space view used by the Next-Best-Scan planner (nbs.py)
    def occupancy_probability(self):
        """Per-voxel occupancy p from hit / free counts with fixed log-odds increments (OctoMap-style)."""
        logodds = np.clip(0.85 * self.hit_obs - 0.4 * self.free_obs, -4., 4.)
        return 1. / (1. + np.exp(-logodds))

    def _index(self, points):
        idx = np.floor((np.atleast_2d(points) - self.lo) / self.voxel).astype(int)
        inside = np.all((idx >= 0) & (idx < self.shape), axis=1)
        return idx, inside

    def is_free(self, point):
        idx, inside = self._index(point)
        if not inside[0]:
            return True
        return bool(self.free_mask()[tuple(idx[0])])

    def non_free_count(self):
        return int((self.domain & ~self.free_mask()).sum())

    def ray_occluded(self, origin, direction, distance):
        """True if a ray crosses an occupied voxel (p >= 0.5 and observed hit) or the tray before ``distance``."""
        occupied = (self.hit_obs >= 1) & ~self.free_mask()
        steps = np.arange(self.voxel, distance, 0.5 * self.voxel)
        samples = origin[None] + steps[:, None] * direction[None]
        if np.any(samples @ self.normal + self.d < -0.001):
            return True
        idx, inside = self._index(samples)
        return bool(occupied[tuple(idx[inside].T)].any())

    def visible_fraction(self, origin, points):
        occupied = (self.hit_obs >= 1) & ~self.free_mask()
        seen = 0
        for point in points:
            direction = origin - point
            dist = np.linalg.norm(direction)
            direction /= dist
            steps = np.arange(2 * self.voxel, dist, 0.5 * self.voxel)
            samples = point[None] + steps[:, None] * direction[None]
            idx, inside = self._index(samples)
            blocked = occupied[tuple(idx[inside].T)].any() or np.any(samples @ self.normal + self.d < -0.001)
            seen += not blocked
        return seen / max(len(points), 1)

    def trace(self, origin, rays, feats, p):
        """(4.32)-(4.33) cast rays through the grid until an occupied voxel; entropy of the crossed voxels and
        the quality need of the surface voxel hit, every voxel counted once per candidate."""
        prob = self.occupancy_probability()
        domain = self.domain
        hi = self.lo + np.array(self.shape) * self.voxel
        with np.errstate(divide="ignore", invalid="ignore"):
            t0 = (self.lo - origin) / rays
            t1 = (hi - origin) / rays
        t_near = np.nanmax(np.minimum(t0, t1), axis=1)
        t_far = np.nanmin(np.maximum(t0, t1), axis=1)
        hit_box = (t_far > np.maximum(t_near, 0))
        rays, t_near, t_far = rays[hit_box], np.maximum(t_near[hit_box], 0), t_far[hit_box]
        if not len(rays):
            return 0.0, 0.0, 0, 0
        step = 0.5 * self.voxel
        n_steps = int(np.ceil(np.max(t_far - t_near) / step)) + 1
        alive = np.ones(len(rays), bool)
        visited = np.zeros(self.shape, bool)
        entropy, need = 0.0, 0.0
        quality_seen = set()
        lv = p["feature_voxel_m"]
        cos_max = np.cos(np.radians(p["max_incidence_deg"]))
        for k in range(n_steps):
            t = t_near + k * step
            alive &= t <= t_far
            if not alive.any():
                break
            pts = origin[None] + t[:, None] * rays
            idx, inside = self._index(pts)
            use = alive & inside
            if not use.any():
                continue
            sel = np.nonzero(use)[0]
            ii = tuple(idx[sel].T)
            in_dom = domain[ii]
            pv = prob[ii]
            new = in_dom & ~visited[ii]
            if new.any():
                pn = np.clip(pv[new], 1e-6, 1 - 1e-6)
                entropy += float(np.sum(-(pn * np.log2(pn) + (1 - pn) * np.log2(1 - pn))))
                visited[tuple(idx[sel[new]].T)] = True
            stop = in_dom & (pv >= 0.95)
            below = (pts[sel] @ self.normal + self.d) < 0
            for j in np.nonzero(stop)[0]:
                key = tuple(np.floor(pts[sel[j]] / lv).astype(int))
                if key in quality_seen:
                    continue
                f = feats.get(key)
                if f is None:
                    continue
                quality_seen.add(key)
                b_i, d_i, n_bar = f
                if -(rays[sel[j]] @ n_bar) >= cos_max:      # incidence < 70 deg
                    need += p["lambda"] * b_i + (1 - p["lambda"]) * (1 - d_i)
            alive[sel[stop | below]] = False
        return entropy, need, int(visited.sum()), len(quality_seen)

    def predict_view(self, report, camera, T_base_cam, *, min_range=0.25, max_range=0.80, max_incidence_deg=68.):
        """Predicted gain of a candidate camera pose, from the current shell (no truth, no rendering)."""
        cam_pos = T_base_cam[:3, 3]
        out = {}
        for key, centers, normals in (("unresolved", report.unresolved_centers, report.unresolved_normals),):
            if len(centers) == 0:
                out["gain"], out["visible_faces"] = 0.0, 0
                continue
            u, v, z = rn.project(centers, camera, T_base_cam)
            to_cam = cam_pos - centers
            dist = np.linalg.norm(to_cam, axis=1)
            cos_inc = np.sum(normals * to_cam, axis=1) / dist
            ok = ((z > min_range) & (z < max_range) & (u > 12) & (u < camera.width - 12) & (v > 12) & (v < camera.height - 12)
                  & (cos_inc > np.cos(np.radians(max_incidence_deg))))
            if ok.any():
                idx = np.nonzero(ok)[0]
                vis = self.march_visible(centers[idx], normals[idx], cam_pos)
                ok[idx] = vis
            area = self.voxel ** 2
            total = max(report.required_area_m2, 1e-12)
            out["visible_faces"] = int(ok.sum())
            out["gain"] = float(ok.sum() * area / total)
        # overlap with already observed surface (registration support)
        centers = report.observed_centers
        if len(centers):
            u, v, z = rn.project(centers, camera, T_base_cam)
            seen = (z > min_range) & (z < max_range) & (u > 12) & (u < camera.width - 12) & (v > 12) & (v < camera.height - 12)
            out["overlap"] = float(seen.mean())
        else:
            out["overlap"] = 0.0
        return out

    def export_points(self):
        """Voxel states for debug: (points, state) with state 0=free,1=hit,2=unresolved shell,3=unknown solid."""
        free = self.free_mask() & self.domain
        hit = (self.hit_obs >= 1) & self.domain
        centers, normals, observed = self.shell()
        pts = [self.centers.reshape(*self.shape, 3)[hit], centers[~observed]]
        states = [np.ones(int(hit.sum())), np.full(int((~observed).sum()), 2.)]
        return np.vstack(pts), np.concatenate(states)
