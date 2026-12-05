"""Synthetic D435i-like aligned depth frames from the visible surfaces of the simulated cell.

Rays are cast from the *actual* simulated camera pose through the *true* pinhole model; the result is returned as
uint16 millimetre depth exactly like a RealSense aligned-depth frame. A separate mesh id image is returned for the
evaluation only (never consumed by perception/fusion).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import open3d as o3d

from . import geometry as geo


@dataclass
class NoiseModel:
    sigma0_m: float = 0.0007       # constant depth noise
    sigma_z2: float = 0.004        # depth noise growth ~ z^2 (m per m^2)
    dropout: float = 0.01          # random invalid pixels
    max_incidence_deg: float = 78.  # beyond this the stereo match fails (invalid pixel)
    edge_jump_m: float = 0.015     # flying-pixel filter: invalid next to a depth jump larger than this
    min_hit_distance_m: float = 0.20

    def to_dict(self):
        return dict(self.__dict__)


@dataclass
class Frame:
    depth_mm: np.ndarray        # uint16, 0 = invalid
    mesh_ids: np.ndarray        # int16 per pixel, -1 = no hit (evaluation only)
    T_base_cam_true: np.ndarray  # simulated true optical pose (renderer input)
    names: list


class DepthRenderer:
    def __init__(self, camera, noise=None, seed=0):
        self.camera = camera
        self.noise = noise or NoiseModel()
        self.rng = np.random.default_rng(seed)
        u, v = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
        self._dirs = np.stack(((u + 0.0 - camera.cx) / camera.fx, (v + 0.0 - camera.cy) / camera.fy,
                               np.ones_like(u, dtype=float)), axis=-1)  # z = 1, so t_hit is the z-depth

    def render(self, T_base_cam, meshes, noisy=True):
        scene = o3d.t.geometry.RaycastingScene()
        names = []
        for name, mesh in meshes.items():
            scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
            names.append(name)
        rotation, origin = T_base_cam[:3, :3], T_base_cam[:3, 3]
        directions = self._dirs @ rotation.T
        rays = np.concatenate((np.broadcast_to(origin, directions.shape), directions), axis=-1).astype(np.float32)
        hit = scene.cast_rays(o3d.core.Tensor(rays))
        t = hit["t_hit"].numpy()
        ids = hit["geometry_ids"].numpy().astype(np.int32)
        normals = hit["primitive_normals"].numpy()
        depth = np.where(np.isfinite(t), t, 0.0)
        valid = depth > 0
        n = self.noise
        # grazing incidence: angle between surface normal and the viewing ray
        ray_unit = directions / np.linalg.norm(directions, axis=-1, keepdims=True)
        cos_incidence = np.abs(np.sum(normals * ray_unit, axis=-1))
        valid &= cos_incidence >= np.cos(np.radians(n.max_incidence_deg))
        valid &= (depth >= self.camera.min_depth) & (depth <= self.camera.max_depth)
        if noisy:
            sigma = n.sigma0_m + n.sigma_z2 * depth ** 2
            depth = depth + self.rng.normal(size=depth.shape) * sigma
            valid &= self.rng.random(depth.shape) >= n.dropout
        # flying pixels: invalidate pixels next to a large depth jump
        padded = np.pad(np.where(valid, depth, np.nan), 1, constant_values=np.nan)
        jump = np.zeros_like(valid)
        for dy, dx in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            neighbour = padded[1 + dy:1 + dy + depth.shape[0], 1 + dx:1 + dx + depth.shape[1]]
            with np.errstate(invalid="ignore"):
                jump |= np.abs(neighbour - depth) > n.edge_jump_m
        valid &= ~jump
        depth_mm = np.where(valid, np.round(depth * 1000.), 0).astype(np.uint16)
        return Frame(depth_mm, np.where(valid, ids, -1).astype(np.int16), T_base_cam.copy(), names)


def backproject(depth_mm, camera, T_base_cam, mask=None, stride=1):
    """Valid depth pixels -> BASE points (N x 3) and the pixel indices (v, u)."""
    depth = depth_mm.astype(np.float64) / 1000.
    valid = depth > 0
    if mask is not None:
        valid &= mask
    v, u = np.nonzero(valid)
    if stride > 1:
        keep = (v % stride == 0) & (u % stride == 0)
        v, u = v[keep], u[keep]
    z = depth[v, u]
    points_cam = np.column_stack(((u - camera.cx) / camera.fx * z, (v - camera.cy) / camera.fy * z, z))
    return geo.apply(T_base_cam, points_cam), v, u


def project(points_base, camera, T_base_cam):
    """BASE points -> (u, v, z) in the camera image (z <= 0 means behind the camera)."""
    cam = geo.apply(geo.invert(T_base_cam), points_base)
    z = cam[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = camera.fx * cam[:, 0] / z + camera.cx
        v = camera.fy * cam[:, 1] / z + camera.cy
    return u, v, z
