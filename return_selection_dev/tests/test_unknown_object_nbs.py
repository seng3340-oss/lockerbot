"""Next-Best-Scan components after Kriegel (2015) chapter 4, on small synthetic meshes."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import open3d as o3d
    from unknown_object_sim import nbs
except ModuleNotFoundError as error:
    if error.name not in {"open3d", "cv2"}:
        raise
    raise unittest.SkipTest(f"가상 스캔 의존성이 없습니다. {error.name}") from error


def fake_tsdf():
    shape = (40, 40, 40)
    return SimpleNamespace(normal=np.array([0., 0., 1.]), d=0.0, lo=np.array([-0.05, -0.05, -0.005]), voxel=0.0025,
                           shape=shape, weight=np.full(np.prod(shape), 3., np.float32),
                           sdf=np.zeros(np.prod(shape), np.float32))


def open_box(remove_side=True):
    """4 cm box standing on z=0; the bottom (floor cut) and optionally the +x face are missing."""
    mesh = o3d.geometry.TriangleMesh.create_box(0.04, 0.04, 0.04)
    mesh.translate((-0.02, -0.02, 0.0))
    mesh = mesh.subdivide_midpoint(4)
    mesh.remove_duplicated_vertices()
    v, t = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    c = v[t].mean(axis=1)
    keep = c[:, 2] > 1e-6
    if remove_side:
        keep &= c[:, 0] < 0.02 - 1e-6
    return v.copy(), t[keep].copy()


class NextBestScanTests(unittest.TestCase):
    def test_view_matrix_is_a_proper_rotation_looking_along_s_z(self):
        T = nbs.view_matrix(np.array([1., 0., -1.]), np.array([0., 0., 1.]), np.zeros(3), 0.3)
        self.assertAlmostEqual(np.linalg.det(T[:3, :3]), 1.0, places=6)
        np.testing.assert_allclose(T[:3, 2], np.array([1., 0., -1.]) / np.sqrt(2), atol=1e-9)
        np.testing.assert_allclose(T[:3, 3], -0.3 * T[:3, 2], atol=1e-9)

    def test_floor_cut_is_not_a_hole_and_closed_visible_surface_is_complete(self):
        v, t = open_box(remove_side=False)
        info = nbs.mesh_info(v, t, fake_tsdf(), 0.001)
        comps, by_vertex = nbs.border_components(info)
        coverage, *_ = nbs.coverage_estimate(info, comps, by_vertex)
        self.assertEqual(comps, [])
        self.assertAlmostEqual(coverage, 1.0)

    def test_missing_side_is_found_and_viewed_from_outside(self):
        v, t = open_box()
        info = nbs.mesh_info(v, t, fake_tsdf(), 0.001)
        comps, by_vertex = nbs.border_components(info)
        coverage, filled, empty, holes = nbs.coverage_estimate(info, comps, by_vertex)
        self.assertLess(coverage, 0.9)
        self.assertGreater(empty, 0.0)
        boundaries = nbs.detect_boundaries(info, comps, by_vertex, nbs.PARAMS)
        self.assertTrue(boundaries)
        for b in boundaries:   # every boundary lies on the rim of the removed +x face
            self.assertTrue(np.allclose(v[b][:, 0], 0.02, atol=1e-6))

    def test_boundary_walk_keeps_one_orientation(self):
        v, t = open_box()
        info = nbs.mesh_info(v, t, fake_tsdf(), 0.001)
        comps, by_vertex = nbs.border_components(info)
        for b in nbs.detect_boundaries(info, comps, by_vertex, nbs.PARAMS):
            path = np.linalg.norm(np.diff(v[b], axis=0), axis=1).sum()
            self.assertGreaterEqual(np.linalg.norm(v[b[-1]] - v[b[0]]), 0.5 * path)

    def test_quadratic_patch_recovers_a_known_surface(self):
        rng = np.random.default_rng(0)
        x, y = rng.uniform(-0.01, 0.01, (2, 200))
        a_true = np.array([3., -1., 2., 0.1, -0.2, 0.005])
        z = nbs.quad(a_true, x, y)
        a = nbs.fit_quadric(np.column_stack((x, y, z)), np.ones(200))
        np.testing.assert_allclose(a, a_true, atol=1e-6)
        n = nbs.quad_normal(a, 0., 0.)
        self.assertAlmostEqual(np.linalg.norm(n), 1.0)
        self.assertLess(n[2], 0)   # points toward the sensor looking along +z (4.13)

    def test_rotation_matches_rodrigues(self):
        R = nbs.rotation(np.array([0., 0., 1.]), np.pi / 2)
        np.testing.assert_allclose(R @ [1., 0., 0.], [0., 1., 0.], atol=1e-12)

    def test_fan_area_of_a_square_hole(self):
        square = np.array([[0, 0, 0], [0.01, 0, 0], [0.01, 0.01, 0], [0, 0.01, 0]], float)
        self.assertAlmostEqual(nbs.fan_area(square, square.mean(axis=0)), 1e-4)


if __name__ == "__main__":
    unittest.main()
