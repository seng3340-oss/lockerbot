"""Targeted checks of the RG2 grasp planner and the zone placement gates (synthetic clouds, no ROS, no hardware)."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from unknown_object_sim import collision as col, geometry as geo, grasp, pipeline, place, robot as rb, scene
except ModuleNotFoundError as error:
    if error.name not in {"open3d", "cv2"}:
        raise
    raise unittest.SkipTest(f"가상 실험에 필요한 패키지가 없습니다. {error.name}") from error


def fake_scanner(placements=()):
    workcell = scene.Workcell()
    return SimpleNamespace(
        workcell=workcell, geometry=rb.RobotGeometry(), cal=pipeline.make_calibration(1), floor_plane=(np.array([0., 0., 1.]), -workcell.tray_top_z),
        world_planner=col.workcell_world(workcell), q_current=None, registered=[],
        world=pipeline.World(workcell, list(placements)))


def box_cloud(size, center_xy, floor_z):
    mesh = geo.box_mesh(size, center=(center_xy[0], center_xy[1], floor_z + size[2] / 2.))
    mesh.compute_triangle_normals()
    pts = geo.sample_surface(mesh, 6000, 1)
    import open3d as o3d
    ans = o3d.t.geometry.RaycastingScene()
    ans.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    ids = ans.compute_closest_points(o3d.core.Tensor(pts.astype(np.float32)))["primitive_ids"].numpy()
    keep = pts[:, 2] > floor_z + 0.003
    return pts[keep], np.asarray(mesh.triangle_normals)[ids][keep], mesh


class PadAreaTests(unittest.TestCase):
    def test_contact_area_never_exceeds_the_physical_pad(self):
        full = grasp.cells_area(np.repeat(np.arange(7), 5), np.tile(np.arange(5), 7))
        self.assertAlmostEqual(full, grasp.PAD_WIDTH_M * grasp.PAD_HEIGHT_M, places=9)

    def test_tcp_rotation_is_the_flange_rotation(self):
        T = grasp.flange_for_grasp((0.5, 0.1), np.radians(30.), 0.03, 0.04)
        tcp = grasp.tcp_pose_from_flange(T)
        np.testing.assert_allclose(tcp[:3, :3], T[:3, :3])
        np.testing.assert_allclose(tcp[:3, 2], [0., 0., -1.])
        self.assertAlmostEqual(np.linalg.norm(tcp[:3, 3] - T[:3, 3]), 0.2503, delta=0.005)


class GraspPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scanner = fake_scanner()

    def test_box_gets_a_two_pad_grasp_with_real_contact(self):
        pts, nrm, mesh = box_cloud((0.040, 0.030, 0.022), (0.62, 0.16), self.scanner.workcell.tray_top_z)
        stats = {}
        result = grasp.plan_grasp(self.scanner, pts, nrm, stats)
        self.assertIsNotNone(result, stats)
        self.assertGreaterEqual(min(result.area_left_m2, result.area_right_m2), grasp.MIN_PAD_AREA_M2)
        self.assertLessEqual(max(result.area_left_m2, result.area_right_m2), grasp.PAD_WIDTH_M * grasp.PAD_HEIGHT_M + 1e-9)
        self.assertLess(result.grip_width_m, result.open_width_m)
        audit = grasp.audit_against_truth(self.scanner, result, mesh)
        self.assertTrue(audit["passed"], audit)

    def test_object_wider_than_the_aperture_is_a_reported_no_grasp(self):
        pts, nrm, _ = box_cloud((0.130, 0.130, 0.030), (0.62, 0.16), self.scanner.workcell.tray_top_z)
        stats = {}
        self.assertIsNone(grasp.plan_grasp(self.scanner, pts, nrm, stats))
        self.assertIn("WIDTH_OUT_OF_APERTURE", stats["rejections"])

    def test_tall_noisy_cylinder_finds_upper_collision_free_grasp(self):
        rng = np.random.default_rng(0)
        theta = rng.uniform(0.0, 2.0 * np.pi, 1800)
        floor_z = self.scanner.workcell.tray_top_z
        z = floor_z + rng.uniform(0.005, 0.095, 1800)
        radius = 0.017 + rng.normal(0.0, 0.0025, len(theta))
        pts = np.column_stack((0.37 + radius * np.cos(theta), radius * np.sin(theta), z))
        nrm = np.column_stack((np.cos(theta), np.sin(theta), np.zeros_like(theta)))
        stats = {}
        result = grasp.plan_grasp(self.scanner, pts, nrm, stats)
        self.assertIsNotNone(result, stats)
        self.assertGreaterEqual(result.pad_bottom_z - floor_z, 0.040)
        self.assertTrue(0.028 <= result.grip_width_m <= 0.044)


class ZoneGateTests(unittest.TestCase):
    def test_zone_is_on_the_support_and_clear_of_the_drawer_operations(self):
        gates = place.zone_gates(fake_scanner())
        self.assertTrue(gates["passed"], gates)
        self.assertGreaterEqual(gates["zone_to_drawer_sweep_gap_mm"], 60)
        self.assertGreaterEqual(gates["zone_to_recorded_drawer_program_robot_gap_mm"], 50)

    def test_a_zone_inside_the_drawer_sweep_fails_the_gate(self):
        scanner = fake_scanner()
        scanner.workcell.zone = scene.Zone(0.02, 0.15, -0.55, -0.40, -0.10)
        self.assertFalse(place.zone_gates(scanner)["passed"])


if __name__ == "__main__":
    unittest.main()
