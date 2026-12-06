"""Regression checks for the offline unknown-object camera and geometry path."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from unknown_object_sim import collision, fusion, geometry, objects, orbit, perception, render, robot, scene
except ModuleNotFoundError as error:
    if error.name not in {"open3d", "cv2"}:
        raise
    raise unittest.SkipTest(f"가상 실험에 필요한 패키지가 없습니다. {error.name}") from error


class UnknownObjectOrbitTests(unittest.TestCase):
    def test_tsdf_mesh_leaves_an_unobserved_region_open(self):
        volume = fusion.TsdfFusion(robot.CameraModel(), [0.30, 0, 0.02], .06,
                                   (np.array([0., 0., 1.]), 0.))
        x, y, z = volume.centers.T
        volume.sdf[:] = np.clip((z - .018) / volume.trunc, -1., 1.)
        volume.weight[volume.inside & (x >= .30) & (y > -.025) & (y < .025)] = 1.
        vertices, faces = volume.object_mesh()
        self.assertGreater(len(faces), 0)
        self.assertTrue(np.all(vertices[:, 0] >= .30))
        np.testing.assert_allclose(vertices[:, 2], .018, atol=1e-6)
        self.assertLess(faces.max(), len(vertices))

    def test_estimated_fill_closes_unseen_sides_and_marks_them(self):
        # a 30 mm cube whose top was measured but whose sides were never seen
        volume = fusion.TsdfFusion(robot.CameraModel(), [0.30, 0, 0.02], .05, (np.array([0., 0., 1.]), 0.))
        x, y, z = volume.centers.T
        inside_box = (np.abs(x - .30) < .015) & (np.abs(y) < .015) & (z < .03)
        volume.sdf[:] = np.where(inside_box, -1., 1.)
        top = (np.abs(x - .30) < .015) & (np.abs(y) < .015) & (np.abs(z - .03) < .006)
        volume.sdf[top] = np.clip((z[top] - .03) / volume.trunc, -1., 1.)
        volume.weight[top] = 1.
        raw_v, raw_f = volume.object_mesh()
        vertices, faces, estimated = volume.filled_mesh()
        self.assertGreater(len(raw_f), 0)
        self.assertEqual(len(estimated), len(faces))
        self.assertGreater(len(faces), len(raw_f))
        self.assertTrue(estimated.any())
        side = vertices[faces[estimated]].mean(axis=1)
        # the guesses are the unseen sides (the 4 mm envelope margin may add a thin lip at the measured rim)
        self.assertTrue(np.all(side[:, 2] < .03 + .004 + volume.voxel))
        self.assertLess(side[:, 2].min(), .01)          # the fill runs down to the tray
        self.assertTrue(np.all(np.abs(vertices[:, 0] - .30) < .015 + .006))  # no phantom blobs outside the envelope

    def test_signed_distance_stays_negative_inside_overlapping_fixtures(self):
        world = collision.MeshWorld({
            "a": geometry.box_mesh([2, 2, 2]),
            "b": geometry.box_mesh([2, 2, 2], [0.5, 0, 0]),
        })
        points = np.array([[0.2, 0.1, 0.2], [-0.8, 0.1, 0.2], [2.0, 0.1, 0.1]])
        assert (world.distance(points) < 0).tolist() == [True, True, False]


    def test_rendered_depth_reconstructs_surface_above_tray(self):
        camera = robot.CameraModel().scaled(0.25)
        center = np.array([0.65, 0.16, 0.039])
        pose = orbit.camera_pose(center, 180, 30, 0.34, 0)
        meshes = {
            "tray": geometry.box_mesh([0.22, 0.18, 0.024], [0.65, 0.16, 0.012]),
            "object": geometry.box_mesh([0.04, 0.04, 0.03], center),
        }
        frame = render.DepthRenderer(camera).render(pose, meshes, noisy=False)
        volume = fusion.TsdfFusion(camera, center, 0.06, (np.array([0, 0, 1]), -0.024))
        volume.integrate(frame.depth_mm, pose)
        points, _ = volume.object_cloud()
        assert len(points) > 100
        assert np.any(np.abs(points[:, 2] - 0.054) < 0.003)
        assert np.all(points[:, 2] > 0.027)


    def test_camera_pose_keeps_aim_as_tool_orbit_radius_changes(self):
        center = np.array([0.65, 0.16, 0.04])
        mount = robot.load_hand_eye()
        roll = orbit.inboard_roll(center, 35, 0.42, mount)
        inboard = orbit.camera_pose(center, 180, 35, 0.42, roll)
        opposite = orbit.camera_pose(center, 180, 35, 0.42, roll + 180)
        tcp = [orbit.tcp_from_flange(orbit.flange_from_camera(view, mount)) for view in (inboard, opposite)]
        np.testing.assert_allclose(inboard[:3, 3], opposite[:3, 3])
        np.testing.assert_allclose(inboard[:3, 3] + 0.42 * inboard[:3, 2], center)
        radii = [np.linalg.norm(pose[:2, 3] - center[:2]) for pose in tcp]
        assert radii[0] < 0.05 < radii[1]


    def test_placement_rectangle_is_on_spare_side_of_original_drawer_table(self):
        taught = np.array([[455.503, -535.109, -19.099], [328.784, -534.701, -18.920],
                           [328.907, -409.548, -19.873], [453.017, -410.305, -21.091]])
        fixture = json.loads(scene.FIXTURE.read_text())
        fixture["placement_zone"]["teaching_file"] = "teaching.json"
        with TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "teaching.json").write_text(json.dumps({"tcp_name": "grip", "corners_base_mm": taught.tolist()}))
            (path / "fixture.json").write_text(json.dumps(fixture))
            workcell = scene.Workcell(path / "fixture.json")
        zone = workcell.zone
        taught /= 1000.
        np.testing.assert_allclose(zone.corners_xy(), taught[:, :2])
        np.testing.assert_allclose(zone.z, taught[:, 2].mean())
        assert not zone.contains_xy([[zone.x_max - 0.0001, zone.y_max - 0.0001]])[0]
        plate = workcell.zone_mesh()
        assert plate.is_watertight()
        np.testing.assert_allclose(np.asarray(plate.vertices)[4:, 2], zone.z)
        np.testing.assert_allclose(plate.get_min_bound()[2], zone.z - 0.015)
        support_center, support_size, _ = workcell.boxes()["locker_support"]
        np.testing.assert_allclose(support_center[2] + support_size[2] / 2, plate.get_min_bound()[2])
        np.testing.assert_allclose(support_center[2] - support_size[2] / 2, -0.96)
        cabinet_center, cabinet_size, _ = workcell.boxes()["locker_cabinet"]
        np.testing.assert_allclose(cabinet_center[2] - cabinet_size[2] / 2, workcell.support_top_z)
        assert np.all(zone.corners_xy() >= workcell.support_xy_min)
        assert np.all(zone.corners_xy() <= workcell.support_xy_max)
        assert zone.x_min > workcell.drawer_sweep_xy()[1]


    def test_mock_registered_detection_leaves_other_depth_cluster_unknown(self):
        workcell = scene.Workcell()
        camera = robot.CameraModel().scaled(0.5)
        cx, cy = workcell.tray_center[:2]
        pose = orbit.camera_pose([cx, cy, workcell.tray_top_z], 0, 0, 0.42, 0)
        known = objects.registered_item("lip_balm").placed_mesh(cx - 0.06, cy, workcell.tray_top_z, 0)
        unknown = objects.generate_object("pebble", 7).placed_mesh(cx + 0.05, cy + 0.01, workcell.tray_top_z, 0)
        meshes = {**workcell.box_meshes(groups={"tray"}), "known": known, "unknown": unknown}
        frame = render.DepthRenderer(camera).render(pose, meshes, noisy=False)
        x0, y0 = workcell.tray_xy_min
        x1, y1 = workcell.tray_xy_max
        polygon = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
        detector = perception.MockRegisteredDetector([("lip_balm", known)])
        detection = perception.find_candidates(frame.depth_mm, camera, pose, polygon, workcell.tray_top_z, detector=detector)
        assert sorted(candidate.label for candidate in detection.candidates) == ["UNKNOWN", "lip_balm"]
