"""lab_card_geometry: colour-free card outline and 3D pose from a synthetic tilted card (no camera)."""

from pathlib import Path
import sys
import unittest

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_card_geometry as geometry

H, W, FX, CX, CY = 480, 848, 600., 424., 240.


def scene(euler=(25., -15., 20.), center=(20., -10., 400.)):
    """A 85.6 x 54 mm card tilted in space, its mask and the matching aligned depth image (mm)."""
    rotation = Rotation.from_euler("xyz", euler, degrees=True)
    corners = np.array([[-42.8, -27., 0.], [42.8, -27., 0.], [42.8, 27., 0.], [-42.8, 27., 0.]])
    points = rotation.apply(corners) + center
    pixels = np.array([[FX * p[0] / p[2] + CX, FX * p[1] / p[2] + CY] for p in points], np.float32)
    mask = np.zeros((H, W), np.uint8)
    cv2.fillPoly(mask, [pixels.astype(np.int32)], 255)
    normal = rotation.apply([0., 0., 1.])
    v, u = np.mgrid[0:H, 0:W]
    ray = np.stack([(u - CX) / FX, (v - CY) / FX, np.ones((H, W))], -1)
    t = (np.asarray(center) @ normal) / (ray @ normal)
    depth = (ray * t[..., None])[..., 2].astype(np.float32)
    depth[(t < 0) | ~np.isfinite(depth)] = 0.
    return mask, depth


class CardGeometryTests(unittest.TestCase):
    def test_a_mask_becomes_a_detection_with_no_colour_fields(self):
        mask, _ = scene()
        detection = geometry.detection_from_mask((H, W, 3), mask)
        self.assertEqual((4, 2), detection["corners"].shape)
        self.assertFalse(detection["ambiguous"])
        self.assertFalse({"mean_lab", "mean_hsv", "dists", "margin", "color_class"} & set(detection))

    def test_empty_or_tiny_masks_are_ignored(self):
        self.assertIsNone(geometry.detection_from_mask((H, W, 3), np.zeros((H, W), np.uint8)))
        tiny = np.zeros((H, W), np.uint8)
        tiny[10:15, 10:15] = 255
        self.assertIsNone(geometry.detection_from_mask((H, W, 3), tiny))

    def test_depth_gives_the_real_card_size_and_tilt_in_millimetres(self):
        mask, depth = scene()
        detection = geometry.detection_from_mask((H, W, 3), mask)
        pose = geometry.card_3d(detection, depth, geometry.Intrinsics(FX, FX, CX, CY))
        self.assertTrue(pose["ok3d"])
        self.assertAlmostEqual(85.6, pose["long_mm"], delta=2.)
        self.assertAlmostEqual(54., pose["short_mm"], delta=2.)
        self.assertTrue(pose["size_ok"])
        np.testing.assert_allclose(pose["center_mm"][2], 400., atol=3.)
        self.assertAlmostEqual(np.linalg.norm(pose["normal"]), 1., places=6)

    def test_missing_depth_is_reported_not_guessed(self):
        mask, depth = scene()
        detection = geometry.detection_from_mask((H, W, 3), mask)
        self.assertFalse(geometry.card_3d(detection, None, geometry.Intrinsics(FX, FX, CX, CY))["ok3d"])
        self.assertFalse(geometry.card_3d(detection, np.zeros_like(depth), geometry.Intrinsics(FX, FX, CX, CY))["ok3d"])

    def test_overlay_draws_without_colour_information(self):
        mask, depth = scene()
        detection = geometry.detection_from_mask((H, W, 3), mask)
        pose = geometry.card_3d(detection, depth, geometry.Intrinsics(FX, FX, CX, CY))
        out = geometry.draw_detections(np.zeros((H, W, 3), np.uint8), [detection], [pose])
        self.assertGreater(int(out.sum()), 0)

    def test_the_lab_code_no_longer_depends_on_the_colour_test_folder(self):
        scripts = Path(__file__).resolve().parents[2] / "scripts"
        for name in ("lab_entry.py", "lab_entry_vision.py", "lockerbot.sh"):
            text = (scripts / name).read_text()
            self.assertNotIn("color_card_test_team_bundle", text, name)
            self.assertNotIn("import card_vision", text, name)
            self.assertNotIn("colors.json", text, name)


if __name__ == "__main__":
    unittest.main()
