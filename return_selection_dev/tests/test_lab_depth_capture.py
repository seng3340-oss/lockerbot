"""실물 없이 물품·주변 바닥 깊이와 오류 시 캡처 자료 보존을 확인한다."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from lab_depth_capture import save_depth_capture


class DepthCaptureTests(unittest.TestCase):
    def save(self, *, invalid=False):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        image = np.full((100, 120, 3), 80, np.uint8)
        depth = np.full((100, 120), 300., np.float32)
        mask = np.zeros((100, 120), np.uint8)
        mask[35:65, 45:75] = 255
        depth[mask > 0] = 280.
        if invalid:
            depth[:] = 0
        intr = SimpleNamespace(fx=100., fy=100., cx=60., cy=50.)
        detection = dict(label="ear_phone_case", confidence=.9, mask=mask, status="usable")
        capture = dict(image=image, depth=depth, intr=intr, flange=[0.] * 6, detections=[detection])
        floor = dict(pixels=[[5, 5], [115, 5], [115, 95], [5, 95]])
        transform = lambda p, *_: np.asarray(p) * [-1., 1., -1.] + [0., 0., 300.]
        folder = save_depth_capture([capture], [], floor, np.eye(4), transform,
                                    error="스캔 중단", root=directory.name)
        return folder, json.loads((folder / "summary.json").read_text())

    def test_saves_images_raw_depth_and_individual_floor_comparison(self):
        folder, summary = self.save()
        item = summary["frames"][0]["items"][0]
        self.assertAlmostEqual(20., item["surface_minus_ring_median_mm"])
        self.assertEqual([300., 300., 300.], item["surrounding_floor"]["camera_depth_p10_p50_p90_mm"])
        self.assertEqual("스캔 중단", summary["error"])
        self.assertEqual((100, 120, 3), cv2.imread(str(folder / "frame_01_rgb.png")).shape)
        self.assertTrue((folder / "frame_01_annotated.png").is_file())
        with np.load(folder / "frame_01_depth.npz", allow_pickle=False) as raw:
            self.assertEqual(280., raw["depth_mm"][50, 60])
            self.assertEqual(1, raw["mask_0"][50, 60])

    def test_no_depth_remains_missing_instead_of_creating_a_floor_height(self):
        _, summary = self.save(invalid=True)
        item = summary["frames"][0]["items"][0]
        self.assertEqual(0, item["surface"]["valid_pixels"])
        self.assertNotIn("surface_minus_ring_median_mm", item)


if __name__ == "__main__":
    unittest.main()
