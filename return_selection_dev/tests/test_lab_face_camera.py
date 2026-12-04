"""--face-camera: faces from a separate webcam, badge / items / drawers stay on the RealSense."""

from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry_vision as lev  # noqa: E402


class FaceCameraTests(unittest.TestCase):
    def vision(self, spec):
        vision = lev.LabVision.__new__(lev.LabVision)
        vision._face_camera_spec, vision._closed, vision._source = spec, False, object()
        vision._face_test = types.SimpleNamespace(UNKNOWN="Unknown")
        vision._lock = __import__("threading").Lock()
        vision._preview = lambda *a, **k: None
        return vision

    def test_numbers_and_device_paths_are_used_as_given(self):
        self.assertEqual(0, lev.LabVision._webcam_source("0"))
        self.assertEqual("/dev/video4", lev.LabVision._webcam_source("/dev/video4"))

    def test_without_a_face_camera_faces_come_from_the_realsense(self):
        vision = self.vision(None)
        image = np.zeros((4, 4, 3), np.uint8)
        with patch.object(lev.LabVision, "_read", return_value=(image, None)) as read:
            self.assertIs(image, vision._read_face())
        read.assert_called_once()

    def test_get_face_reads_the_face_camera_not_the_realsense(self):
        vision = self.vision("C270")
        face = {"name": "soeun", "score": 0.9, "bbox": [0, 0, 100, 100]}
        with patch.object(lev.LabVision, "_read_face", return_value=np.zeros((4, 4, 3), np.uint8)) as webcam, \
                patch.object(lev.LabVision, "_read", side_effect=AssertionError("RealSense used for faces")), \
                patch.object(lev.LabVision, "_analyze_faces", return_value=[face]):
            self.assertEqual("soeun", vision.get_face(timeout=5.))
        self.assertGreaterEqual(webcam.call_count, 3)  # three agreeing frames, all from the webcam


if __name__ == "__main__":
    unittest.main()
