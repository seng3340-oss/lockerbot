"""Tray scanning with the robot's own fingers in the camera view."""

from pathlib import Path
import sys
from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker")]
import lab_entry_vision as vision
import track_card


class TrayScanTests(unittest.TestCase):
    def scan(self, detections, depth):
        camera = object.__new__(vision.LabVision)
        camera._lock = RLock()
        camera._source = SimpleNamespace(intr=SimpleNamespace(cx=160., cy=120., fx=225., fy=225.))
        camera._closed = False
        camera._preview = Mock()
        camera._item_model = SimpleNamespace(names={0: "car_key"})
        camera._imgsz, camera._device = 640, None
        camera._tracker = track_card
        camera._read = lambda: (np.zeros((*depth.shape, 3), np.uint8), depth)
        robot = Mock()
        robot.flange.return_value = [0., 0., 500., 0., 180., 0.]
        robot.tcp.return_value = ([0., 0., 250., 0., 180., 0.], 0)
        with patch.object(vision, "_predict", return_value=detections):
            return camera.scan_items(robot, np.eye(4), samples=2, finger_opening_mm=55.)

    @staticmethod
    def key(x):
        mask = np.zeros((240, 320), np.uint8)
        cv2.rectangle(mask, (x - 7, 113), (x + 7, 127), 255, -1)
        return {"label": "car_key", "conf": .9, "mask": mask}

    def test_both_finger_detections_are_excluded_before_the_missing_depth_error(self):
        depth = np.zeros((240, 320), np.uint16)
        self.assertEqual([], self.scan([self.key(124), self.key(196)], depth))

    def test_a_real_key_with_farther_depth_still_counts_at_the_same_image_location(self):
        depth = np.zeros((240, 320), np.uint16)
        key = self.key(196)
        depth[key["mask"] > 0] = 420
        items = self.scan([self.key(124), key], depth)
        self.assertEqual(["car_key"], [item.label for item in items])
        self.assertAlmostEqual(80., items[0].xyz[2])

    def test_a_missing_depth_item_outside_the_fingers_still_fails(self):
        depth = np.zeros((240, 320), np.uint16)
        with self.assertRaisesRegex(vision.LabVisionError, "depth is unusable"):
            self.scan([self.key(255)], depth)
