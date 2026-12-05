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
    def scan(self, detections, depth, **kwargs):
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
            return camera.scan_items(robot, np.eye(4), samples=2, finger_opening_mm=55., **kwargs)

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


class TrayCeilingTests(TrayScanTests):
    def thin_key_in_the_air(self, depth_mm=250):
        key = self.key(255)
        depth = np.zeros((240, 320), np.uint16)
        depth[key["mask"] > 0] = depth_mm
        return key, depth

    def test_without_a_ceiling_the_airborne_detection_counts_as_an_item(self):
        key, depth = self.thin_key_in_the_air()
        self.assertEqual(["car_key"], [item.label for item in self.scan([key], depth)])

    def test_with_a_ceiling_the_airborne_detection_is_dropped_and_reported(self):
        key, depth = self.thin_key_in_the_air()
        with patch("builtins.print") as printed:
            self.assertEqual([], self.scan([key], depth, max_base_z_mm=100.))
        self.assertTrue(any("공중" in str(call.args[0]) for call in printed.call_args_list))

    def test_a_real_item_lying_on_the_table_survives_the_ceiling(self):
        key = self.key(196)
        depth = np.zeros((240, 320), np.uint16)
        depth[key["mask"] > 0] = 450
        items = self.scan([key], depth, max_base_z_mm=100.)
        self.assertEqual(["car_key"], [item.label for item in items])

    def test_the_ceiling_follows_the_taught_tray_height(self):
        import lab_entry as lab
        teaching = {"tray_corner_a": {"tcp": [0., 0., 12.]}, "tray_corner_b": {"tcp": [1., 1., 20.]}}
        self.assertEqual(12. + lab.TRAY_ITEM_MAX_HEIGHT_MM, lab.tray_ceiling(teaching))

