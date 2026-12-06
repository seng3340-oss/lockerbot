"""Web workflow state regressions for the local scan simulator."""

from pathlib import Path
import sys
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from unknown_object_sim.web import ScanBusy, ScanSession
except ModuleNotFoundError as error:
    if error.name not in {"open3d", "cv2", "plotly"}:
        raise
    raise unittest.SkipTest(f"가상 스캔 의존성이 없습니다. {error.name}") from error


class ScanSessionTests(unittest.TestCase):
    def test_scan_waits_for_motion_before_capturing_depth(self):
        reached = Event()
        arrived = Event()
        positions = []

        def move(joints, phase, duration):
            positions.append((tuple(joints), phase, duration))
            if phase == "orbit":
                reached.set()
                if not arrived.wait(timeout=4):
                    raise TimeoutError("virtual arm did not reach the capture pose")

        session = ScanSession(seed=7, shape="pebble", on_move=move)
        self.assertEqual(positions, [])
        self.assertIsNone(session.display_state()[2])
        session.start_scan()
        try:
            self.assertTrue(reached.wait(timeout=90))  # orbit IK planning alone takes ~20 s
            _, state, frame, points = session.display_state()
            self.assertEqual((state["status"], frame.kind), ("scanning", "overview"))
            self.assertEqual(positions[0][1], "overview")
            self.assertTrue(np.array_equal(frame.q_true_deg, positions[0][0]))
            self.assertEqual(len(points), len(state["cloud"]))
        finally:
            arrived.set()
            session.worker.join(timeout=180)  # a full scan takes ~45 s; slower under load
        self.assertEqual(session.snapshot()["status"], "complete")
        self.assertGreater(len(session.snapshot()["surface"]["triangles"]), 0)
        filled = session.snapshot()["filled"]
        self.assertEqual(len(filled["estimated"]), len(filled["triangles"]))
        self.assertTrue(any(phase == "orbit" and duration for _, phase, duration in positions))
        self.assertEqual(positions[-1][1], "returning")
        np.testing.assert_array_equal(positions[-1][0], positions[0][0])
        last_capture = next(joints for joints, phase, _ in reversed(positions) if phase != "returning")
        np.testing.assert_array_equal(session.display_state()[2].q_true_deg, last_capture)

    def test_creation_does_not_scan_and_progress_uses_the_previewed_object(self):
        session = ScanSession(seed=7, shape="pebble")
        initial = session.snapshot()
        self.assertEqual(initial["status"], "ready")
        self.assertTrue(initial["object"]["vertices"])
        self.assertEqual(initial["cloud"], [])

        waiting, resume = Event(), Event()

        def run(shape, seed, config, *, scan_only, world, on_progress):
            self.assertEqual((shape, seed, scan_only), ("pebble", 7, True))
            points = np.array([[world.placements[0].x, world.placements[0].y, world.workcell.tray_top_z + 0.02]])
            on_progress("orbit", 1, points)
            waiting.set()
            resume.wait(timeout=3)
            return None, {"status": "SCAN_RECORDED", "final_coverage": {"coverage": 0.65}}, points, None, None

        with patch("unknown_object_sim.web.experiment.run", side_effect=run):
            session.start_scan()
            self.addCleanup(resume.set)
            self.assertTrue(waiting.wait(timeout=3))
            active = session.snapshot()
            self.assertEqual(active["frames"], 1)
            self.assertEqual(active["object"], initial["object"])
            self.assertEqual(active["cloud"], [[0.0, 0.0, 20.0]])
            with self.assertRaises(ScanBusy):
                session.new_object()
            with self.assertRaises(ScanBusy):
                session.start_scan()
            resume.set()
            session.worker.join(timeout=3)
        self.assertEqual(session.snapshot()["status"], "complete")
        session.new_object()
        new = session.snapshot()
        self.assertNotEqual(new["seed"], initial["seed"])
        self.assertEqual((new["status"], new["frames"], new["cloud"]), ("ready", 0, []))
        self.assertIsNone(new["surface"])
