"""Replay ordering for the offline RViz experiment."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from unknown_object_sim.replay import build_timeline, sample
except ModuleNotFoundError as error:
    if error.name != "open3d":
        raise
    raise unittest.SkipTest("가상 재생의 Open3D 의존성이 설치되어 있지 않습니다.") from error


def frame(kind, t, joint):
    return SimpleNamespace(kind=kind, t=t, q_true_deg=np.full(6, joint, dtype=float))


class ReplayTests(unittest.TestCase):
    def test_capture_order_is_preserved_and_arm_interpolates_between_frames(self):
        frames = [frame("overview", 0, 0), frame("orbit", 0, 10),
                  frame("orbit", 0.5, 20), frame("extra", 1.5, 30)]
        steps = build_timeline(frames)
        captures = [step for step in steps if step.frame is not None]
        self.assertEqual([step.frame for step in captures], frames)
        self.assertTrue(all(a.time < b.time for a, b in zip(steps, steps[1:])))
        start, end = captures[1:3]
        _, q, _ = sample(steps, (start.time + end.time) / 2)
        np.testing.assert_allclose(q, 15)

    def test_object_moves_with_gripper_only_after_closing_and_until_release(self):
        selected = SimpleNamespace(open_width_m=0.07, grip_width_m=0.04)
        planned = SimpleNamespace(success=True, joint_paths={
            "approach_down": [np.zeros(6), np.full(6, 5.)],
            "lift": [np.full(6, 5.), np.full(6, 6.)],
            "lower": [np.full(6, 6.), np.full(6, 7.)],
            "release_retreat": [np.full(6, 7.), np.full(6, 8.)],
        })
        steps = build_timeline([frame("overview", 0, 0)], selected, planned)
        states = [step.object_state for step in steps]
        self.assertLess(states.index("tray"), states.index("held"))
        self.assertLess(states.index("held"), states.index("placed"))
        self.assertEqual(steps[-1].object_state, "placed")
        self.assertEqual(steps[-1].width_m, selected.open_width_m)
        planned.success = False
        self.assertTrue(all(step.object_state == "tray" for step in build_timeline(
            [frame("overview", 0, 0)], selected, planned)))
