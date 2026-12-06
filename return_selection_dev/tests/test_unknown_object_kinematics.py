"""The IK speed-ups must not change the kinematics: cached FK, analytic Jacobian, reach pre-filter."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from scipy.spatial.transform import Rotation
    from unknown_object_sim import geometry, robot
except ModuleNotFoundError as error:
    if error.name not in {"open3d", "cv2", "scipy"}:
        raise
    raise unittest.SkipTest(f"가상 실험에 필요한 패키지가 없습니다. {error.name}") from error


def reference_flange(q_deg):
    """The original per-call construction of the chain."""
    pose = np.eye(4)
    for index, (xyz, rpy) in enumerate(robot._arm._CHAIN):
        pose = pose @ geometry.make_transform(Rotation.from_euler("xyz", rpy).as_matrix(), xyz)
        a = np.radians(q_deg[index])
        pose = pose @ geometry.make_transform(np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]))
    return pose


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(0)
        limits = robot.JOINT_LIMITS_DEG
        self.qs = rng.uniform(limits[:, 0], limits[:, 1], (200, 6))

    def test_cached_fk_matches_the_original_chain(self):
        for q in self.qs:
            np.testing.assert_allclose(robot.flange_pose(q), reference_flange(q), atol=1e-12)

    def test_reach_bound_never_rejects_a_reachable_pose(self):
        for q in self.qs:
            self.assertTrue(robot.maybe_reachable(robot.flange_pose(q)))
        far = np.eye(4)
        far[:3, 3] = robot.SHOULDER_M + [robot.REACH_MAX_M + 0.01, 0, 0]
        self.assertFalse(robot.maybe_reachable(far))

    def test_ik_recovers_poses_within_tolerance(self):
        rng = np.random.default_rng(1)
        solved = 0
        for q in self.qs[:40]:
            target = robot.flange_pose(q)
            result = robot.solve_ik(target, [q + rng.normal(0, 10, 6), *robot.HOME_SEEDS_DEG])
            if result is None:
                continue
            solved += 1
            self.assertLessEqual(result[1], 0.3)
            np.testing.assert_allclose(robot.flange_pose(result[0])[:3, 3], target[:3, 3], atol=4e-4)
        self.assertGreaterEqual(solved, 38)


if __name__ == "__main__":
    unittest.main()
