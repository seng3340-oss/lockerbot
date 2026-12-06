"""공간 색인/검사 재사용이 장애물을 누락하지 않는지 합성 점으로 검증한다."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "scripts"), str(Path(__file__).resolve().parent)]
import lab_tray_grasp as grasp
from lab_tray_types import TrayUncertain, TrayReobserve
from lab_tray_overlap import analyze_overlap
from test_lab_tray_overlap import surface, scene
from lab_entry import item_grasp_depth


class SpatialIndexTests(unittest.TestCase):
    def test_rotated_inflated_boxes_keep_all_original_obstacle_points(self):
        rng = np.random.default_rng(17)
        cloud = rng.uniform(-100., 100., (5000, 3))
        for _ in range(30):
            rotation = Rotation.random(random_state=rng).as_matrix()
            center = rng.uniform(-20., 20., 3)
            half = rng.uniform(1., 40., 3)
            padding = 3.
            # 회전한 여유 상자의 경계점은 잘못된 BASE 축 여유 계산에서 빠지기 쉽다.
            edge = center + rotation @ (half + padding)
            points = np.vstack((cloud, edge))
            corners = grasp.box_corners(-half, half) @ rotation.T + center
            world_padding = padding * np.abs(rotation).sum(axis=1)
            index = grasp._ObstacleIndex(points)
            near = index.near(center, np.linalg.norm(half + padding),
                              corners.min(axis=0) - world_padding, corners.max(axis=0) + world_padding)
            local = (points - center) @ rotation
            expected = points[(np.abs(local) <= half + padding + 1e-9).all(axis=1)]
            self.assertTrue(set(map(tuple, expected)) <= set(map(tuple, near)))
            self.assertIn(tuple(edge), set(map(tuple, near)))

    def test_small_obstacle_is_not_rounded_or_downsampled_away(self):
        point = np.array([[.001, .001, .001]])
        index = grasp._ObstacleIndex(point)
        np.testing.assert_array_equal(point, index.near(np.zeros(3), 1., -np.ones(3), np.ones(3)))


class ClearanceReuseTests(unittest.TestCase):
    def setUp(self):
        self.upper = surface("lip_balm", (150., 150., 35.))
        self.observation = scene(surface(), self.upper)
        self.analysis = analyze_overlap(self.observation, 0.)
        self.plan = grasp.make_grasp_plan(self.analysis.poses[self.upper.label], [0., 180., 0.], 42., -10., item_grasp_depth)
        self.geometry = grasp.RG2Geometry()

    def check(self, *, observation=None, plan=None, **kwargs):
        return grasp.check_grasp_clearance(plan or self.plan, observation or self.observation,
                                            self.analysis, 0., self.geometry, **kwargs)

    def test_same_snapshot_and_plan_reuse_only_completed_segments(self):
        certificate = self.check()
        start = [*self.plan.approach[:2], self.plan.approach[2] + 10., *self.plan.approach[3:]]
        with patch.object(grasp, "sample_path", wraps=grasp.sample_path) as paths:
            self.check(validated=certificate, entry_poses=[start, self.plan.approach])
        self.assertEqual(1, paths.call_count)  # 접근 경로 검사만. 파지 이후 3구간은 완료 표식 사용.

    def test_new_snapshot_requires_full_recheck(self):
        certificate = self.check()
        fresh = replace(self.observation, observed_at=99.)
        plan = replace(self.plan, observation_time=99.)
        with patch.object(grasp, "sample_path", wraps=grasp.sample_path) as paths:
            self.check(observation=fresh, plan=plan, validated=certificate)
        self.assertEqual(3, paths.call_count)

    def test_changed_plan_requires_full_recheck(self):
        certificate = self.check()
        plan = replace(self.plan, opening_mm=self.plan.opening_mm + 1.)
        with patch.object(grasp, "sample_path", wraps=grasp.sample_path) as paths:
            self.check(plan=plan, validated=certificate)
        self.assertEqual(3, paths.call_count)

    def test_changed_point_array_invalidates_old_certificate(self):
        certificate = self.check()
        _, r, t, low, high = list(self.geometry.boxes(self.plan.opening_mm))[0]
        rotation = Rotation.from_euler("ZYZ", self.plan.pick[3:], degrees=True)
        self.observation.points[-1] = rotation.apply(r @ ((low + high) / 2.) + t) + self.plan.pick[:3]
        with self.assertRaises(TrayUncertain):
            self.check(validated=certificate)

    def test_cached_grasp_still_checks_new_approach_obstacle(self):
        start = np.array(self.plan.approach)
        start[:3] += [100., 0., 150.]
        _, r, t, low, high = list(self.geometry.boxes(self.plan.opening_mm))[0]
        point = Rotation.from_euler("ZYZ", start[3:], degrees=True).apply(r @ ((low + high) / 2.) + t) + start[:3]
        observation = replace(self.observation, points=np.vstack((self.observation.points, point)),
                              point_labels=np.concatenate((self.observation.point_labels, ["obstacle"])))
        certificate = self.check(observation=observation)
        with self.assertRaises(TrayUncertain):
            self.check(observation=observation, validated=certificate, entry_poses=[start, self.plan.approach])

    def test_old_plan_cannot_be_used_with_new_observation(self):
        with self.assertRaises(TrayReobserve):
            self.check(observation=replace(self.observation, observed_at=99.))

    def test_indexed_and_exhaustive_checks_agree(self):
        cases = [self.observation]
        for offset in ([0., 0., 200.], [0., 0., 50.], [100., 100., 100.], [15., 0., 0.]):
            points = np.vstack((self.observation.points, np.asarray(self.plan.pick[:3]) + offset))
            cases.append(replace(self.observation, points=points,
                                 point_labels=np.concatenate((self.observation.point_labels, ["obstacle"]))))
        def result(observation):
            try:
                self.check(observation=observation)
                return True
            except TrayUncertain:
                return False
        for observation in cases:
            expected = result(observation)
            with patch.object(grasp._ObstacleIndex, "near", lambda index, *args: index.points):
                exhaustive = result(observation)
            self.assertEqual(exhaustive, expected)

    def test_gripper_envelopes_are_cached_and_read_only(self):
        first = self.geometry.envelopes(40.)
        self.assertIs(first, self.geometry.envelopes(40.))
        self.assertIsNot(first, self.geometry.envelopes(62.))
        self.assertFalse(first[0][1].flags.writeable)


if __name__ == "__main__":
    unittest.main()
