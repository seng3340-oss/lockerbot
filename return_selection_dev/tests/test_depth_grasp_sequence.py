"""실기 시퀀스의 순수 좌표 계산 시험. 장비에는 연결하지 않는다."""

import unittest

from depth_grasp_sequence import (
    GRASP_XY_BOUNDS,
    HOME_DEG,
    OBSERVATION_XY_BOUNDS,
    grasp_geometry,
    width_matches,
)
from lockerbot_return_selection.grasp_calibration import GraspCalibration


class DepthGraspSequenceTests(unittest.TestCase):
    def test_home_uses_new_j6_angle(self):
        self.assertEqual((0., 0., 90., 0., 90., 90.), HOME_DEG)
        self.assertEqual(600., OBSERVATION_XY_BOUNDS[2])
        self.assertEqual(800., GRASP_XY_BOUNDS[2])
        self.assertEqual(OBSERVATION_XY_BOUNDS[1::2], GRASP_XY_BOUNDS[1::2])

    def test_grasp_target_has_eight_millimetres_extra_depth(self):
        projection = {'base_center_xyz_mm': [400., 120., 30.]}
        calibration = GraspCalibration('grip', (0., 0., 0.), 80.)

        result = grasp_geometry(projection, 10., (0., 0., 0.), calibration)

        self.assertEqual(8., result['extra_depth_mm'])
        self.assertEqual(12., result['corrected_center_xyz_mm'][2])
        self.assertEqual(40., result['approach_z_mm'])

    def test_measured_success_width_ranges_are_inclusive(self):
        self.assertTrue(width_matches('candy_can', 48.))
        self.assertTrue(width_matches('candy_can', 52.))
        self.assertFalse(width_matches('candy_can', 47.9))
        self.assertFalse(width_matches('candy_can', 52.1))
        self.assertTrue(width_matches('lip_balm', 26.))
        self.assertTrue(width_matches('lip_balm', 32.))
        self.assertFalse(width_matches('lip_balm', 25.9))
        self.assertFalse(width_matches('lip_balm', 32.1))
        self.assertFalse(width_matches('candy_can', 11.0))


if __name__ == '__main__':
    unittest.main()
