"""TCP 회전에 종속된 카메라→파지점 보정의 순수 계산 시험."""

import math
import unittest

from _support import DEV_ROOT
from lockerbot_return_selection.grasp_calibration import (
    GraspCalibration, base_offset_from_tcp_local, load_grasp_calibration,
    tcp_local_from_base_offset,
)


class GraspCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.reference = (86.19696044921875, -179.91355895996094, 91.14067840576172)
        self.measured = (0., -10., -10.)

    def test_reference_measurement_round_trips(self):
        local = tcp_local_from_base_offset(self.reference, self.measured)
        self.assertAlmostEqual(-.8614707554, local[0], places=8)
        self.assertAlmostEqual(-9.9477031461, local[1], places=8)
        self.assertAlmostEqual(10.0150421994, local[2], places=8)
        restored = base_offset_from_tcp_local(self.reference, local)
        self.assertLess(math.dist(self.measured, restored), 1e-9)

    def test_offset_rotates_with_current_tcp_instead_of_staying_in_base(self):
        # TCP가 BASE와 같은 자세일 때 로컬 보정은 그대로 적용된다.
        calibration = GraspCalibration('grip', (10., 0., -2.), 80.)
        self.assertEqual((10., 0., -2.), calibration.base_offset((0., 0., 0.)))
        # TCP를 BASE Z축으로 90도 회전하면 로컬 +X가 BASE +Y로 회전한다.
        rotated = calibration.base_offset((90., 0., 0.))
        self.assertAlmostEqual(0., rotated[0], places=9)
        self.assertAlmostEqual(10., rotated[1], places=9)
        self.assertAlmostEqual(-2., rotated[2], places=9)

    def test_corrected_point_uses_current_orientation(self):
        calibration = GraspCalibration('grip', (10., 0., -2.), 80.)
        corrected = calibration.corrected_xyz((400., 120., 30.), (90., 0., 0.))
        self.assertAlmostEqual(400., corrected[0], places=9)
        self.assertAlmostEqual(130., corrected[1], places=9)
        self.assertAlmostEqual(28., corrected[2], places=9)

    def test_field_calibration_loads_and_reproduces_reference(self):
        calibration = load_grasp_calibration(DEV_ROOT / 'config/grasp_calibration.json')
        self.assertEqual('grip', calibration.tcp_name)
        self.assertEqual(80., calibration.gripper_open_width_mm)
        home = (89.07999420166016, -179.91342163085938, 89.17466735839844)
        expected = (-1.1552103910366682, -9.964233232745718, -10.000019329982987)
        self.assertLess(math.dist(expected, calibration.base_offset(home)), .01)


if __name__ == '__main__':
    unittest.main()
