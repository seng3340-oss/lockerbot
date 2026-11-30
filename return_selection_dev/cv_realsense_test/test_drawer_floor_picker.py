import copy
import json
import unittest
import numpy as np

from drawer_floor_picker import floor_candidate
from geometry_preview import identity


class FloorPickerTests(unittest.TestCase):
    def setUp(self):
        self.packet = dict(depth_m=np.full((1000, 1000), .4),
            report_json=json.dumps(dict(coordinate_frame='realsense_color_optical_frame',
                camera_timestamp_domain='timestamp_domain.global_time', camera_frame_timestamp_ms=100000,
                observed_at='2026-11-30T00:00:00+00:00')),
            pose_json=json.dumps(dict(tcp_name='grip', source='actual_robot_monitoring',
                robot_motion_enabled=False, robot_state=1,
                received_at_unix=100, flange_pos_mm_zyz_deg=[0, 0, 400, 0, 180, 180])),
            intrinsics_json=json.dumps(dict(fx=1000, fy=1000, ppx=500, ppy=500, coeffs=[0]*5)))
        self.corners = [[701.25, 823.75], [701.25, 176.25], [298.75, 176.25], [298.75, 823.75]]
        self.settings = dict(tcp_name='grip', calibration_confirmed=True, T_flange_color_optical=identity())

    def test_four_clicks_resolve_front_floor_center_without_using_handle_z(self):
        result = floor_candidate(self.packet, self.corners, self.settings, level=1)
        self.assertAlmostEqual(80.5, result['open_front_floor_center_base_mm'][0])
        self.assertAlmostEqual(0, result['open_front_floor_center_base_mm'][2])
        self.assertAlmostEqual(259, result['width_mm']); self.assertAlmostEqual(161, result['depth_mm'])
        self.assertEqual(155, result['opening_command_mm'])
        self.assertFalse(result['floor_anchor_confirmed']); self.assertFalse(result['execution_enabled'])

    def test_wrong_front_order_wrong_size_and_missing_depth_are_rejected(self):
        for corners in (self.corners[2:]+self.corners[:2], [[x/2, y/2] for x, y in self.corners]):
            with self.assertRaises(ValueError): floor_candidate(self.packet, corners, self.settings, level=1)
        self.packet['depth_m'][820:829, 697:706] = 0
        with self.assertRaises(ValueError): floor_candidate(self.packet, self.corners, self.settings, level=1)

    def test_mismatched_pose_or_unknown_transform_is_rejected(self):
        original = self.packet['pose_json']; pose = json.loads(original); pose['received_at_unix'] = 99
        self.packet['pose_json'] = json.dumps(pose)
        with self.assertRaises(ValueError): floor_candidate(self.packet, self.corners, self.settings, level=1)
        self.packet['pose_json'] = original
        self.settings['calibration_confirmed'] = False
        with self.assertRaises(ValueError): floor_candidate(self.packet, self.corners, self.settings, level=1)

    def test_only_original_155mm_command_state_is_supported(self):
        with self.assertRaises(ValueError):
            floor_candidate(self.packet, self.corners, self.settings, level=1, opening_mm=160)


if __name__ == '__main__':
    unittest.main()
