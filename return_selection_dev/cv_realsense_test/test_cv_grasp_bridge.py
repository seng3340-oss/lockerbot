"""현재 마스크·깊이·촬영 자세로 목표를 만들고 잘못된 관측을 거절하는 시험."""
import copy
import json
import unittest
import numpy as np

from cv_grasp_bridge import estimate, packet_geometry, surface_from_pixels, transform_id, validate_camera_checks


def fixture(object_present=True):
    settings = dict(calibration_confirmed=True, T_flange_color_optical=np.eye(4).tolist())
    report = dict(coordinate_frame='realsense_color_optical_frame', camera_timestamp_domain='timestamp_domain.global_time',
                  camera_frame_timestamp_ms=1000000., serial='fixture', observed_at='fixture', detections=[])
    pose = dict(source='actual_robot_monitoring', tcp_name='grip', robot_state=1, motion_status=0,
                received_at_unix=1000., tcp_pos_mm_zyz_deg=[0, 0, 150, 0, 180, 180],
                flange_pos_mm_zyz_deg=[0, 0, 400, 0, 180, 180])
    intr = dict(width=640, height=480, fx=600., fy=600., ppx=320., ppy=240., coeffs=[0]*5)
    depth = np.full((480, 640), .4)
    masks = np.zeros((0, 480, 640), np.uint8)
    if object_present:
        masks = np.zeros((1, 480, 640), np.uint8)
        masks[0, 175:305, 289:352] = 1
        # 마스크의 구멍에는 실제 바닥 깊이가 남는다.
        masks[0, 205:224, 311:330] = 0
        depth[masks[0] > 0] = .383
        report['detections'] = [dict(label='car_key', confidence=.98, depth_valid=True)]
    packet = dict(depth_m=depth, masks=masks, report_json=json.dumps(report), pose_json=json.dumps(pose), intrinsics_json=json.dumps(intr))
    surface = dict(origin_m=[-.125, -.125, 0], x_axis=[1, 0, 0], y_axis=[0, 1, 0], width_m=.25, depth_m=.25,
                   floor_z_m=0., opening_command_mm=155, serial='fixture', transform_id=transform_id(settings))
    reference = [[-100, -100, 0], [100, -100, 0], [0, 100, 0]]
    checks = dict(serial='fixture', transform_id=transform_id(settings),
                  points=[dict(reference_base_mm=p, camera_base_m=[v/1000 for v in p]) for p in reference])
    request = dict(request_id='test', kind='pick', surface='tray', label='car_key', finger_axis_tool_deg=0.,pick_tcp_above_bottom_mm=6.)
    return packet, settings, dict(tray=surface, drawer=surface), checks, request


class GeometryTests(unittest.TestCase):
    def test_grasp_height_requires_measurement_and_is_not_guessed(self):
        for value in (None,0.,float('nan'),40.):
            data=fixture();data[4]['pick_tcp_above_bottom_mm']=value
            with self.assertRaises(ValueError):estimate(*data,now=1000.)
        data=fixture();data[4]['pick_tcp_above_bottom_mm']=8.
        self.assertAlmostEqual(8.,estimate(*data,now=1000.)['target_mm_zyz_deg'][2])
    def test_actual_dense_mask_depth_generates_tcp_and_width(self):
        data = fixture()
        answer = estimate(*data, now=1000.)
        u, v = answer['grasp_pixel']
        self.assertEqual(1, data[0]['masks'][0, v, u])
        self.assertAlmostEqual(40, answer['measured_width_mm'], delta=3)
        self.assertAlmostEqual(83, answer['measured_length_mm'], delta=8)
        self.assertGreaterEqual(answer['target_mm_zyz_deg'][2], 4.)
        self.assertLess(answer['target_mm_zyz_deg'][2], 10.)

    def test_moving_object_changes_goal_without_teaching_pick_location(self):
        data = fixture()
        first = estimate(*data, now=1000.)
        depth, masks = data[0]['depth_m'], data[0]['masks']
        depth[:] = np.roll(depth, 20, axis=1)
        masks[:] = np.roll(masks, 20, axis=2)
        second = estimate(*data, now=1000.)
        self.assertAlmostEqual(20*.383/600*1000, second['target_mm_zyz_deg'][0]-first['target_mm_zyz_deg'][0], delta=1)

    def test_unknown_depth_is_not_an_empty_placement(self):
        data = fixture(False)
        data[0]['depth_m'][:] = 0
        data[4].update(kind='place', tcp_above_item_bottom_m=.006, held_width_m=.04, held_length_m=.083)
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_visible_empty_floor_can_be_selected_and_occupied_floor_cannot(self):
        data = fixture(False)
        data[4].update(kind='place', tcp_above_item_bottom_m=.006, held_width_m=.04, held_length_m=.083)
        answer = estimate(*data, now=1000.)
        self.assertAlmostEqual(8, answer['target_mm_zyz_deg'][2])
        data[0]['depth_m'][30:450, 100:540] = .38
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_stale_and_unmatched_and_moving_pose_are_rejected(self):
        for changed in ('stale', 'skew', 'moving', 'tcp'):
            data = fixture()
            pose = json.loads(data[0]['pose_json'])
            if changed == 'skew': pose['received_at_unix'] -= 1
            if changed == 'moving': pose['motion_status'] = 1
            if changed == 'tcp': pose['tcp_pos_mm_zyz_deg'][2] += 20
            data[0]['pose_json'] = json.dumps(pose)
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                estimate(*data, now=1003. if changed == 'stale' else 1000.)

    def test_missing_or_wrong_dense_mask_never_uses_display_polygon(self):
        data = fixture()
        data[0]['masks'] = np.empty((0, 480, 640), np.uint8)
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_reference_accuracy_is_measured_and_not_enabled_by_a_boolean(self):
        data = fixture()
        data[3]['points'][0]['reference_base_mm'][0] += 8
        with self.assertRaises(ValueError): estimate(*data, now=1000.)
        data = fixture()
        data[3]['points'] = []
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_distorted_profile_and_multiple_candidates_are_rejected(self):
        data = fixture()
        intr = json.loads(data[0]['intrinsics_json']); intr['coeffs'][0] = .1
        data[0]['intrinsics_json'] = json.dumps(intr)
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_old_drawer_stroke_is_rejected_for_placement(self):
        data = fixture(False)
        data[2]['drawer']['opening_command_mm'] = 160
        data[4].update(surface='drawer', kind='place', tcp_above_item_bottom_m=.006, held_width_m=.04, held_length_m=.083)
        with self.assertRaises(ValueError): estimate(*data, now=1000.)

    def test_confirmed_tool_axis_changes_orientation_without_changing_pick_position(self):
        data = fixture()
        x = estimate(*data, now=1000.)
        data[4]['finger_axis_tool_deg'] = 90.
        y = estimate(*data, now=1000.)
        np.testing.assert_allclose(x['target_mm_zyz_deg'][:3], y['target_mm_zyz_deg'][:3], atol=1e-8)
        self.assertAlmostEqual(90, abs(np.remainder(x['target_mm_zyz_deg'][3]-y['target_mm_zyz_deg'][3], 180)))
        data = fixture()
        report = json.loads(data[0]['report_json']); report['detections'] *= 2
        data[0]['report_json'] = json.dumps(report)
        data[0]['masks'] = np.repeat(data[0]['masks'], 2, axis=0)
        with self.assertRaises(ValueError): estimate(*data, now=1000.)


if __name__ == '__main__':
    unittest.main()
