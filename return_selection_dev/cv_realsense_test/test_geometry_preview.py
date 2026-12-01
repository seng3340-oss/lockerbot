import copy
import json
from pathlib import Path
import unittest

from geometry_preview import (grip_target,identity,multiply,pose_transform,preview,rigid_matrix)


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.settings=json.loads((Path(__file__).parent/'camera_robot_geometry.json').read_text())
        self.settings.update(calibration_confirmed=False,T_flange_color_optical=None,
                             calibration_accuracy_validated=False)
        self.report={'ambiguous':False,'coordinate_frame':'realsense_color_optical_frame','camera_timestamp_domain':'timestamp_domain.global_time',
            'camera_frame_timestamp_ms':100000.,'detections':[{'depth_valid':True,'xyz_camera_m':[.1,.2,.3]}]}
        self.sample={'source':'actual_robot_monitoring','robot_motion_enabled':False,'received_at_unix':100.,
            'tcp_name':'grip','tcp_pos_mm_zyz_deg':[0,0,250,0,0,0],
            'flange_pos_mm_zyz_deg':[0,0,0,0,0,0],'robot_state':10}

    def result(self):
        return preview(self.report,{'samples':[self.sample]},self.settings,now=100.1)

    def test_zyz_translation_uses_meters(self):
        matrix=pose_transform([100,200,300,0,180,0])
        self.assertAlmostEqual(.1,matrix[0][3])
        self.assertAlmostEqual(-1,matrix[2][2])

    def test_18mm_compensation_follows_tool_axis(self):
        for rotation,expected in ((identity(),.318),(pose_transform([0,0,0,0,180,0]),.282)):
            actual=grip_target([.1,.2,.3],rotation,tcp_z_m=.25,tip_z_m=.232,contact_depth_from_tip_m=0.)
            self.assertAlmostEqual(expected,actual[2])

    def test_closed_reference_does_not_add_250_again(self):
        actual=grip_target([.1,.2,.3],identity(),tcp_z_m=.25,tip_z_m=.25,contact_depth_from_tip_m=0.)
        self.assertEqual([.1,.2,.3],actual)

    def test_invalid_rigid_transform_is_rejected(self):
        for matrix in ([],[[0]*4]*4,[[2,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]],
                       [[-1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]):
            with self.assertRaises(ValueError):rigid_matrix(matrix)

    def test_nominal_preview_never_produces_robot_goal(self):
        result=self.result()
        self.assertIsNotNone(result['xyz_base_m'])
        self.assertFalse(result['calibration_confirmed'])
        self.assertIsNone(result['grip_target_base_m'])
        self.assertFalse(result['robot_motion_enabled'])
        self.assertFalse(result['coordinates_are_robot_goals'])
        self.assertAlmostEqual(.25,result['actual_tcp_offset_flange_m'][2])

    def test_missing_or_bad_time_and_ambiguous_detection_is_rejected(self):
        for field,value in (('camera_frame_timestamp_ms',90000.),('camera_frame_timestamp_ms',101000.),
                            ('camera_timestamp_domain','hardware_clock'),('ambiguous',True)):
            with self.subTest(field=field,value=value):
                report=copy.deepcopy(self.report);report[field]=value
                self.assertIsNone(preview(report,{'samples':[self.sample]},self.settings,now=100.1)['xyz_base_m'])
        self.sample['received_at_unix']=99.
        self.assertIsNone(self.result()['xyz_base_m'])

    def test_wrong_tcp_and_missing_depth_are_rejected(self):
        self.sample['tcp_name']='pen'
        self.assertIsNone(self.result()['xyz_base_m'])
        self.sample['tcp_name']='grip'
        self.report['detections'][0]['depth_valid']=False
        self.assertIsNone(self.result()['xyz_base_m'])

    def test_even_calibrated_geometry_never_authorizes_motion(self):
        self.settings.update(calibration_confirmed=True,T_flange_color_optical=identity(),
                             calibration_accuracy_validated=True)
        self.settings['grasp_profile'].update(confirmed=True,opening_width_mm=100.,
            contact_depth_from_tip_m=0.,orientation_zyz_deg=[0,0,0])
        result=self.result()
        self.assertAlmostEqual(.318,result['grip_target_base_m'][2])
        self.assertFalse(result['robot_motion_enabled'])
        self.assertFalse(result['coordinates_are_robot_goals'])

    def test_missing_grasp_measurement_does_not_create_target(self):
        self.settings.update(calibration_confirmed=True,T_flange_color_optical=identity(),
                             calibration_accuracy_validated=True)
        self.assertIsNone(self.result()['grip_target_base_m'])

    def test_base_coordinates_are_not_transformed_again(self):
        self.report['coordinate_frame']='robot_base'
        self.assertIsNone(self.result()['xyz_base_m'])

    def test_same_tcp_name_with_wrong_offset_does_not_produce_target(self):
        self.settings.update(calibration_confirmed=True,T_flange_color_optical=identity(),
                             calibration_accuracy_validated=True)
        self.settings['grasp_profile'].update(confirmed=True,opening_width_mm=100.,
            contact_depth_from_tip_m=0.,orientation_zyz_deg=[0,0,0])
        self.sample['tcp_pos_mm_zyz_deg'][2]=300.
        self.assertIsNone(self.result()['grip_target_base_m'])

    def test_reference_hand_eye_is_distinct_from_current_mount_validation(self):
        self.settings['reference_T_flange_color_optical']=identity()
        result=self.result()
        self.assertEqual([.1,.2,.3],result['xyz_base_m'])
        self.assertFalse(result['calibration_confirmed'])
        self.assertIsNone(result['grip_target_base_m'])
        self.assertFalse(result['coordinates_are_robot_goals'])

    def test_unchanged_mount_does_not_imply_current_point_accuracy(self):
        self.settings.update(calibration_confirmed=True,T_flange_color_optical=identity())
        self.settings['grasp_profile'].update(confirmed=True,opening_width_mm=80.,
            contact_depth_from_tip_m=0.,orientation_zyz_deg=[0,0,0])
        result=self.result()
        self.assertEqual([.1,.2,.3],result['xyz_base_m'])
        self.assertTrue(result['calibration_confirmed'])
        self.assertFalse(result['calibration_accuracy_validated'])
        self.assertIsNone(result['grip_target_base_m'])


if __name__=='__main__':
    unittest.main()
