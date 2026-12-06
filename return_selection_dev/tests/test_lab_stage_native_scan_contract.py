"""원본 한 번의 추론에서 native 필터·원자료 의미를 보존하는 모의 시험. 장비/DB 없음."""
from contextlib import redirect_stdout
from dataclasses import replace
import inspect
import io
from pathlib import Path
import sys
import tempfile
from threading import RLock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'scripts/card_tracker')]
import lab_entry as lab
import lab_entry_vision as native
import track_card
from lab_stage_observation.geometry import Stage
from lab_stage_observation.occlusion import GripperProjection
from lab_stage_observation.perception import capture_shared,process_view
from lab_stage_observation.recording import Writer,read_frame
from lab_stage_observation.types import Policy,Intrinsics
from lab_tray_grasp import box_corners
from lab_tray_scan_contract import scan_options


LATEST=all(p in inspect.signature(native.LabVision.scan_items).parameters
           for p in ('finger_opening_mm','max_base_z_mm','require_axis'))
TEACHING={'tray_corner_a':{'tcp':[-200.,-200.,0.]},
          'tray_corner_b':{'tcp':[200.,200.,0.]},
          'tray_pick_axis':{'tcp':[0.,0.,0.]}}  # 독립 합성 시험 좌표, 실물 교시가 아니다.


class ScanFixture:
    @staticmethod
    def detection(x,label='car_key',score=.934567):
        mask=np.zeros((240,320),np.uint8)
        cv2.rectangle(mask,(x-7,113),(x+7,127),255,-1)
        return {'label':label,'conf':score,'mask':mask}

    @staticmethod
    def camera(depth):
        camera=object.__new__(native.LabVision)
        camera._lock=RLock();camera._closed=False
        camera._source=SimpleNamespace(intr=SimpleNamespace(cx=160.,cy=120.,fx=225.,fy=225.))
        camera._preview=Mock();camera._item_model=SimpleNamespace(names={0:'car_key'})
        camera._imgsz,camera._device=640,None
        camera._tracker=track_card
        camera._read=Mock(return_value=(np.zeros((*depth.shape,3),np.uint8),depth))
        robot=Mock()
        robot.flange.return_value=[0.,0.,500.,0.,180.,0.]
        robot.tcp.return_value=([0.,0.,250.,0.,180.,0.],0)
        return camera,robot

    def scan(self,found,depth,*,purpose='grasp',projection=None):
        camera,robot=self.camera(depth);record={}
        predictor=native._predict
        with patch.object(native,'_predict',return_value=found) as predict,redirect_stdout(io.StringIO()):
            frames,error=capture_shared(camera,robot,np.eye(4),Policy(),teaching=TEACHING,
                                        purpose=purpose,scan_record=record,gripper_projection=projection)
            self.assertIs(native.LabVision.scan_items.__globals__['_predict'],predict)
            self.assertEqual(predict.call_count,8)
        self.assertIs(native._predict,predictor)
        self.assertEqual(camera._read.call_count,8)
        self.assertEqual(robot.flange.call_count,16)
        robot.gripper.assert_not_called();robot.move.assert_not_called()
        return frames,error,record


@unittest.skipUnless(LATEST,'latest native scanner required; run pinned latest-main overlay tests')
class NativeScanContractTests(ScanFixture,unittest.TestCase):
    def test_native_stationary_frames_do_not_add_host_interval_or_sdk_blockers(self):
        found=self.detection(255);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=480.
        frames,_,_=self.scan([found],depth,purpose='overview')
        self.assertEqual(frames[0].timestamp_source,'native_stationary_before_after_flange')
        extended=tuple(replace(f,capture_interval=(f.captured_at-1.,f.captured_at),pose_at=f.captured_at+1.) for f in frames)
        view=process_view('native','baseline',extended,Stage.from_teaching(TEACHING,'synthetic'),np.eye(4),'synthetic',Policy())
        self.assertNotIn('exposure_pose_sync_unverified',view.issues)
        self.assertFalse(view.frames[0].exposure_sync_verified)

    def test_overview_preserves_original_stability_success_even_when_axis_is_none(self):
        found=self.detection(255);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=480.
        with patch.object(native.LabVision,'_stable_grasp',return_value=(40.,None,180.)) as stable:
            _,error,record=self.scan([found],depth,purpose='overview')
        self.assertFalse(error)
        self.assertEqual(stable.call_count,1)
        proof=record['grasp_checks'][0]
        self.assertTrue(proof['success'])
        self.assertEqual(proof['result'],(40.,None,180.))
        self.assertIs(proof['detection'],record['detections'][0])

    def test_overview_stability_failure_keeps_native_fallback_and_original_error_evidence(self):
        found=self.detection(255);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=480.
        error=native.LabVisionError('synthetic unstable native axis')
        with patch.object(native.LabVision,'_stable_grasp',side_effect=error) as stable:
            frames,scan_error,record=self.scan([found],depth,purpose='overview')
        self.assertFalse(scan_error)
        self.assertEqual(len(frames),8)
        self.assertEqual(stable.call_count,1)
        proof=record['grasp_checks'][0]
        self.assertFalse(proof['success'])
        self.assertIs(proof['error'],error)
        self.assertIs(proof['detection'],record['detections'][0])

    def test_source_options_use_current_teaching_idle_width_and_separate_purpose(self):
        overview=scan_options(TEACHING,purpose='overview')
        grasp=scan_options(TEACHING,purpose='grasp')
        self.assertEqual(overview['finger_opening_mm'],lab.RG2_IDLE_OPENING/10.)
        self.assertEqual(overview['max_base_z_mm'],lab.tray_ceiling(TEACHING))
        self.assertFalse(overview['require_axis']);self.assertTrue(grasp['require_axis'])

    def test_airborne_detection_remains_raw_but_never_enters_scene_or_handoff(self):
        found=self.detection(255);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=250.
        frames,error,record=self.scan([found],depth)
        self.assertFalse(error);self.assertEqual(record['detections'],[])
        self.assertFalse(frames[0].detections)
        self.assertEqual(frames[0].raw_detections[0].label,'car_key')
        self.assertEqual(frames[0].detection_decisions,(('0','height_excluded'),))
        frozen=tuple(replace(f,exposure_sync_verified=True,timestamp_source='synthetic exact') for f in frames)
        view=process_view('high','baseline',frozen,Stage.from_teaching(TEACHING,'synthetic'),np.eye(4),'synthetic',Policy())
        self.assertFalse(view.surfaces)
        self.assertTrue(all(np.max(points[:,2])<=lab.tray_ceiling(TEACHING)
                            for points in view.points_base if len(points)))
        self.assertFalse(view.frames[0].raw_detections[0].mask.flags.writeable)

    def test_finger_false_detection_and_farther_real_item_keep_distinct_meanings(self):
        finger=self.detection(124);real=self.detection(196)
        depth=np.zeros((240,320),np.float32);depth[real['mask']>0]=420.
        frames,error,record=self.scan([finger,real],depth)
        self.assertFalse(error)
        self.assertEqual([d.label for d in record['detections']],['car_key'])
        self.assertEqual(len(frames[0].raw_detections),2)
        self.assertEqual([d.local_id for d in frames[0].detections],['1'])
        self.assertEqual(frames[0].detections[0].confidence,real['conf'])
        self.assertEqual(dict(frames[0].detection_decisions),{'0':'gripper_excluded','1':'accepted'})
        self.assertTrue(frames[0].gripper_mask[120,124])
        self.assertFalse(frames[0].gripper_mask[120,196])

    def test_missing_depth_outside_gripper_is_not_treated_as_empty_or_excluded(self):
        frames,error,record=self.scan([self.detection(255)],np.zeros((240,320),np.float32))
        self.assertIn('depth is unusable',error);self.assertIsNone(record['detections'])
        self.assertEqual(len(frames[0].detections),1)
        self.assertEqual(frames[0].detection_decisions,(('0','depth_missing'),))

    def test_axis_relaxation_only_applies_to_overview_not_final_grasp(self):
        found=self.detection(255);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=450.
        with patch.object(native.LabVision,'_stable_grasp',side_effect=native.LabVisionError('synthetic unstable axis')):
            _,overview_error,overview=self.scan([found],depth,purpose='overview')
            _,grasp_error,grasp=self.scan([found],depth,purpose='grasp')
        self.assertFalse(overview_error);self.assertEqual(len(overview['detections']),1)
        self.assertIsNone(overview['detections'][0].short_axis_deg)
        self.assertIn('unstable axis',grasp_error);self.assertIsNone(grasp['detections'])

    def test_raw_masks_and_exclusion_reasons_roundtrip_without_rebasing_time(self):
        finger=self.detection(124);real=self.detection(196)
        depth=np.zeros((240,320),np.float32);depth[real['mask']>0]=420.
        frames,_,_=self.scan([finger,real],depth)
        view=process_view('roundtrip','baseline',frames,Stage.from_teaching(TEACHING,'synthetic'),np.eye(4),'synthetic',Policy())
        with tempfile.TemporaryDirectory() as directory:
            writer=Writer(Path(directory)/'raw');writer.view(view)
            import json
            data=json.loads(next(writer.directory.glob('*.json')).read_text())
            with np.load(next(writer.directory.glob('*.npz')),allow_pickle=False) as arrays:
                restored=read_frame(data['frames'][0],arrays)
            self.assertEqual(restored.captured_at,frames[0].captured_at)
            self.assertEqual(restored.detection_decisions,frames[0].detection_decisions)
            self.assertEqual(restored.scan_settings,frames[0].scan_settings)
            self.assertEqual([d.local_id for d in restored.detections],['1'])
            np.testing.assert_array_equal(restored.raw_detections[0].mask,finger['mask'])

    def test_unverified_projection_is_recorded_but_not_applied_as_measured_exclusion(self):
        found=self.detection(160);depth=np.full((240,320),500.,np.float32)
        depth[found['mask']>0]=450.
        model=GripperProjection([box_corners([-50.,-50.,400.],[50.,50.,500.])],np.eye(4),np.eye(4),source='unverified synthetic')
        frames,error,record=self.scan([found],depth,projection=model)
        self.assertFalse(error);self.assertEqual(len(record['detections']),1)
        self.assertFalse(frames[0].scan_settings['gripper_projection_verified'])
        self.assertFalse(frames[0].gripper_mask[120,160])


class ProjectionDepthTests(unittest.TestCase):
    def test_farther_measured_surface_is_not_erased_by_static_box_silhouette(self):
        intr=Intrinsics(160,120,180.,180.,80.,60.)
        model=GripperProjection([box_corners([-5.,-5.,90.],[5.,5.,110.])],np.eye(4),np.eye(4),source='synthetic',verified=True)
        self.assertTrue(model.mask(intr)[60,80])
        far=np.full((120,160),400.)
        self.assertFalse(model.measured_mask(far,intr)[60,80])
        far[60,80]=0.
        self.assertTrue(model.measured_mask(far,intr)[60,80])

    def test_mount_verification_cannot_be_enabled_with_truthy_text(self):
        with self.assertRaises(ValueError):
            GripperProjection([box_corners([-1.,-1.,10.],[1.,1.,20.])],np.eye(4),np.eye(4),source='synthetic',verified='false')


if __name__=='__main__':unittest.main()
