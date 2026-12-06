"""전체 개요/물품별 판단 분리와 그리퍼 구도 시험. 장비/학습 모델/DB 호출 없음."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'scripts'),str(Path(__file__).resolve().parent)]
import test_lab_stage_handoff as fixtures
from lab_entry_vision import ItemDetection
from lab_tray_types import TrayUncertain
from lab_stage_observation.types import Stop,Current
from lab_stage_observation.geometry import Stage,pose_matrix
from lab_stage_observation.perception import process_view,grouped_medians
from lab_stage_observation.handoff import SingleViewCapture
from lab_stage_observation.occlusion import GripperProjection,occlusion_fractions
from lab_stage_observation.adaptive import AdaptiveCandidates
from lab_stage_observation.planner import Scene


class StoragePolicyTests(unittest.TestCase):
    def setup_provider(self,configure=None):
        return fixtures.HandoffTests().setup_factory(configure=configure)

    def invoke(self,provider,context):
        with redirect_stdout(io.StringIO()):return provider(**context)

    def test_whole_scan_and_original_normal_grasp_survive_surface_only_failure(self):
        provider,context,sessions,backends=self.setup_provider()
        with patch('lab_stage_observation.perception.fit_surface',side_effect=TrayUncertain('synthetic plane-only failure')):
            observation=self.invoke(provider,context)
        self.assertEqual(provider.last_result.status,Stop.FULFILLED)
        self.assertEqual(provider.last_result.valid_views,3)
        _,quality=sessions[0].scene.readiness(backends[0].now)
        self.assertFalse(quality['item_information_sufficient'])
        self.assertIs(observation.scan_detections,backends[0].last_capture.detections)
        self.assertFalse(observation.overlap_detected)
        self.assertEqual(provider.handoffs[-1]['eligible_labels'],('candy_can',))

    def test_hidden_unstable_lower_does_not_block_original_upper_analysis(self):
        def configure(backend):
            original=backend.capture
            def capture(candidate,timeout):
                frames=original(candidate,timeout);updated=[]
                for f in frames:
                    intr=f.intrinsics;rr,cc=np.indices(f.depth_mm.shape)
                    rays=np.stack(((cc-intr.cx)/intr.fx,(rr-intr.cy)/intr.fy,np.ones(rr.shape)),axis=-1)
                    origin=candidate.camera_pose[:3,3];directions=rays@candidate.camera_pose[:3,:3].T
                    top_z=(42.-origin[2])/directions[...,2]
                    bottom_z=(22.-origin[2])/directions[...,2]
                    top=origin+directions*top_z[...,None];bottom=origin+directions*bottom_z[...,None]
                    center=backend.stage.geometric_center
                    upper=(abs(top[...,0]-center[0])<20.)&(abs(top[...,1]-center[1])<38.)
                    lower=(abs(bottom[...,0]-center[0])<27.)&(abs(bottom[...,1]-center[1])<27.)&~upper
                    depth=f.depth_mm.copy();depth[upper]=top_z[upper];depth[lower]=bottom_z[lower]
                    detection=replace(f.detections[0],mask=upper.astype(np.uint8)*255)
                    detections=(detection,)
                    if backend.capture_calls<=2:
                        detections+=(replace(detection,label='ear_phone_case',local_id='lower',mask=lower.astype(np.uint8)*255),)
                    else:
                        depth[lower]=0.  # 후속 시점에서 하부는 깊이도 미확인. 빈 바닥이 아니다.
                    updated.append(replace(f,depth_mm=depth,detections=detections))
                frames=tuple(updated)
                item=ItemDetection('candy_can',tuple(backend.stage.geometric_center+[0.,0.,42.]),40.,0.,
                                   ((-20.,-38.),(20.,-38.),(20.,38.),(-20.,38.)))
                backend.last_capture=SingleViewCapture(frames,[item],'','synthetic stack stationary scan',offline_only=True,
                    grasp_checks=(dict(success=True,detection=item,source='synthetic native proof'),))
                return frames
            backend.capture=capture
        provider,context,_,backends=self.setup_provider(configure)
        import lab_stage_observation.perception as perception
        original=perception.fit_surface
        def fit(points,policy):
            if abs(float(np.median(points[:,2]))-22.)<.1:
                raise TrayUncertain('synthetic lower surface unavailable')
            return original(points,policy)
        with patch('lab_stage_observation.perception.fit_surface',side_effect=fit):
            observation=self.invoke(provider,context)
        handoff=provider.handoffs[-1]
        self.assertTrue(observation.overlap_detected)
        self.assertEqual(handoff['eligible_labels'],('candy_can',))
        self.assertIn('ear_phone_case',handoff['known_labels'])
        self.assertIn('ear_phone_case',handoff['unobserved_labels'])
        self.assertIn('ear_phone_case',handoff['deferred_labels'])
        self.assertTrue(handoff['requires_rescan_after_pick'])
        self.assertFalse(provider.last_result.scene.invalidated)
        self.assertEqual(backends[0].capture_calls,3)

    def test_missing_depth_label_is_retained_without_inventing_location(self):
        provider,context,_,_=self.setup_provider();session=provider.session_factory(context)
        views=[]
        for i,candidate in enumerate((session.baseline,*session.candidates[:2])):
            frames=fixtures.synthetic_frames(candidate,session.stage,session.policy,100.+i*.4)
            view=process_view(str(i),candidate.candidate_id,frames,session.stage,np.eye(4),'synthetic',session.policy)
            views.append(replace(view,issues=view.issues+('depth_missing:lip_balm:lower',)))
        scene=Scene(session.stage,session.policy)
        for view in views:scene.add(view,101.)
        ready,quality=scene.readiness(101.)
        self.assertTrue(ready)
        self.assertIn('lip_balm',scene.known_labels())
        self.assertFalse(any(t.label=='lip_balm' for t in scene.tracks.values()))
        self.assertFalse(quality['scene_blockers'])

    def test_grouped_medians_exactly_match_original_per_cell_medians(self):
        rng=np.random.default_rng(42);ids=rng.integers(0,40,1001);values=rng.normal(0.,100.,1001)
        keys,medians=grouped_medians(ids,values)
        np.testing.assert_array_equal(medians,[np.median(values[ids==i]) for i in keys])
        self.assertFalse(len(grouped_medians([],[])[0]))

    def test_cell_conflicts_remain_unknown_and_large_missing_area_still_blocks(self):
        provider,context,_,_=self.setup_provider();session=provider.session_factory(context)
        base=process_view('base','baseline',fixtures.synthetic_frames(session.baseline,session.stage,session.policy,100.),
                          session.stage,np.eye(4),'synthetic',session.policy)
        for amount,expected in ((1,True),(200,False)):
            scene=Scene(session.stage,session.policy)
            changed=dict(base.cells)
            for cell in list(changed)[:amount]:changed[cell]='observed' if changed[cell]=='empty' else 'empty'
            for i,candidate in enumerate((session.baseline,*session.candidates[:2])):
                view=replace(base,observation_id=str(i),camera_poses=(candidate.camera_pose,)*8,
                             cells=base.cells if i==0 else changed)
                scene.add(view,100.1)
            self.assertEqual(scene.readiness(100.1)[0],expected)
            self.assertEqual(scene.cells[0],'unknown')

    def test_unstable_upper_is_still_rejected_by_completed_grasp_analysis(self):
        from test_lab_tray_integration import session_fixture
        from lab_tray_overlap import analyze_overlap
        _,_,stacked,_,_=session_fixture()
        stacked=replace(stacked,items=tuple(replace(s,normal_spread_deg=6.) if s.label=='candy_can' else s
                                           for s in stacked.items))
        analysis=analyze_overlap(stacked,0.)
        self.assertEqual(analysis.state,'uncertain')
        self.assertFalse(analysis.candidates)

    def test_projected_near_plane_links_are_clipped_without_integer_overflow(self):
        from lab_tray_grasp import box_corners
        from lab_stage_observation.types import Intrinsics
        intr=Intrinsics(160,120,180.,180.,80.,60.)
        near=GripperProjection([box_corners([-5.,-5.,-10.],[5.,5.,10.])],np.eye(4),np.eye(4),source='synthetic near')
        behind=GripperProjection([box_corners([-5.,-5.,-20.],[5.,5.,-10.])],np.eye(4),np.eye(4),source='synthetic behind')
        self.assertTrue(near.mask(intr).all())
        self.assertFalse(behind.mask(intr).any())

    def test_timeout_keeps_current_attempt_diagnostics_and_discards_previous_capture(self):
        from lab_stage_observation.borrowed import BorrowedBackend
        from lab_entry_vision import LabVisionTimeout
        from unittest.mock import Mock
        provider,context,_,_=self.setup_provider();session=provider.session_factory(context)
        backend=BorrowedBackend(Mock(),Mock(),np.eye(4),session.policy,phase=lambda:'observing',scene_change=lambda:'')
        backend.last_capture=object()
        def timeout(*args,scan_record,**kwargs):
            scan_record['diagnostics']={'completed_frames':5,'stationary_rejected':0,'seconds':{'model_predict_s':14.7}}
            raise LabVisionTimeout('synthetic inference timeout')
        with patch('lab_stage_observation.borrowed.capture_shared',side_effect=timeout):
            with self.assertRaises(LabVisionTimeout):backend.capture(session.baseline,15.)
        self.assertIsNone(backend.last_capture)
        self.assertEqual(backend.last_capture_diagnostics['completed_frames'],5)
        self.assertEqual(backend.last_capture_diagnostics['stationary_rejected'],0)

    def test_small_object_occlusion_is_not_hidden_by_large_clear_stage_area(self):
        from lab_stage_observation.geometry import project
        from lab_stage_observation.planner import rank_candidates
        provider,context,_,_=self.setup_provider();session=provider.session_factory(context)
        frames=fixtures.synthetic_frames(session.baseline,session.stage,session.policy,100.)
        view=process_view('base','baseline',frames,session.stage,np.eye(4),'synthetic',session.policy)
        scene=Scene(session.stage,session.policy);scene.add(view,100.1)
        candidate=session.candidates[0];intr=candidate.intrinsics
        uv,_,visible=project(view.surfaces[-1].points,candidate.camera_pose,intr)
        point=uv[visible][0];mask=np.zeros((intr.height,intr.width),bool);mask[point[1],point[0]]=True
        candidate=replace(candidate,gripper_mask=mask,gripper_source='synthetic small blocker')
        current=Current(session.baseline.camera_pose,(0.,)*6,100.1)
        ranked,rejected=rank_candidates(scene,[candidate],current,100.1,session.backend.evaluate)
        self.assertFalse(ranked)
        self.assertEqual(rejected[0]['reason'],'gripper_object_occlusion')

    def test_gripper_projection_uses_full_camera_and_tcp_rotation_once(self):
        from lab_tray_grasp import box_corners
        camera=pose_matrix([30.,-20.,10.,30.,45.,-10.])
        camera_tcp=pose_matrix([0.,0.,100.,10.,20.,30.]);flange_tcp=camera@camera_tcp
        corners=box_corners([-5.,-6.,-7.],[5.,6.,7.])
        model=GripperProjection([corners],camera,flange_tcp,source='synthetic mount')
        np.testing.assert_allclose(model.boxes_camera[0],corners@camera_tcp[:3,:3].T+camera_tcp[:3,3])
        self.assertFalse(model.verified)

    def test_gripper_aware_aim_reduces_occlusion_without_moving_seed_position(self):
        from lab_tray_grasp import box_corners
        provider,context,_,_=self.setup_provider();session=provider.session_factory(context)
        scene=Scene(session.stage,session.policy)
        view=process_view('initial','baseline',fixtures.synthetic_frames(session.baseline,session.stage,session.policy,100.),
                          session.stage,np.eye(4),'synthetic',session.policy)
        scene.add(view,100.1)
        # 합성 카메라 광축 앞의 작은 외접 상자. 실제 RG2 치수/이동 승인값이 아니다.
        model=GripperProjection([box_corners([-4.,-4.,90.],[4.,4.,110.])],np.eye(4),np.eye(4),
                                source='synthetic central blocker',verified=True,margin_px=0)
        seeds=tuple(replace(session.baseline,candidate_id=str(i),gripper_mask=None,gripper_source='') for i in range(8))
        current=Current(session.baseline.camera_pose,(0.,)*6,100.1)
        prepare=lambda c,now:replace(c,target_joints=(0.,)*6)
        plain=AdaptiveCandidates(seeds,max_aim_shift_mm=100.,max_rotation_deg=15.,prepare=prepare)(scene,current)
        adjusted=AdaptiveCandidates(seeds,max_aim_shift_mm=100.,max_rotation_deg=15.,prepare=prepare,
                                    gripper_projection=model)(scene,current)
        interests=[next(iter(scene.tracks.values())).samples[-1][1].points]
        intr=seeds[0].intrinsics;mask=model.mask(intr)
        before=occlusion_fractions(plain[0].camera_pose,intr,mask,scene.stage.grid,interests)[0]
        after=occlusion_fractions(adjusted[0].camera_pose,intr,mask,scene.stage.grid,interests)[0]
        self.assertGreater(before,after)
        np.testing.assert_array_equal(adjusted[0].camera_pose[:3,3],seeds[0].camera_pose[:3,3])
        self.assertEqual(len(adjusted),8)
        self.assertIs(model.mask(intr),mask)


if __name__=='__main__':unittest.main()
