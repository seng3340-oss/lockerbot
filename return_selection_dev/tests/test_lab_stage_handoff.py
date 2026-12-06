"""관측 교체와 기존 파지 입력 경계. 모든 이동/그리퍼/기록은 합성 또는 Mock이다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from lab_model_layout import cabinet_positions,REFERENCE_UPPER_GRIP
from lab_entry_vision import ItemDetection
from lab_tray_flow import ObservationStopped,store_tray
from lab_tray_types import TrayPolicy,TrayObservation,TrayResult
from lab_stage_observation.types import Policy,Current,Feasibility,Stop
from lab_stage_observation.geometry import Stage
from lab_stage_observation.demo import make_demo,synthetic_frames
from lab_stage_observation.session import Session
from lab_stage_observation.planner import Scene
from lab_stage_observation.perception import process_view
from lab_stage_observation.adaptive import AdaptiveCandidates
from lab_stage_observation.handoff import ActiveObservationProvider,SingleViewCapture,legacy_observation


class SyntheticBackend:
    offline=True
    def __init__(self,teaching,policy,base):
        self.stage=Stage.from_teaching(teaching,'synthetic',policy.grid_mm)
        self.policy=policy;self.position=base;self.now=100.;self.phase='observing'
        self.capture_calls=0;self.moves=[];self.change='';self.last_capture=None
        self.missing_at_handoff=False;self.drop_label_at_handoff=False
    def clock(self):return self.now
    def current(self):return Current(self.position.camera_pose,self.position.target_joints or (0.,)*6,self.now,self.phase)
    def changed(self):return self.change
    def evaluate(self,candidate,current,now):
        checks={k:True for k in ('ik','fk','joint_limits','continuity','wrist','swept_path','exit_path','tool_clearance')}
        return Feasibility(current.joints,now,checks,'synthetic proof only',offline_only=True,
                           candidate_id=candidate.candidate_id,start_camera_pose=current.camera_pose,
                           target_camera_pose=candidate.camera_pose,target_joints=candidate.target_joints,
                           via_joints=candidate.via_joints)
    def move(self,candidate,evidence,deadline):self.position=candidate;self.moves.append(candidate)
    def capture(self,candidate,timeout):
        self.capture_calls+=1
        frames=synthetic_frames(candidate,self.stage,self.policy,self.now+.1)
        if self.capture_calls>3 and self.missing_at_handoff:
            frames=tuple(replace(f,depth_mm=np.zeros_like(f.depth_mm)) for f in frames)
        if self.capture_calls>=3 and self.drop_label_at_handoff:
            frames=tuple(replace(f,detections=()) for f in frames)
        self.now=frames[-1].captured_at
        center=self.stage.geometric_center+[0.,0.,20.]
        detections=[ItemDetection('candy_can',tuple(center),40.,0.,((-20.,-38.),(20.,-38.),(20.,38.),(-20.,38.)))]
        self.last_capture=SingleViewCapture(frames,detections,'','synthetic original scan objects',offline_only=True,
            grasp_checks=tuple(dict(success=True,detection=item,result=(item.width_mm,item.short_axis_deg,item.axis_period_deg),
                                    source='synthetic native success fixture') for item in detections))
        return frames


class HandoffTests(unittest.TestCase):
    def setup_factory(self,*,allow_offline=True,configure=None):
        teaching=cabinet_positions(REFERENCE_UPPER_GRIP);policy=Policy()
        base,candidates,_,_=make_demo(teaching,policy)
        sessions=[];backends=[]
        def factory(context):
            backend=SyntheticBackend(context['teaching'],policy,base)
            if configure:configure(backend)
            session=Session(context['teaching'],candidates,base,np.eye(4),'synthetic calibration',backend,
                            policy=policy,clock=backend.clock)
            sessions.append(session);backends.append(backend)
            return session
        provider=ActiveObservationProvider(factory,allow_offline_handoff=allow_offline)
        context=dict(vision=Mock(),robot=Mock(),calibration=np.eye(4),teaching=teaching,
                     policy=TrayPolicy(),method='center_normal')
        return provider,context,sessions,backends

    def invoke(self,provider,context):
        with redirect_stdout(io.StringIO()):return provider(**context)

    def test_fulfilled_scan_reuses_original_detection_objects_without_final_capture(self):
        provider,context,sessions,backends=self.setup_factory()
        obs=self.invoke(provider,context)
        backend=backends[0]
        self.assertEqual(provider.last_result.status,Stop.FULFILLED)
        self.assertEqual(backend.capture_calls,3) # 기준+2시점, 최종 재촬영 없음
        self.assertEqual(len(backend.moves),2) # 확인을 위한 추가 이동 없음
        self.assertIs(obs.scan_detections,backend.last_capture.detections)
        self.assertIs(obs.scan_detections[0],backend.last_capture.detections[0])
        self.assertEqual(obs.observed_at,backend.last_capture.frames[-1].captured_at)
        self.assertEqual(len(provider.handoffs),1)
        context['robot'].assert_not_called()

    def test_handoff_never_reprocesses_a_view_or_captures_a_fourth_batch(self):
        provider,context,_,backends=self.setup_factory()
        with patch('lab_stage_observation.handoff.process_view',side_effect=AssertionError('duplicate view processing')):
            observation=self.invoke(provider,context)
        self.assertEqual(backends[0].capture_calls,3)
        self.assertTrue(observation.scan_detections)

    def test_latest_native_axis_failure_reuses_an_earlier_valid_single_view_in_base(self):
        provider,context,sessions,backends=self.setup_factory();original=provider.session_factory
        def factory(c):
            session=original(c);run=session.run
            def observe(**kwargs):
                result=run(**kwargs)
                view=result.scene.views[-1];capture=session.captures_by_view[view.observation_id]
                checks=tuple({**proof,'success':False,'error':ValueError('synthetic unstable native axis')}
                             for proof in capture.grasp_checks)
                session.captures_by_view[view.observation_id]=replace(capture,grasp_checks=checks)
                return result
            session.run=observe
            return session
        provider.session_factory=factory
        observation=self.invoke(provider,context)
        handoff=provider.handoffs[-1]
        self.assertNotEqual(handoff['source_view'],sessions[0].scene.views[-1].observation_id)
        self.assertIs(observation.scan_detections,handoff['capture'].detections)
        self.assertEqual(backends[0].capture_calls,3)
        provider.validate_for_execution(observation)  # 카메라가 다른 시점에 있어도 원 Base 좌표를 사용한다.

    def test_native_failure_for_one_item_is_deferred_without_blocking_healthy_item(self):
        provider,context,_,_=self.setup_factory();original=provider.session_factory
        def factory(c):
            session=original(c);run=session.run
            def observe(**kwargs):
                result=run(**kwargs)
                view=result.scene.views[-1];capture=session.captures_by_view[view.observation_id]
                item=ItemDetection('lip_balm',(999.,999.,20.),18.,None,())
                capture=replace(capture,detections=[*capture.detections,item],grasp_checks=(*capture.grasp_checks,
                    dict(success=False,detection=item,error=ValueError('synthetic native failure'))))
                session.captures_by_view[view.observation_id]=capture
                result.scene.issues.add('depth_missing:lip_balm:synthetic-known-item')
                return result
            session.run=observe
            return session
        provider.session_factory=factory
        observation=self.invoke(provider,context)
        self.assertEqual([d.label for d in observation.scan_detections],['candy_can'])
        self.assertEqual(provider.handoffs[-1]['eligible_labels'],('candy_can',))
        self.assertIn('lip_balm',provider.handoffs[-1]['known_labels'])
        self.assertIn('lip_balm',provider.handoffs[-1]['deferred_labels'])

    def test_native_batch_age_keeps_raw_first_frame_age_without_extra_current_pose_age_gate(self):
        from lab_stage_observation.handoff import _capture_fresh
        provider,context,sessions,backends=self.setup_factory();observation=self.invoke(provider,context)
        session=sessions[0];backend=backends[0];handoff=provider.handoffs[-1]
        frames=handoff['capture'].frames
        old=replace(frames[0],captured_at=frames[-1].captured_at-15.1)
        batch=(old,*frames[1:]);backend.geometric_ranking=True
        self.assertTrue(_capture_fresh(session,batch,backend.now,15.))
        backend.geometric_ranking=False
        self.assertFalse(_capture_fresh(session,batch,backend.now,15.))
        backend.geometric_ranking=True
        current=backend.current
        backend.current=lambda:replace(current(),observed_at=backend.now-1.)
        provider.validate_for_execution(observation)
        provider.validate_pick(observation,'candy_can')
        self.assertEqual(old.captured_at,frames[-1].captured_at-15.1)

    def test_no_fourth_capture_is_attempted_even_when_it_would_fail(self):
        provider,context,_,backends=self.setup_factory(configure=lambda b:setattr(b,'missing_at_handoff',True))
        observation=self.invoke(provider,context)
        self.assertTrue(observation.scan_detections)
        self.assertEqual(backends[0].capture_calls,3)

    def test_latest_unobserved_batch_does_not_hide_fresh_prior_native_source(self):
        def configure(backend):
            original=backend.capture
            def capture(candidate,timeout):
                frames=original(candidate,timeout)
                if backend.capture_calls>=3:
                    updated=[]
                    for frame in frames:
                        depth=frame.depth_mm.copy()
                        for detection in frame.detections:
                            depth[detection.mask>0]=0.  # 미관측이며 빈 상판 측정이 아니다.
                        updated.append(replace(frame,depth_mm=depth,detections=(),raw_detections=()))
                    frames=tuple(updated)
                    backend.last_capture=replace(backend.last_capture,frames=frames,detections=[],grasp_checks=())
                return frames
            backend.capture=capture
        provider,context,sessions,backends=self.setup_factory(configure=configure)
        observation=self.invoke(provider,context)
        self.assertEqual(provider.last_result.status,Stop.FULFILLED)
        self.assertEqual(backends[0].capture_calls,3)
        handoff=provider.handoffs[-1]
        self.assertNotEqual(handoff['source_view'],sessions[0].scene.views[-1].observation_id)
        self.assertIs(observation.scan_detections,handoff['capture'].detections)
        self.assertEqual(handoff['known_labels'],('candy_can',))
        self.assertEqual(handoff['eligible_labels'],('candy_can',))
        self.assertFalse(provider.last_result.scene.invalidated)

    def test_old_sources_cannot_be_revived_by_a_latest_empty_detection_batch(self):
        provider,context,sessions,backends=self.setup_factory();original=provider.session_factory
        def factory(c):
            session=original(c);run=session.run
            def observe(**kwargs):
                result=run(**kwargs)
                view=result.scene.views[-1];capture=session.captures_by_view[view.observation_id]
                session.captures_by_view[view.observation_id]=replace(capture,detections=[],grasp_checks=())
                backends[-1].now+=16.
                return result
            session.run=observe
            return session
        provider.session_factory=factory
        with self.assertRaisesRegex(ObservationStopped,'유효시간') as caught:self.invoke(provider,context)
        self.assertEqual(caught.exception.status,Stop.PARTIAL.value)
        self.assertFalse(provider.handoffs)
        self.assertIn('candy_can',provider.last_result.scene.known_labels())
        self.assertEqual(backends[0].capture_calls,3)

    def test_confirmed_empty_stage_with_no_known_items_can_use_empty_batch(self):
        def configure(backend):
            original=backend.capture
            def capture(candidate,timeout):
                frames=original(candidate,timeout);updated=[]
                for frame in frames:
                    intr=frame.intrinsics;rr,cc=np.indices(frame.depth_mm.shape)
                    rays=np.stack(((cc-intr.cx)/intr.fx,(rr-intr.cy)/intr.fy,np.ones(rr.shape)),axis=-1)
                    directions=rays@candidate.camera_pose[:3,:3].T
                    floor=(backend.stage.corners[0,2]-candidate.camera_pose[2,3])/directions[...,2]
                    updated.append(replace(frame,depth_mm=floor.astype(np.float32),detections=(),raw_detections=()))
                frames=tuple(updated)
                backend.last_capture=replace(backend.last_capture,frames=frames,detections=[],grasp_checks=())
                return frames
            backend.capture=capture
        provider,context,_,backends=self.setup_factory(configure=configure)
        observation=self.invoke(provider,context)
        self.assertEqual(observation.scan_detections,[])
        self.assertEqual(provider.handoffs[-1]['known_labels'],())
        self.assertEqual(provider.handoffs[-1]['eligible_labels'],())
        self.assertEqual(backends[0].capture_calls,3)

    def test_synthetic_results_are_rejected_at_real_storage_boundary_by_default(self):
        provider,context,_,backends=self.setup_factory(allow_offline=False)
        with self.assertRaisesRegex(ObservationStopped,'오프라인'):self.invoke(provider,context)
        self.assertEqual(backends[0].capture_calls,3)

    def test_missing_latest_label_reuses_valid_prior_source_without_claiming_removal(self):
        provider,context,sessions,backends=self.setup_factory(configure=lambda b:setattr(b,'drop_label_at_handoff',True))
        observation=self.invoke(provider,context)
        handoff=provider.handoffs[-1]
        self.assertEqual(handoff['known_labels'],('candy_can',))
        self.assertEqual(handoff['eligible_labels'],('candy_can',))
        self.assertNotEqual(handoff['source_view'],sessions[0].scene.views[-1].observation_id)
        self.assertIs(observation.scan_detections,handoff['capture'].detections)
        self.assertFalse(provider.last_result.scene.invalidated)
        self.assertEqual(backends[0].capture_calls,3)

    def test_gripper_pixels_are_not_silently_used_in_original_grasp_input(self):
        def configure(backend):
            original=backend.capture
            def capture(candidate,timeout):
                frames=original(candidate,timeout)
                if backend.capture_calls>=1:
                    updated=[]
                    for f in frames:
                        mask=f.gripper_mask.copy();row,col=np.argwhere(f.detections[0].mask>0)[0];mask[row,col]=True
                        updated.append(replace(f,gripper_mask=mask))
                    frames=tuple(updated)
                    backend.last_capture=replace(backend.last_capture,frames=frames)
                return frames
            backend.capture=capture
        provider,context,_,_=self.setup_factory(configure=configure)
        with self.assertRaisesRegex(ObservationStopped,'단일 시점'):self.invoke(provider,context)
        self.assertFalse(provider.handoffs)

    def test_same_scene_session_cannot_be_reused_after_a_pick(self):
        provider,context,sessions,_=self.setup_factory()
        self.invoke(provider,context)
        provider.session_factory=lambda _:sessions[0]
        with self.assertRaisesRegex(ObservationStopped,'재사용'):self.invoke(provider,context)

    def test_new_storage_cycle_gets_a_fresh_scene(self):
        provider,context,sessions,_=self.setup_factory()
        self.invoke(provider,context);self.invoke(provider,context)
        self.assertEqual(len(sessions),2)
        self.assertIsNot(sessions[0].scene,sessions[1].scene)

    def test_teaching_mismatch_is_rejected_before_scan(self):
        provider,context,_,backends=self.setup_factory()
        original=provider.session_factory
        def wrong(c):
            session=original(c);session.stage=replace(session.stage,observation_center=session.stage.observation_center+[20.,0.,0.])
            return session
        provider.session_factory=wrong
        with self.assertRaisesRegex(ObservationStopped,'teaching'):self.invoke(provider,context)
        self.assertEqual(backends[0].capture_calls,0)

    def test_preexecution_expiry_and_scene_change_are_checked(self):
        provider,context,_,backends=self.setup_factory();obs=self.invoke(provider,context)
        backends[0].now+=16.
        with self.assertRaisesRegex(ObservationStopped,'만료'):provider.validate_for_execution(obs)
        provider,context,_,backends=self.setup_factory();obs=self.invoke(provider,context)
        backends[0].change='human changed stage'
        with self.assertRaises(ObservationStopped) as caught:provider.validate_for_execution(obs)
        self.assertEqual(caught.exception.status,Stop.CHANGED.value)

    def test_original_scan_error_is_preserved_without_new_camera_inference(self):
        provider,context,_,backends=self.setup_factory();self.invoke(provider,context)
        capture=replace(backends[0].last_capture,detections=None,scan_error='original axis failed')
        with patch('lab_entry_vision._predict',side_effect=AssertionError('duplicate inference')),redirect_stdout(io.StringIO()):
            obs=legacy_observation(capture,np.eye(4),context['teaching'],policy=TrayPolicy(),method='reflection')
        self.assertEqual(obs.scan_error,'original axis failed')
        self.assertEqual(obs.method,'reflection')
        self.assertEqual(obs.observed_at,capture.frames[-1].captured_at)

    def test_flow_observation_hook_replaces_original_scan_and_movement(self):
        provider,context,_,_=self.setup_factory();executor=Mock();executor.in_hand=False
        normal=Mock()
        def normal_store(obs,record):normal(obs);record('candy_can','BELONGING','test-only')
        with redirect_stdout(io.StringIO()):
            result=store_tray(context['vision'],context['robot'],np.eye(4),context['teaching'],Mock(),executor,
                              normal_store,lambda *_:10.,-10.,observation_provider=provider)
        self.assertTrue(result.complete)
        self.assertEqual(normal.call_count,1)
        executor.motion.taught.assert_not_called();context['vision'].observe_tray.assert_not_called()
        executor.store_overlap.assert_not_called()

    def test_incomplete_observation_never_closes_parks_grips_or_records(self):
        provider,context,_,_=self.setup_factory(allow_offline=False);executor=Mock();executor.in_hand=False
        normal=Mock();dialog=Mock();record=executor.record
        with redirect_stdout(io.StringIO()):
            result=store_tray(context['vision'],context['robot'],np.eye(4),context['teaching'],dialog,executor,
                              normal,lambda *_:10.,-10.,observation_provider=provider)
        self.assertFalse(result.complete);self.assertIn('오프라인',result.reason)
        executor.close.assert_not_called();executor.park.assert_not_called();record.assert_not_called()
        executor.store_overlap.assert_not_called();normal.assert_not_called();dialog.wait_for_rearrangement.assert_not_called()

    def test_grasping_state_never_invokes_observation_provider(self):
        provider,context,_,_=self.setup_factory();executor=Mock();executor.in_hand=True;spy=Mock()
        with self.assertRaisesRegex(RuntimeError,'파지 중'):
            store_tray(context['vision'],context['robot'],np.eye(4),context['teaching'],Mock(),executor,
                       Mock(),lambda *_:10.,-10.,observation_provider=spy)
        spy.assert_not_called()

    def test_entry_api_passes_selected_grasp_method_and_observation_provider(self):
        import lab_tray_integration as api
        provider=SimpleNamespace(validate_pick=Mock(),validate_for_execution=Mock(),metadata_for=Mock(return_value={}))
        motion=Mock();sentinel=TrayResult(complete=True)
        with patch('lab_tray_flow.store_tray',return_value=sentinel) as flow:
            result=api.run_entry_tray(motion=motion,vision=Mock(),calibration=np.eye(4),teaching={},floors={},
                                      level_order=(2,),correction=-10.,record=Mock(),wait_rearrangement=Mock(),
                                      observation_provider=provider,method='reflection')
        self.assertIs(result,sentinel)
        self.assertIs(flow.call_args.kwargs['observation_provider'],provider)
        self.assertEqual(flow.call_args.kwargs['method'],'reflection')

    def test_overlap_pick_and_lower_storage_keep_existing_execution_poses(self):
        from test_lab_tray_integration import ModuleIntegrationTests,session_fixture
        from lab_tray_grasp import make_grasp_plan
        from lab_tray_overlap import estimate_item_pose
        from lab_tray_original import overlap_execution_poses
        import lab_entry as lab
        import lab_tray_integration as api
        _,_,stacked,clear,_=session_fixture()
        sample=next(s for s in stacked.items if s.label=='candy_can')
        with redirect_stdout(io.StringIO()):
            expected=overlap_execution_poses(make_grasp_plan(estimate_item_pose(sample),[0.,180.,0.],
                         stacked.observed_at,-10.,lab.item_grasp_depth,source_xyz=sample.center))
        provider=Mock(side_effect=[stacked,clear]);provider.metadata_for.return_value={};original=api.run_entry_tray
        def connected(**kwargs):return original(observation_provider=provider,**kwargs)
        with patch.object(api,'run_entry_tray',side_effect=connected):
            result,fixture,owner,events,vision,callback,body=ModuleIntegrationTests().run_scenes([stacked,clear])
        self.assertTrue(result.complete)
        self.assertEqual(result.stored,('candy_can','ear_phone_case'))
        self.assertEqual(body.call_count,2)
        for call,pose in zip(fixture.motion.line.call_args_list[:3],expected):
            np.testing.assert_allclose(call.args[0],pose)
        self.assertEqual(provider.call_count,2)
        self.assertEqual(provider.validate_for_execution.call_count,2)
        vision.observe_tray.assert_not_called()
        self.assertEqual(fixture.motion.taught.call_count,2) # 원본 수납 본체의 경유 2회는 보존

    def test_adaptive_aim_updates_with_scene_without_changing_stage_reference(self):
        teaching=cabinet_positions(REFERENCE_UPPER_GRIP);p=Policy();base,candidates,_,_=make_demo(teaching,p)
        scene=Scene(Stage.from_teaching(teaching,'synthetic'),p)
        prepared=[]
        def prepare(c,current):
            prepared.append(c)
            return replace(c,target_joints=(1.,)*6)
        generator=AdaptiveCandidates(candidates,max_aim_shift_mm=60.,max_rotation_deg=8.,prepare=prepare)
        current=Current(base.camera_pose,(0.,)*6,100.)
        before=generator(scene,current)
        scene.cells={i:('unknown' if x[0]<scene.stage.geometric_center[0]-60. else 'empty')
                     for i,x in enumerate(scene.stage.grid)}
        after=generator(scene,current)
        self.assertTrue(any(not np.allclose(a.camera_pose,b.camera_pose) for a,b in zip(before,after)))
        self.assertEqual(len(after),8)
        np.testing.assert_array_equal(scene.stage.observation_center,teaching['tray_pick_axis']['tcp'][:3])
        for c,seed in zip(after,candidates):
            np.testing.assert_allclose(c.camera_pose[:3,3],seed.camera_pose[:3,3])
        self.assertTrue(any(c.target_joints is None for c in prepared)) # 이전 IK를 새 자세에 재사용하지 않음

    def test_concrete_factory_binds_existing_teaching_and_adaptive_candidates(self):
        from lab_stage_observation.factory import active_session_factory
        provider,context,_,_=self.setup_factory()
        p=Policy();base,candidates,recorded,_=make_demo(context['teaching'],p)
        teaching=dict(context['teaching'],tray_scan={'tcp':recorded.views['baseline'][0].flange_pose,'joints':[0.]*6})
        context=dict(context,teaching=teaching)
        config={'policy':{},'adaptive':{'max_aim_shift_mm':40.,'max_rotation_deg':4.},
                'candidates':[{'id':c.candidate_id,'rotation_base_xyz_deg':[0.,0.,0.],
                               'translation_base_mm':[float((i+1)*10),0.,0.]} for i,c in enumerate(candidates)]}
        created=[]
        def backend_factory(c,p):
            b=SyntheticBackend(c['teaching'],p,base);created.append(b);return b
        make=active_session_factory(config,backend_factory=backend_factory,intrinsics=base.intrinsics,
                                    flange_tcp=np.eye(4),calibration_source='synthetic',
                                    prepare_candidate=lambda c,current,ctx:replace(c,target_joints=(1.,)*6))
        session=make(context)
        self.assertIsInstance(session.candidate_provider,AdaptiveCandidates)
        self.assertEqual(len(session.candidates),8)
        np.testing.assert_allclose(session.stage.observation_center,teaching['tray_pick_axis']['tcp'][:3])
        self.assertFalse(session._ran);self.assertFalse(created[0].moves)
        with self.assertRaisesRegex(ValueError,'adaptive'):
            active_session_factory({},backend_factory=backend_factory,intrinsics=base.intrinsics,
                                   flange_tcp=np.eye(4),calibration_source='synthetic')

    def test_borrowed_backend_preserves_original_scan_objects_and_verified_timestamp_metadata(self):
        from lab_stage_observation.borrowed import BorrowedBackend
        provider,context,_,_=self.setup_factory()
        p=Policy();base,_,recorded,_=make_demo(context['teaching'],p)
        frames=tuple(replace(f,exposure_sync_verified=False) for f in recorded.views['baseline'])
        detections=[object()]
        def capture(vision,robot,calibration,policy,*,scan_record,**kwargs):
            scan_record.update(frames=frames,detections=detections,scan_error='',source='synthetic original data')
            return frames,''
        backend=BorrowedBackend(Mock(),Mock(),np.eye(4),p,phase=lambda:'observing',scene_change=lambda:'',
                                frame_metadata=lambda f:replace(f,exposure_sync_verified=True,timestamp_source='synthetic verified mapping'))
        with patch('lab_stage_observation.borrowed.capture_shared',side_effect=capture):
            updated=backend.capture(base,15.)
        self.assertTrue(all(f.exposure_sync_verified for f in updated))
        self.assertIs(backend.last_capture.detections,detections)
        self.assertIs(backend.last_capture.frames,updated)
        self.assertIs(updated[0].depth_mm,frames[0].depth_mm)
        backend.robot.gripper.assert_not_called()

    def test_timestamp_metadata_callback_cannot_change_camera_intrinsics(self):
        from lab_stage_observation.borrowed import BorrowedBackend
        provider,context,_,_=self.setup_factory()
        p=Policy();base,_,recorded,_=make_demo(context['teaching'],p);frames=recorded.views['baseline']
        def capture(vision,robot,calibration,policy,*,scan_record,**kwargs):
            scan_record.update(frames=frames,detections=[],scan_error='',source='synthetic')
            return frames,''
        backend=BorrowedBackend(Mock(),Mock(),np.eye(4),p,phase=lambda:'observing',scene_change=lambda:'',
                                frame_metadata=lambda f:replace(f,intrinsics=replace(f.intrinsics,fx=999.)))
        with patch('lab_stage_observation.borrowed.capture_shared',side_effect=capture):
            with self.assertRaisesRegex(ValueError,'원 RGB-D'):backend.capture(base,15.)

    def test_session_calls_candidate_regeneration_after_each_observation(self):
        provider,context,sessions,_=self.setup_factory()
        original=provider.session_factory;calls=[]
        def factory(c):
            session=original(c)
            def regenerate(scene,current):calls.append(len(scene.views));return session.candidates
            session.candidate_provider=regenerate
            return session
        provider.session_factory=factory;self.invoke(provider,context)
        self.assertEqual(calls,[1,2])
        self.assertEqual(sum(e['event']=='candidates_regenerated' for e in sessions[0].events),2)


if __name__=='__main__':unittest.main()
