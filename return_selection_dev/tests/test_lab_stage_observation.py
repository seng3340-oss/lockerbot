"""정지 합성 RGB-D/순수 수학 시험. ROS·센서·모델 파일·DB·실물 동작 없음."""
from dataclasses import replace
import contextlib
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP
from lab_stage_observation.types import Policy, Detection, Current, Feasibility, Stop
from lab_stage_observation.geometry import (Stage, camera_pose, pose_matrix, transform_points,
    transform_directions, tcp_for_camera, flange_for_camera, load_calibration)
from lab_stage_observation.config import build_candidates, baseline_from_teaching, load_teaching
from lab_stage_observation.demo import make_demo
from lab_stage_observation.perception import process_view, capture_shared
from lab_stage_observation.planner import Scene, SceneChanged, rank_candidates
from lab_stage_observation.session import Session
from lab_stage_observation.recording import Writer, read_frame, summary


class StageObservationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        cls.policy = Policy()
        cls.base, cls.candidates, cls.backend, cls.calibration = make_demo(cls.teaching, cls.policy)
        cls.stage = Stage.from_teaching(cls.teaching, "caller teaching", cls.policy.grid_mm)
        cls.views = []
        for i, c in enumerate((cls.base, *cls.candidates[:2])):
            cls.views.append(process_view(f"v{i}", c.candidate_id, cls.backend.views[c.candidate_id], cls.stage,
                                          cls.calibration, "synthetic", cls.policy))

    def fresh_session(self, *, policy=None, item=True, missing=False):
        p = policy or self.policy
        base, candidates, backend, calibration = make_demo(self.teaching, p, item=item, missing_depth=missing)
        session = Session(self.teaching, candidates, base, calibration, "synthetic", backend,
                          policy=p, clock=backend.clock)
        return session, backend

    def test_actual_hand_eye_and_flange_points_and_direction_units(self):
        calibration = load_calibration(ROOT / "ws_cobot2/src/lockerbot_perception/config/handover_hand_eye.json")
        flange = [123., -215., 357., 31., 72., -44.]
        points = np.array([[0., 0., 0.], [12., 23., 400.]])
        matrix = camera_pose(flange, calibration)
        np.testing.assert_allclose(transform_points(points, flange, calibration), points@matrix[:3,:3].T+matrix[:3,3])
        np.testing.assert_allclose(transform_directions(points, flange, calibration), points@matrix[:3,:3].T)
        # 0 벡터에 이동량이 더해지면 실패한다.
        np.testing.assert_allclose(transform_directions([[0.,0.,0.]], flange, calibration), [[0.,0.,0.]])
        np.testing.assert_allclose(flange_for_camera(matrix, calibration), pose_matrix(flange), atol=1e-10)

    def test_tcp_rotation_and_offset_applied_exactly_once(self):
        flange = pose_matrix([120., 100., 200., 15., 30., 45.])
        calibration = pose_matrix([24., 75., 22., -20., 3., 15.])
        grip = pose_matrix([0., 0., 250., 15., 6., -8.])
        actual = tcp_for_camera(flange@calibration, calibration, grip)
        np.testing.assert_allclose(actual, flange@grip, atol=1e-10)
        self.assertGreater(np.linalg.norm(actual[:3,3]-flange[:3,3]), 249.)

    def test_teaching_priority_centers_and_physical_boundary_are_distinct(self):
        np.testing.assert_allclose(self.stage.observation_center, [325.,0.,0.])
        np.testing.assert_allclose(self.stage.geometric_center, [365.,0.,0.])
        self.assertEqual(self.stage.shape, (34,25))
        self.assertFalse(self.stage.physical_boundary_confirmed)
        changed = dict(self.teaching, tray_pick_axis={"tcp":[300.,0.,0.,0.,180.,0.]})
        stage = Stage.from_teaching(changed, "runtime caller")
        self.assertEqual(stage.observation_center[0], 300.)
        self.assertEqual(stage.geometric_center[0], 365.)
        with self.assertRaises((KeyError, ValueError)):
            Stage.from_teaching({}, "missing")

    def test_baseline_missing_is_not_replaced_by_fake_pose(self):
        with self.assertRaisesRegex(ValueError, "tray_scan"):
            baseline_from_teaching(self.teaching, np.eye(4), np.eye(4), self.base.intrinsics, source="test")

    def test_candidates_use_separate_aim_point_and_explicit_parameters(self):
        specs = [{"id":str(i),"rotation_base_xyz_deg":[2.,0.,0.],"translation_base_mm":[0.,0.,0.],
                  "aim_offset_mm":[40.,20.,0.],"target_joints":[i]*6} for i in range(8)]
        candidates = build_candidates(self.teaching, self.base, specs, self.policy, source="synthetic")
        for c in candidates:
            np.testing.assert_allclose(c.aim_point_base_mm, self.stage.observation_center+[40.,20.,0.])
            direction = np.array(c.aim_point_base_mm)-c.camera_pose[:3,3]
            np.testing.assert_allclose(c.camera_pose[:3,2], direction/np.linalg.norm(direction))
        specs[0]["rotation_base_xyz_deg"] = None
        with self.assertRaises(ValueError):
            build_candidates(self.teaching, self.base, specs, self.policy, source="missing")

    def test_normal_object_requires_baseline_and_two_distinct_views(self):
        session, backend = self.fresh_session()
        result = session.run()
        self.assertEqual(result.status, Stop.FULFILLED)
        self.assertEqual((result.visits,result.valid_views), (3,3))
        self.assertEqual(len(backend.moves), 2)
        self.assertTrue(result.requires_pregrasp_recheck)
        self.assertTrue(any(e["event"] == "candidate_ranking" and "expected_gain" in e["ranked"][0] for e in result.events))
        self.assertTrue(any(e["event"] == "observation" and "actual_gain" in e for e in result.events))

    def test_same_pose_candidate_not_counted_twice(self):
        scene = Scene(self.stage, self.policy)
        scene.add(self.views[0], 100.1)
        repeated = replace(self.base, candidate_id="same-other-id")
        current = Current(self.base.camera_pose, (0.,)*6,100.1)
        ranked, rejected = rank_candidates(scene, [repeated], current,100.1,self.backend.evaluate)
        self.assertFalse(ranked)
        self.assertEqual(rejected[0]["reason"], "duplicate_view")

    def test_duplicate_candidate_geometry_is_removed_within_ranking(self):
        scene = Scene(self.stage, self.policy)
        current = Current(self.base.camera_pose, (0.,)*6,100.)
        # 같은 자세를 다른 ID로 중복 계산하지 않는다.
        a = self.candidates[0]
        b = replace(a, candidate_id=self.candidates[1].candidate_id)
        ranked, _ = rank_candidates(scene, [a,b], current,100.,self.backend.evaluate)
        self.assertEqual(len(ranked), 1)

    def test_gripper_blocked_candidate_is_rejected(self):
        scene = Scene(self.stage, self.policy)
        candidate = replace(self.candidates[0], gripper_mask=np.ones((120,160),bool))
        current = Current(self.base.camera_pose,(0.,)*6,100.)
        ranked, rejected = rank_candidates(scene,[candidate],current,100.,self.backend.evaluate)
        self.assertFalse(ranked)
        self.assertEqual(rejected[0]["reason"], "gripper_occlusion")

    def test_gripper_mask_does_not_reveal_space_behind_it(self):
        frames = tuple(replace(f, gripper_mask=np.ones_like(f.depth_mm,bool)) for f in self.backend.views["baseline"])
        view = process_view("blocked","baseline",frames,self.stage,np.eye(4),"synthetic",self.policy)
        self.assertTrue(all(v=="unknown" for v in view.cells.values()))
        self.assertFalse(view.surfaces)

    def test_ik_only_or_wrong_goal_evidence_cannot_pass(self):
        scene = Scene(self.stage,self.policy)
        candidate = self.candidates[0]
        current = Current(self.base.camera_pose,(0.,)*6,100.)
        good = self.backend.evaluate(candidate,current,100.)
        for evidence in (replace(good,checks={"ik":True}),replace(good,candidate_id="different"),
                         replace(good,start_joints=(99.,)*6)):
            ranked,_ = rank_candidates(scene,[candidate],current,100.,lambda *_:evidence)
            self.assertFalse(ranked)

    def test_offline_evidence_is_not_robot_validation(self):
        scene = Scene(self.stage,self.policy)
        current=Current(self.base.camera_pose,(0.,)*6,100.)
        ranked,_=rank_candidates(scene,self.candidates,current,100.,self.backend.evaluate,offline=False)
        self.assertFalse(ranked)

    def test_grasping_prevents_ranking_but_pose_age_is_checked_before_motion(self):
        scene=Scene(self.stage,self.policy)
        current=Current(self.base.camera_pose,(0.,)*6,100.,"grasping")
        ranked,_=rank_candidates(scene,self.candidates,current,100.,self.backend.evaluate)
        self.assertFalse(ranked)
        session,backend=self.fresh_session()
        session.started=backend.clock()
        backend.current=Mock(return_value=replace(current,phase="observing",observed_at=99.))
        with self.assertRaisesRegex(ValueError,"현재 자세가 오래"):
            session.visit(session.candidates[0])
        self.assertFalse(backend.moves)

    def test_ranking_accepts_elapsed_computation_but_never_authorizes_old_evidence(self):
        session,backend=self.fresh_session()
        current=backend.current()
        original=backend.evaluate
        calls=[]
        def delayed(candidate,snapshot,started_at):
            evidence=original(candidate,snapshot,started_at)
            backend.now+=.001
            calls.append(backend.clock())
            return replace(evidence,checked_at=backend.clock())
        ranked,rejected=rank_candidates(session.scene,session.candidates,current,backend.clock(),delayed)
        self.assertEqual(len(ranked),8,rejected)
        self.assertEqual(len(calls),8)
        proof=ranked[0].evidence
        self.assertTrue(proof.matches(current,ranked[0].candidate))
        for now in (proof.checked_at-.001,proof.checked_at+.251):
            self.assertFalse(proof.complete(current,now,self.policy.max_pose_skew_s,ranked[0].candidate))
        self.assertTrue(proof.complete(current,proof.checked_at,self.policy.max_pose_skew_s,ranked[0].candidate))
        self.assertFalse(backend.moves)

    def test_session_reads_actual_pose_after_slow_candidate_preparation(self):
        session,backend=self.fresh_session()
        original_current=backend.current
        backend.current=Mock(side_effect=original_current)
        def prepare(scene,current):
            backend.now+=8*.04
            return session.candidates
        session.candidate_provider=prepare
        # 첫 순위 평가까지 실행하고 이후 방문은 중단한다. 실제 촬영/이동은 없다.
        session.visit=Mock(side_effect=[True,False])
        original_evaluate=backend.evaluate
        def evaluate(candidate,current,now):
            self.assertEqual(current.observed_at,backend.clock())
            return original_evaluate(candidate,current,now)
        backend.evaluate=Mock(side_effect=evaluate)
        result=session.run()
        self.assertEqual(backend.current.call_count,2)
        self.assertEqual(backend.evaluate.call_count,8)
        ranking=next(e for e in result.events if e["event"]=="candidate_ranking")
        self.assertEqual(len(ranking["ranked"]),8)
        self.assertFalse(backend.moves)

    def test_preparation_or_ranking_deadline_stops_without_motion(self):
        for phase in ("prepare","rank","current","move_check"):
            with self.subTest(phase=phase):
                session,backend=self.fresh_session()
                original=backend.evaluate
                if phase in ("current","move_check"):
                    session.started=backend.clock()
                    if phase=="current":
                        old=backend.current()
                        def slow_current():
                            backend.now+=session.policy.max_seconds
                            return old
                        backend.current=slow_current
                        backend.evaluate=Mock(side_effect=AssertionError("상한 뒤 경로 평가 금지"))
                        self.assertFalse(session.visit(session.candidates[0]))
                        backend.evaluate.assert_not_called()
                        self.assertFalse(backend.moves)
                        continue
                    def slow_evaluate(candidate,current,now):
                        evidence=original(candidate,current,now)
                        backend.now+=session.policy.max_seconds
                        return replace(evidence,checked_at=backend.clock())
                    backend.evaluate=slow_evaluate
                    self.assertFalse(session.visit(session.candidates[0]))
                else:
                    session.visit=Mock(return_value=True)
                    if phase=="prepare":
                        def prepare(scene,current):
                            backend.now+=session.policy.max_seconds
                            return session.candidates
                        session.candidate_provider=prepare
                        backend.evaluate=Mock(side_effect=AssertionError("상한 뒤 후보 평가 금지"))
                    else:
                        def slow_rank(candidate,current,now):
                            evidence=original(candidate,current,now)
                            backend.now+=session.policy.max_seconds
                            return replace(evidence,checked_at=backend.clock())
                        backend.evaluate=Mock(side_effect=slow_rank)
                    result=session.run()
                    self.assertEqual(result.status,Stop.LIMIT)
                    self.assertEqual(session.visit.call_count,1)
                    self.assertEqual(backend.evaluate.call_count,0 if phase=="prepare" else 1)
                self.assertFalse(backend.moves)

    def test_selected_candidate_gets_new_evidence_after_ranking(self):
        session,backend=self.fresh_session()
        current=backend.current()
        ranked,_=rank_candidates(session.scene,session.candidates,current,backend.clock(),backend.evaluate)
        backend.now+=1.
        session.started=backend.clock()
        # 순위에 쓰인 증거는 오래됐으며 이동 직전 검사 실패를 감추지 않아야 한다.
        good=ranked[0].evidence
        backend.evaluate=Mock(return_value=replace(good,checked_at=backend.clock(),checks={"ik":True}))
        self.assertFalse(session.visit(ranked[0].candidate))
        backend.evaluate.assert_called_once()
        self.assertFalse(backend.moves)

    def test_missing_depth_and_interpolation_are_unknown_not_empty(self):
        for missing in (True,False):
            frames=self.backend.views["baseline"]
            frames=tuple(replace(f, depth_mm=np.zeros_like(f.depth_mm)) if missing else
                         replace(f,interpolated_mask=np.ones_like(f.depth_mm,bool)) for f in frames)
            view=process_view("missing","baseline",frames,self.stage,np.eye(4),"synthetic",self.policy)
            self.assertTrue(all(s=="unknown" for s in view.cells.values()))
            scene=Scene(self.stage,self.policy);scene.add(view,100.1)
            self.assertFalse(scene.readiness(100.1)[1]["empty_confirmed"])

    def test_small_background_hole_does_not_invalidate_good_item_surface(self):
        frames=[]
        for f in self.backend.views["baseline"]:
            depth=f.depth_mm.copy();depth[30,30]=0.
            frames.append(replace(f,depth_mm=depth))
        view=process_view("small-hole","baseline",tuple(frames),self.stage,np.eye(4),"synthetic",self.policy)
        self.assertTrue(any(s.stable and s.depth_fraction>.8 for s in view.surfaces))

    def test_other_surface_normals_are_never_averaged(self):
        scene=Scene(self.stage,self.policy);scene.add(self.views[0],100.1)
        changed=tuple(replace(s, normal=Rotation.from_euler("y",25.,degrees=True).apply(s.normal)) for s in self.views[1].surfaces)
        scene.add(replace(self.views[1],surfaces=changed),100.5)
        track=next(iter(scene.tracks.values()))
        self.assertTrue(track.face_conflict)
        normal=track.representative[1].normal
        self.assertTrue(any(np.allclose(normal,s.normal) for s in changed+self.views[0].surfaces))
        self.assertFalse(scene.readiness(100.5)[0])

    def test_non_detection_at_an_occluded_view_does_not_remove_item(self):
        scene=Scene(self.stage,self.policy);scene.add(self.views[0],100.1)
        occluded=replace(self.views[1],surfaces=(),cells={i:"unknown" for i in self.views[1].cells},heights_mm={})
        scene.add(occluded,100.5)
        self.assertFalse(scene.invalidated)
        self.assertEqual(len(scene.tracks),1)

    def test_confirmed_empty_floor_at_old_object_invalidates_history(self):
        scene=Scene(self.stage,self.policy);scene.add(self.views[0],100.1)
        cells={i:"empty" for i in self.views[1].cells}
        removed=replace(self.views[1],surfaces=(),cells=cells,heights_mm={i:0. for i in cells})
        with self.assertRaises(SceneChanged):scene.add(removed,100.5)
        self.assertTrue(scene.invalidated)
        self.assertFalse(scene.tracks)
        self.assertEqual(len(scene.views),2)

    def test_old_sources_expire_without_timestamp_refresh(self):
        scene=Scene(self.stage,self.policy);scene.add(self.views[0],100.1)
        original=scene.views[0].frames[0].captured_at
        scene.refresh(116.)
        self.assertFalse(scene.tracks)
        self.assertEqual(scene.views[0].frames[0].captured_at,original)
        with self.assertRaises(ValueError):scene.add(replace(self.views[1],observation_id="old"),116.)

    def test_empty_success_requires_measured_floor_and_multiple_views(self):
        session,_=self.fresh_session(item=False)
        result=session.run()
        self.assertEqual(result.status,Stop.FULFILLED)
        self.assertEqual(result.valid_views,3)
        self.assertTrue(result.scene.readiness(101.)[1]["empty_confirmed"])

    def test_visit_limit_is_not_success_or_single_view_fallback(self):
        session,backend=self.fresh_session(policy=replace(self.policy,max_visits=1))
        result=session.run()
        self.assertEqual(result.status,Stop.LIMIT)
        self.assertEqual(len(backend.captures),1)

    def test_no_feasible_candidate_is_distinct_from_success(self):
        session,backend=self.fresh_session()
        original=backend.evaluate
        backend.evaluate=lambda *a:replace(original(*a),checks={"ik":True})
        result=session.run()
        self.assertEqual(result.status,Stop.NO_CANDIDATE)
        self.assertEqual(result.valid_views,1)

    def test_unverified_gripper_saturation_is_partial(self):
        session,backend=self.fresh_session()
        backend.views={k:tuple(replace(f,gripper_mask=None,gripper_source="") for f in v) for k,v in backend.views.items()}
        result=session.run()
        self.assertEqual(result.status,Stop.PARTIAL)
        self.assertGreaterEqual(result.valid_views,3)

    def test_scene_change_event_aborts_without_automatic_motion(self):
        session,backend=self.fresh_session();backend.scene_change="human rearrangement confirmed"
        result=session.run()
        self.assertEqual(result.status,Stop.CHANGED)
        self.assertFalse(backend.moves)

    def test_timeout_and_sensor_failure_have_different_results(self):
        session,backend=self.fresh_session(policy=replace(self.policy,max_seconds=.01))
        self.assertEqual(session.run().status,Stop.LIMIT)
        session,backend=self.fresh_session()
        backend.capture=Mock(side_effect=RuntimeError("sensor failed"))
        self.assertEqual(session.run().status,Stop.ERROR)
        self.assertEqual(backend.capture.call_count,2)

    def test_user_interrupt_is_logged_then_propagated(self):
        session,backend=self.fresh_session();backend.capture=Mock(side_effect=KeyboardInterrupt)
        with self.assertRaises(KeyboardInterrupt):session.run()
        self.assertEqual(session.last_result.status,Stop.USER)
        self.assertFalse(backend.moves)

    def test_raw_recording_keeps_timestamps_depth_masks_and_base_points(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer=Writer(Path(tmp)/"new");writer.view(self.views[0])
            data=json.loads(next(writer.directory.glob("observation-*.json")).read_text())
            with np.load(next(writer.directory.glob("*.npz")),allow_pickle=False) as arrays:
                frame=read_frame(data["frames"][0],arrays)
                np.testing.assert_array_equal(frame.depth_mm,self.views[0].frames[0].depth_mm)
                np.testing.assert_allclose(arrays["points_base_0"],self.views[0].points_base[0])
                self.assertEqual(frame.captured_at,self.views[0].frames[0].captured_at)
            with self.assertRaises(FileExistsError):Writer(writer.directory)

    def test_duplicate_instances_remain_separate_and_relation_bridge_is_blocked(self):
        frames=[]
        for frame in self.backend.views["baseline"]:
            first=frame.detections[0]
            second=np.roll(first.mask,35,axis=1)
            depth=frame.depth_mm.copy();depth[second>0]=480.
            frames.append(replace(frame,depth_mm=depth,detections=(first,replace(first,local_id="second",mask=second))))
        view=process_view("two", "baseline", tuple(frames), self.stage, np.eye(4), "synthetic", self.policy)
        self.assertFalse(view.relations_known)
        scene=Scene(self.stage,self.policy);scene.add(view,100.1)
        self.assertEqual(len(scene.tracks),2)
        self.assertIn("duplicate_class_bridge_unsupported",scene.issues)

    def test_conflicting_above_below_relations_remain_uncertain(self):
        views=[]
        for i,view in enumerate(self.views[:2]):
            first=view.surfaces
            second=tuple(replace(s,label="lip_balm",local_id="second",center=s.center+[80.,0.,0.],
                                 points=s.points+[80.,0.,0.],plane_center=s.plane_center+[80.,0.,0.],
                                 stage_cells=frozenset(c+200 for c in s.stage_cells)) for s in first)
            relation=(("candy_can","lip_balm"),) if i==0 else (("lip_balm","candy_can"),)
            views.append(replace(view,surfaces=first+second,relations=relation,relations_known=True))
        scene=Scene(self.stage,self.policy)
        scene.add(views[0],100.1);scene.add(views[1],100.5)
        self.assertIn("uncertain",scene.relations.values())
        self.assertIn("relation_conflict",scene.issues)

    def test_shared_capture_reuses_exactly_eight_predictions_without_nested_lock(self):
        from lab_entry_vision import LabVision
        class OneLock:
            def __init__(self):self.entered=False
            def __enter__(self):
                if self.entered:raise RuntimeError("nested lock")
                self.entered=True
            def __exit__(self,*_):self.entered=False
        f=self.backend.views["baseline"][0]
        vision=object.__new__(LabVision)
        vision._lock=OneLock();vision._closed=False
        vision._source=SimpleNamespace(intr=f.intrinsics)
        vision._tracker=SimpleNamespace(transform_points=transform_points,angular_error=lambda *_:0.)
        vision._item_model=SimpleNamespace(names={0:"candy_can"})
        vision._imgsz=640;vision._device="cpu";vision._preview=Mock();vision.close=Mock()
        vision._read=Mock(return_value=(np.zeros((120,160,3),np.uint8),f.depth_mm))
        robot=Mock();robot.flange.return_value=f.flange_pose
        found=[{"label":"candy_can","mask":f.detections[0].mask,"conf":.95}]
        record={}
        with patch("lab_entry_vision._predict",return_value=found) as predict:
            frames,error=capture_shared(vision,robot,np.eye(4),self.policy,scan_record=record)
        self.assertEqual(len(frames),8)
        self.assertEqual(predict.call_count,8)
        self.assertEqual(vision._read.call_count,8)
        self.assertEqual(robot.flange.call_count,16)
        self.assertEqual(record['diagnostics']['completed_frames'],8)
        self.assertEqual(record['diagnostics']['stationary_rejected'],0)
        self.assertEqual(record['diagnostics']['calls']['flange_rpc_s'],16)
        vision.close.assert_not_called();robot.gripper.assert_not_called();robot.move.assert_not_called()
        self.assertFalse(frames[0].exposure_sync_verified)
        self.assertLessEqual(frames[0].captured_at,frames[0].pose_at)
        self.assertFalse(error)

    def test_hardware_error_is_reported_and_propagated_to_owner(self):
        session,backend=self.fresh_session();backend.offline=False
        backend.capture=Mock(side_effect=RuntimeError("hardware sensor error"))
        with self.assertRaisesRegex(RuntimeError,"hardware sensor error"):
            session.run(allow_observation_motion=True)
        self.assertEqual(session.last_result.status,Stop.ERROR)
        self.assertFalse(backend.moves)

    def test_actual_gain_does_not_count_duplicate_points_as_new_information(self):
        scene=Scene(self.stage,self.policy);scene.add(self.views[0],100.1)
        repeated=replace(self.views[1],points_base=tuple(np.repeat(p,2,axis=0) for p in self.views[1].points_base))
        gain=scene.add(repeated,100.5)
        self.assertEqual(gain,0.)

    def test_candidate_exhaustion_does_not_report_observation_success(self):
        session,_=self.fresh_session()
        session.candidates=tuple(replace(c,camera_pose=session.baseline.camera_pose.copy()) for c in session.candidates)
        result=session.run()
        self.assertEqual(result.status,Stop.PARTIAL)
        self.assertEqual(result.valid_views,1)
        self.assertIn("후보 소진",result.reason)

    def test_outside_operating_area_detection_does_not_become_stage_item(self):
        frames=[]
        for frame in self.backend.views["baseline"]:
            mask=np.zeros_like(frame.depth_mm,dtype=np.uint8);mask[:5,:5]=255
            frames.append(replace(frame,detections=(Detection("outside","candy_can",mask,.95),)))
        view=process_view("outside","baseline",tuple(frames),self.stage,np.eye(4),"synthetic",self.policy)
        self.assertFalse(view.surfaces)
        self.assertFalse(any("depth_missing" in issue for issue in view.issues))

    def test_borrowed_current_keeps_flange_time_before_slow_joint_query(self):
        from lab_stage_observation.borrowed import BorrowedBackend
        robot=Mock();clock=SimpleNamespace(now=10.)
        robot.flange.return_value=self.backend.views["baseline"][0].flange_pose
        def slow_joints(*_,**__):
            clock.now=12.
            return SimpleNamespace(pos=[0.]*6)
        robot.request.side_effect=slow_joints
        backend=BorrowedBackend(Mock(),robot,np.eye(4),self.policy,phase=lambda:"observing",scene_change=lambda:"")
        with patch("lab_stage_observation.borrowed.time.monotonic",side_effect=lambda:clock.now):
            current=backend.current()
        self.assertEqual(current.observed_at,10.)
        ranked,_=rank_candidates(Scene(self.stage,self.policy),self.candidates,current,clock.now,self.backend.evaluate)
        self.assertTrue(ranked)  # 순위 점수만 계산하며 이 결과로 이동을 허가하지 않는다.
        session,_=self.fresh_session();session.started=clock.now
        session.clock=lambda:clock.now
        session.backend.current=Mock(return_value=current)
        with self.assertRaisesRegex(ValueError,"현재 자세가 오래"):
            session.visit(session.candidates[0])
        self.assertFalse(session.backend.moves)
        robot.gripper.assert_not_called()

    def test_noop_help_import_do_not_import_hardware_or_open_db(self):
        command=[sys.executable,str(ROOT/"scripts/lab_stage_scan.py")]
        for args in ([],["--help"]):
            done=subprocess.run(command+args,capture_output=True,text=True,timeout=10)
            self.assertEqual(done.returncode,0,done.stderr)
        code="import sys; sys.path.insert(0,'scripts'); import lab_stage_scan; import lab_stage_observation.session; assert 'rclpy' not in sys.modules; assert 'pyrealsense2' not in sys.modules; assert 'sqlite3' not in sys.modules"
        done=subprocess.run([sys.executable,"-c",code],cwd=ROOT,capture_output=True,text=True,timeout=10)
        self.assertEqual(done.returncode,0,done.stderr)


if __name__=="__main__":unittest.main()
