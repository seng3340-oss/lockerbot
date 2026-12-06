"""자동 관측 후보의 합성 기하/가상 Session 시험. 실제 장비·DB·모델 추론 없음."""
from dataclasses import replace
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"),str(Path(__file__).resolve().parent)]
from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP
from lab_stage_observation.automatic import AutomaticCandidates
from lab_stage_observation.demo import make_demo, synthetic_frames
from lab_stage_observation.geometry import Stage
from lab_stage_observation.types import Policy, Current, Stop, Intrinsics
from lab_stage_observation.perception import process_view
from lab_stage_observation.planner import Scene
from lab_stage_observation.session import Session
from lab_stage_observation.factory import active_session_factory
from test_lab_stage_handoff import SyntheticBackend


class AutomaticTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        cls.policy = Policy()
        cls.baseline,_,_,cls.calibration = make_demo(cls.teaching,cls.policy)
        cls.stage = Stage.from_teaching(cls.teaching,"synthetic caller teaching",cls.policy.grid_mm)
        # 실제 촬영 위치는 교시 목표와 조금 다르다. 후보 위치는 이 실제 값을 사용해야 한다.
        actual = cls.baseline.camera_pose.copy()
        actual[:3,3] += [1.2,-1.,.8]
        cls.actual_baseline = replace(cls.baseline,camera_pose=actual)
        cls.frames = synthetic_frames(cls.actual_baseline,cls.stage,cls.policy,100.)
        cls.view = process_view("first-baseline","baseline",cls.frames,cls.stage,np.eye(4),"synthetic",cls.policy)

    def scene(self,view=None):
        scene=Scene(self.stage,self.policy)
        scene.add(self.view if view is None else view,100.1)
        return scene

    def current(self):
        return Current(self.actual_baseline.camera_pose,(0.,)*6,100.1)

    def test_initial_slots_are_same_pose_without_ik_or_movement(self):
        automatic=AutomaticCandidates(self.baseline,self.policy)
        slots=automatic.initial_slots()
        self.assertEqual(len(slots),8)
        self.assertEqual(len({c.candidate_id for c in slots}),8)
        self.assertTrue(all(c.target_joints is None for c in slots))
        for slot in slots:np.testing.assert_equal(slot.camera_pose,self.baseline.camera_pose)
        self.assertEqual(automatic.last_metadata["status"],"awaiting_baseline_rgbd")
        with self.assertRaisesRegex(ValueError,"initial_stationary_baseline_required"):
            automatic(Scene(self.stage,self.policy),self.current())

    def test_actual_depth_fov_and_operating_rectangle_derive_translation_and_limits(self):
        automatic=AutomaticCandidates(self.baseline,self.policy)
        candidates=automatic(self.scene(),self.current())
        metadata=automatic.last_metadata
        intr=self.frames[-1].intrinsics
        fov=min(2*math.atan(intr.width/(2*intr.fx)),2*math.atan(intr.height/(2*intr.fy)))
        expected=min(250./8.,metadata["measured_standoff_mm"]*math.tan(fov/16.))
        self.assertAlmostEqual(metadata["angle_budget_rad"],fov/16.)
        self.assertAlmostEqual(metadata["radius_mm"],expected)
        self.assertAlmostEqual(metadata["measured_standoff_mm"],500.8,places=4)
        self.assertEqual(metadata["operating_sides_mm"],[340.,250.])
        self.assertEqual(metadata["path_reference_mm"],[325.,0.,0.])
        self.assertEqual(metadata["geometric_center_mm"],[365.,0.,0.])
        self.assertEqual(metadata["source_observation_id"],"first-baseline")
        self.assertFalse(metadata["physical_path_validated"])
        self.assertFalse(metadata["physical_boundary_confirmed"])
        for candidate in candidates:
            self.assertIsNone(candidate.target_joints)
            self.assertAlmostEqual(np.linalg.norm(candidate.camera_pose[:3,3]-self.actual_baseline.camera_pose[:3,3]),expected)
        # 코너 방향은 사각형 비율을 반영한다. 원형 45도 간격을 강제하지 않는다.
        direction=metadata["stage_local_directions"][0]
        self.assertAlmostEqual(abs(direction[0]/direction[1]),340./250.)

    def test_new_scene_changes_aim_within_derived_limits_without_changing_seed_positions(self):
        automatic=AutomaticCandidates(self.baseline,self.policy)
        scene=self.scene();scene.tracks={};scene.relations={}
        scene.cells={i:("unknown" if p[0]<325. else "empty") for i,p in enumerate(scene.stage.grid)}
        first=automatic(scene,self.current())
        scene.cells={i:("unknown" if p[0]>420. else "empty") for i,p in enumerate(scene.stage.grid)}
        second=automatic(scene,self.current())
        self.assertTrue(any(not np.allclose(a.camera_pose[:3,:3],b.camera_pose[:3,:3]) for a,b in zip(first,second)))
        for a,b in zip(first,second):np.testing.assert_equal(a.camera_pose[:3,3],b.camera_pose[:3,3])
        self.assertEqual(automatic.last_metadata["source_observation_id"],"first-baseline")
        self.assertEqual(automatic.last_metadata["source_captured_at"],[f.captured_at for f in self.frames])

    def test_prediction_mask_does_not_become_field_verified(self):
        model=SimpleNamespace(mask=Mock(return_value=np.zeros((120,160),bool)),source="synthetic estimate",verified=False)
        automatic=AutomaticCandidates(self.baseline,self.policy,gripper_projection=model)
        candidates=automatic(self.scene(),self.current())
        self.assertTrue(all(c.gripper_mask is not None for c in candidates))
        self.assertTrue(all(not c.gripper_source for c in candidates))
        self.assertFalse(automatic.last_metadata["physical_path_validated"])
        self.assertGreaterEqual(model.mask.call_count,1)

    def test_missing_depth_future_timestamps_and_invalid_points_never_get_fake_distance(self):
        for case in ("missing", "future", "nan", "moving"):
            view=self.view
            if case=="missing":
                view=replace(view,points_base=tuple(np.empty((0,3)) for _ in self.frames),
                             valid_depth=tuple(np.zeros((120,160),bool) for _ in self.frames))
            elif case=="future":
                view=replace(view,frames=(replace(self.frames[0],captured_at=101.),*self.frames[1:]))
            elif case=="nan":
                clouds=list(view.points_base);clouds[0]=np.array([[np.nan,0.,0.]])
                view=replace(view,points_base=tuple(clouds))
            elif case=="moving":
                view=replace(view,frames=(replace(self.frames[0],stationary=False),*self.frames[1:]))
            scene=Scene(self.stage,self.policy);scene.views=[view]
            automatic=AutomaticCandidates(self.baseline,self.policy)
            with self.subTest(case=case),self.assertRaises(ValueError):automatic(scene,self.current())
            self.assertEqual(automatic.last_metadata["status"],"unavailable")

    def test_too_small_derived_radius_is_not_inflated_to_fake_distinct_views(self):
        tight=replace(self.baseline,intrinsics=Intrinsics(160,120,2000.,2000.,80.,60.))
        frames=synthetic_frames(tight,self.stage,self.policy,100.)
        view=process_view("tight","baseline",frames,self.stage,np.eye(4),"synthetic",self.policy)
        scene=Scene(self.stage,self.policy);scene.views=[view]
        automatic=AutomaticCandidates(tight,self.policy)
        with self.assertRaisesRegex(ValueError,"derived_radius_not_distinct"):
            automatic(scene,self.current())
        self.assertLess(automatic.last_metadata["radius_mm"],self.policy.duplicate_position_mm)

    def test_upward_or_parallel_camera_is_not_used_as_a_fake_observation_path(self):
        for rotation in (np.eye(3),np.array([[0.,0.,1.],[0.,1.,0.],[-1.,0.,0.]])):
            actual=self.view.camera_poses[-1].copy();actual[:3,:3]=rotation
            view=replace(self.view,camera_poses=tuple(actual.copy() for _ in self.frames))
            scene=Scene(self.stage,self.policy);scene.views=[view]
            with self.assertRaises(ValueError):AutomaticCandidates(self.baseline,self.policy)(scene,self.current())

    def test_dynamic_synthetic_session_collects_three_views_and_prepares_only_selected_candidates(self):
        backend=SyntheticBackend(self.teaching,self.policy,self.baseline)
        backend.geometric_ranking=True
        backend.prepare_candidate=Mock(side_effect=lambda c,current:replace(c,target_joints=(1.,)*6))
        evaluate=backend.evaluate;backend.evaluate=Mock(side_effect=evaluate)
        automatic=AutomaticCandidates(self.baseline,self.policy)
        session=Session(self.teaching,automatic.initial_slots(),self.baseline,np.eye(4),"synthetic",backend,
                        policy=self.policy,clock=backend.clock,candidate_provider=automatic)
        result=session.run()
        self.assertEqual(result.status,Stop.FULFILLED,result.reason)
        self.assertEqual(result.valid_views,3)
        self.assertEqual(backend.capture_calls,3)
        self.assertEqual(len(backend.moves),2)
        self.assertEqual(backend.prepare_candidate.call_count,2)
        self.assertEqual(backend.evaluate.call_count,2)
        events=[e for e in result.events if e["event"]=="candidates_regenerated"]
        self.assertEqual(len(events),2)
        self.assertTrue(all(e["derivation"]["physical_path_validated"] is False for e in events))

    def test_factory_automatic_mode_needs_no_manual_eight_poses_or_adaptive_limits(self):
        teaching={**self.teaching,"tray_scan":{"tcp":self.frames[0].flange_pose,"joints":[0.]*6}}
        backend=SyntheticBackend(teaching,self.policy,self.actual_baseline)
        prepare=Mock(side_effect=lambda c,current,context:replace(c,target_joints=(1.,)*6))
        factory=active_session_factory({"runtime":{"validation_mode":"native"},"candidate_generation":{"mode":"from_baseline_rgbd"}},
            backend_factory=lambda context,policy:backend,intrinsics=self.baseline.intrinsics,flange_tcp=np.eye(4),
            calibration_source="synthetic",prepare_candidate=prepare)
        session=factory({"teaching":teaching,"calibration":np.eye(4),"robot":Mock()})
        prepare.assert_not_called()
        result=session.run()
        self.assertEqual(result.status,Stop.FULFILLED,result.reason)
        self.assertEqual(backend.capture_calls,3)
        self.assertEqual(prepare.call_count,2)


if __name__ == "__main__":
    unittest.main()
