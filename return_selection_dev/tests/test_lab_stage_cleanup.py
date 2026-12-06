"""불필요 차단 제거 회귀. 합성 RGB-D/기하만 사용하며 장비·DB를 열지 않는다."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(Path(__file__).resolve().parent)]
from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP
from lab_stage_observation.types import Policy, Current
from lab_stage_observation.demo import make_demo
from lab_stage_observation.geometry import Stage
from lab_stage_observation.freshness import observation_fresh
from lab_stage_observation.perception import process_view, foreground_cells
from lab_stage_observation.planner import Scene, rank_candidates


class CleanupTests(unittest.TestCase):
    def setUp(self):
        self.teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        self.policy = Policy(retain_overview_history=True)
        self.base, self.candidates, self.backend, self.calibration = make_demo(self.teaching,self.policy)
        self.stage = Stage.from_teaching(self.teaching,"synthetic")

    def view(self,index,*,noisy=False,stage=None,raise_floor=False):
        c = (self.base,*self.candidates)[index]
        frames = []
        for j,f in enumerate(self.backend.views[c.candidate_id]):
            depth=f.depth_mm.copy()
            if noisy and j==0:
                depth[50,40]-=20.;depth[80,120]-=20.
            if raise_floor:
                depth-=10.  # 합성 조건이며 실물 Base Z를 지정한 값이 아니다.
            frames.append(replace(f,depth_mm=depth))
        return process_view(str(index),c.candidate_id,tuple(frames),stage or self.stage,
                            self.calibration,"synthetic",self.policy)

    def test_native_age_is_same_at_scene_registration_and_handoff(self):
        p=replace(self.policy,retain_overview_history=False)
        original=self.view(0)
        frames=tuple(replace(f,captured_at=84.9+i*(15.1/7)) for i,f in enumerate(original.frames))
        view=replace(original,frames=frames)
        self.assertTrue(observation_fresh(frames,100.,15.,reference="batch"))
        self.assertFalse(observation_fresh(frames,100.,15.,reference="all_frames"))
        scene=Scene(self.stage,p,age_reference="batch")
        scene.add(view,100.)
        self.assertEqual(scene.readiness(100.)[1]["recent_grasp_views"],1)
        scene.refresh(115.1)
        self.assertFalse(scene.active_views)
        with self.assertRaisesRegex(ValueError,"오래된"):
            Scene(self.stage,p).add(view,100.)
        future=replace(frames[0],captured_at=100.01)
        self.assertFalse(observation_fresh((future,*frames[1:]),100.,15.,reference="batch"))

    def test_two_specks_in_one_frame_no_longer_block_all_24_frames(self):
        scene=Scene(self.stage,self.policy)
        for i in range(3):
            view=self.view(i,noisy=i==0)
            self.assertNotIn("unlabelled_foreground",view.issues)
            scene.add(view,101.)
        self.assertTrue(scene.readiness(101.)[0])

    def test_real_connected_foreground_patch_is_not_erased_as_noise(self):
        x,y=np.meshgrid(np.arange(230.,261.,1.),np.arange(20.,51.,1.))
        points=np.column_stack((x.ravel(),y.ravel(),np.full(x.size,20.)))
        self.assertGreater(len(foreground_cells(points,self.stage)),1)
        self.assertFalse(foreground_cells(points[[0,-1]],self.stage))

    def test_later_confirmed_empty_or_known_object_resolves_old_unknown_patch(self):
        scene=Scene(self.stage,self.policy)
        original=self.view(0)
        cell=next(k for k,v in original.cells.items() if v=="empty")
        old=replace(original,issues=("unlabelled_foreground",),
                    settings={**original.settings,"unlabelled_foreground_cells":[cell]})
        scene.add(old,101.)
        self.assertIn("unlabelled_foreground",scene.scene_issues())
        scene.add(self.view(1),101.)
        self.assertNotIn("unlabelled_foreground",scene.scene_issues())

    def test_unobserved_depth_does_not_resolve_unknown_patch(self):
        scene=Scene(self.stage,self.policy)
        original=self.view(0)
        cell=next(k for k,v in original.cells.items() if v=="empty")
        scene.add(replace(original,issues=("unlabelled_foreground",),
            settings={**original.settings,"unlabelled_foreground_cells":[cell]}),101.)
        new=self.view(1)
        scene.add(replace(new,cells={k:"unknown" for k in new.cells},surfaces=()),101.)
        self.assertIn("unlabelled_foreground",scene.scene_issues())

    def test_no_stage_in_image_candidate_never_requests_ik(self):
        upside=self.candidates[0].camera_pose.copy()
        upside[:3,:3]=np.eye(3)
        candidates=[replace(c,camera_pose=upside.copy(),target_joints=None) for c in self.candidates]
        evaluator=Mock(side_effect=AssertionError("무의미 후보 IK 금지"))
        ranked,rejected=rank_candidates(Scene(self.stage,self.policy),candidates,
            Current(self.base.camera_pose,(0.,)*6,100.),100.,evaluator,geometric_only=True)
        self.assertFalse(ranked)
        self.assertEqual(len(rejected),8)
        self.assertTrue(all(r["reason"]=="stage_not_visible" for r in rejected))
        evaluator.assert_not_called()

    def test_native_foreground_height_does_not_veto_normal_items_on_low_platform(self):
        from lab_drawer_space import OCCUPIED_HEIGHT_MM
        view=self.view(0,raise_floor=True)
        self.assertEqual(view.settings["foreground_height_mm"],OCCUPIED_HEIGHT_MM)
        self.assertNotIn("unlabelled_foreground",view.issues)
        self.assertFalse(all(value=="empty" for value in view.cells.values()))
        self.assertFalse(self.stage.physical_boundary_confirmed)

    def test_explicit_surface_plane_keeps_operating_center_and_boundary(self):
        record=dict(point_base_mm=[325.,0.,10.],normal_base=[0.,0.,1.],source="synthetic plane only")
        stage=Stage.from_teaching(self.teaching,"synthetic",surface_reference=record)
        np.testing.assert_equal(stage.corners,self.stage.corners)
        np.testing.assert_equal(stage.observation_center,self.stage.observation_center)
        np.testing.assert_equal(stage.geometric_center,self.stage.geometric_center)
        self.assertFalse(stage.physical_boundary_confirmed)
        view=self.view(0,stage=stage,raise_floor=True)
        self.assertNotIn("unlabelled_foreground",view.issues)
        self.assertGreater(sum(v=="empty" for v in view.cells.values()),len(view.cells)*.8)
        supplied={**self.teaching,"tray_surface_reference":{**record,"point_base_mm":[325.,0.,12.]}}
        self.assertEqual(Stage.from_teaching(supplied,"caller",surface_reference=record).surface_origin[2],12.)


if __name__ == "__main__":
    unittest.main()
