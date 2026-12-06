"""원본 검사 재사용과 중복 RPC 제거. 합성 자료/Mock만 사용한다."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(Path(__file__).resolve().parent)]
from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP
from lab_stage_observation.types import Policy, Current, Stop
from lab_stage_observation.demo import make_demo
from lab_stage_observation.geometry import Stage
from lab_stage_observation.perception import process_view
from lab_stage_observation.planner import Scene, rank_candidates
from lab_stage_observation.factory import active_session_factory
from test_lab_stage_handoff import SyntheticBackend


class NativeEfficiencyTests(unittest.TestCase):
    def setUp(self):
        self.teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        self.policy = Policy()
        self.base, self.candidates, self.backend, self.calibration = make_demo(self.teaching, self.policy)
        self.stage = Stage.from_teaching(self.teaching, "synthetic", self.policy.grid_mm)

    def view(self, index=0):
        candidate = (self.base, *self.candidates)[index]
        return process_view(str(index), candidate.candidate_id, self.backend.views[candidate.candidate_id],
                            self.stage, self.calibration, "synthetic", self.policy)

    def test_geometry_ranking_does_not_call_controller_or_require_all_candidate_ik(self):
        evaluate = Mock(side_effect=AssertionError("순위 계산 중 controller 조회 금지"))
        candidates = tuple(replace(c, target_joints=None) for c in self.candidates)
        current = Current(self.base.camera_pose, (0.,)*6, 100.)
        ranked, rejected = rank_candidates(Scene(self.stage, self.policy), candidates, current, 100., evaluate,
                                           geometric_only=True, gripper_blocking=False)
        self.assertEqual(len(ranked), 8, rejected)
        self.assertTrue(all(r.evidence is None for r in ranked))
        self.assertTrue(all("camera_displacement_proxy_not_joint_cost" in r.reasons for r in ranked))
        evaluate.assert_not_called()

    def test_factory_and_adaptive_update_prepare_only_two_selected_views(self):
        teaching = dict(self.teaching, tray_scan={"tcp": self.backend.views["baseline"][0].flange_pose,
                                                  "joints": [0.]*6})
        config = {"runtime": {"validation_mode": "native"}, "policy": {},
                  "adaptive": {"max_aim_shift_mm": 40., "max_rotation_deg": 4.},
                  "candidates": [{"id": c.candidate_id, "rotation_base_xyz_deg": [0., 0., 0.],
                                  "translation_base_mm": [float((i+1)*25), 0., 0.]}
                                 for i, c in enumerate(self.candidates)]}
        backend = SyntheticBackend(teaching, self.policy, self.base)
        original_evaluate = backend.evaluate
        backend.evaluate = Mock(side_effect=original_evaluate)
        prepare = Mock(side_effect=lambda candidate, current, context: replace(candidate, target_joints=(1.,)*6))
        factory = active_session_factory(config, backend_factory=lambda context, policy: backend,
                    intrinsics=self.base.intrinsics, flange_tcp=np.eye(4), calibration_source="synthetic",
                    prepare_candidate=prepare)
        session = factory({"teaching": teaching, "calibration": np.eye(4), "robot": Mock()})
        prepare.assert_not_called()
        result = session.run()
        self.assertEqual(result.status, Stop.FULFILLED)
        self.assertEqual(result.valid_views, 3)
        self.assertEqual(prepare.call_count, 2)
        self.assertEqual(backend.evaluate.call_count, 2)
        self.assertEqual(backend.capture_calls, 3)

    def test_baseline_without_saved_joints_uses_same_lazy_native_preparation(self):
        from lab_stage_observation.session import Session
        backend = SyntheticBackend(self.teaching,self.policy,self.candidates[-1])
        backend.geometric_ranking = True
        backend.prepare_candidate = Mock(side_effect=lambda c,current:replace(c,target_joints=(1.,)*6))
        session = Session(self.teaching,self.candidates,replace(self.base,target_joints=None),
                          np.eye(4),"synthetic",backend,policy=self.policy,clock=backend.clock)
        session.started=backend.clock()
        self.assertTrue(session.visit(session.baseline))
        backend.prepare_candidate.assert_called_once()
        self.assertEqual(backend.prepare_candidate.call_args.args[0].candidate_id,"baseline")
        self.assertEqual(len(backend.moves),1)
        self.assertEqual(session.last_candidate.target_joints,(1.,)*6)

    def test_approximate_gripper_prediction_penalizes_without_vetoing_every_candidate(self):
        mask = np.ones((120, 160), bool)
        candidate = replace(self.candidates[0], target_joints=None, gripper_mask=mask, gripper_source="")
        current = Current(self.base.camera_pose, (0.,)*6, 100.)
        ranked, rejected = rank_candidates(Scene(self.stage, self.policy), [candidate], current, 100., None,
                                            geometric_only=True, gripper_blocking=False)
        self.assertEqual(len(ranked), 1, rejected)
        self.assertEqual(ranked[0].occlusion, 1.)
        self.assertIn("gripper_unverified", ranked[0].reasons)

    def test_original_prepare_error_is_preserved_without_card_tracker_import_path(self):
        from lab_stage_observation.session import Session
        backend=SyntheticBackend(self.teaching,self.policy,self.base)
        backend.geometric_ranking=True
        backend.offline=False
        error=RuntimeError("synthetic controller failure")
        backend.prepare_candidate=Mock(side_effect=error)
        session=Session(self.teaching,self.candidates,self.base,np.eye(4),"synthetic",backend,
                        policy=self.policy,clock=backend.clock)
        session.visit=Mock(return_value=True)
        with patch.dict(sys.modules,{"track_card_v2":None}):
            with self.assertRaises(RuntimeError) as caught:
                session.run(allow_observation_motion=True)
        self.assertIs(caught.exception,error)
        self.assertEqual(session.last_result.status,Stop.ERROR)
        self.assertFalse(backend.moves)

    def test_borrowed_capture_preserves_native_stationary_without_sdk_relabelling(self):
        from lab_stage_observation.borrowed import BorrowedBackend
        source="native_stationary_before_after_flange"
        frames=tuple(replace(f,exposure_sync_verified=False,timestamp_source=source,
                            scan_settings={"native_stationary_verified":True},
                            sensor_metadata={"verification":source}) for f in self.backend.views["baseline"])
        def capture(*args,scan_record,**kwargs):
            scan_record.update(frames=frames,detections=[],scan_error="",source=source)
            return frames,""
        backend=BorrowedBackend(Mock(),Mock(),self.calibration,self.policy,
                    phase=lambda:"observing",scene_change=lambda:"",frame_metadata=lambda f:f)
        backend.geometric_ranking=True
        with patch("lab_stage_observation.borrowed.capture_shared",side_effect=capture):
            output=backend.capture_overview(self.base,15.)
        self.assertTrue(all(a is b for a,b in zip(frames,output)))
        self.assertTrue(all(not f.exposure_sync_verified for f in output))
        backend.robot.close.assert_not_called()

    def test_storage_reuses_original_analysis_only_for_same_observation_policy_and_method(self):
        import contextlib, io
        from test_lab_stage_handoff import HandoffTests
        from lab_tray_flow import store_tray
        provider,context,_,_=HandoffTests().setup_factory()
        executor=Mock();executor.in_hand=False;executor.last_failures=()
        def normal_store(observation,record):
            for item in observation.scan_detections:
                record(item.label,"BELONGING","synthetic")
        with patch("lab_tray_flow.analyze_overlap",side_effect=AssertionError("같은 분석 중복 계산")),contextlib.redirect_stdout(io.StringIO()):
            result=store_tray(context["vision"],context["robot"],context["calibration"],context["teaching"],Mock(),executor,
                    normal_store,lambda *a:10.,-10.,policy=context["policy"],observation_provider=provider)
        self.assertTrue(result.complete)
        handoff=provider.handoffs[-1]
        self.assertIs(provider.analysis_for(handoff["observation"],policy=context["policy"],method="center_normal",
                                          table_z=handoff["analysis_table_z"]),handoff["analysis"])
        self.assertIsNone(provider.analysis_for(handoff["observation"],policy=context["policy"],method="reflection",
                                               table_z=handoff["analysis_table_z"]))
        self.assertIsNone(provider.analysis_for(handoff["observation"],policy=replace(context["policy"]),method="center_normal",
                                               table_z=handoff["analysis_table_z"]))

    def test_scene_reuses_integrated_data_until_active_views_change(self):
        scene = Scene(self.stage, self.policy)
        scene.add(self.view(), 100.1)
        tracks = scene.tracks
        scene.readiness(100.2)
        scene.readiness(100.3)
        self.assertIs(scene.tracks, tracks)
        scene.refresh(116.)
        self.assertFalse(scene.tracks)
        self.assertFalse(scene.active_views)

    def test_overview_history_never_refreshes_capture_time_or_grants_recent_grasp_data(self):
        policy = replace(self.policy, retain_overview_history=True)
        scene = Scene(self.stage, policy)
        view = self.view()
        stamp = view.frames[0].captured_at
        scene.add(view, 100.1)
        _, metrics = scene.readiness(116.)
        self.assertEqual(len(scene.active_views), 1)
        self.assertEqual(view.frames[0].captured_at, stamp)
        self.assertEqual(metrics["recent_grasp_views"], 0)
        self.assertFalse(scene.readiness(116.)[0])
        scene.invalidate("synthetic rearrangement")
        self.assertFalse(scene.active_views)
        self.assertFalse(scene.tracks)

    def test_native_runtime_budget_returns_limit_but_rpc_errors_keep_identity(self):
        from lab_stage_observation.session import Session
        from lab_stage_observation.runtime import ExistingRuntime
        from test_lab_stage_runtime import native_fixture
        for failure in (None, TimeoutError("synthetic RPC timeout"), RuntimeError("synthetic RPC failure")):
            with self.subTest(failure=type(failure).__name__):
                clock = [100.]
                config, robot, context, candidate, current, _ = native_fixture()
                runtime = ExistingRuntime(config, clock=lambda: clock[0])
                runtime.flange_tcp(context)
                def tcp():
                    clock[0] += 1.2  # 2초 native RPC 기한 이내지만 남은 관측 예산 1초를 초과한다.
                    if failure is not None:
                        raise failure
                    return [0., 0., 250., 0., 0., 0.], 0
                robot.tcp.side_effect = tcp
                class Backend:
                    offline = False
                    geometric_ranking = True
                    def current(self): return replace(current, observed_at=clock[0])
                    def changed(self): return ""
                    def evaluate(self, target, snapshot, now):
                        return runtime.evaluate_route(target, snapshot, now, context=context)
                    def move(self, target, proof, deadline):
                        return runtime.move_checked(target, proof, deadline, context=context)
                    def capture_overview(self, *args):
                        raise AssertionError("상한/실제 RPC 오류 뒤 촬영 금지")
                writer = Mock()
                writer.event.side_effect = OSError("synthetic optional event log failure")
                session = Session(self.teaching, self.candidates, replace(candidate, candidate_id="baseline"),
                    self.calibration, "synthetic", Backend(), policy=replace(self.policy, max_seconds=1., duplicate_position_mm=1.),
                    clock=lambda: clock[0], writer=writer)
                if failure is None:
                    result = session.run(allow_observation_motion=True)
                    self.assertEqual(result.status, Stop.LIMIT)
                    self.assertIs(result, session.last_result)
                else:
                    with self.assertRaises(type(failure)) as caught:
                        session.run(allow_observation_motion=True)
                    self.assertIs(failure, caught.exception)
                    self.assertEqual(session.last_result.status, Stop.ERROR)
                self.assertTrue(any(event["event"] == "event_sink_error" for event in session.events))
                robot.move_camera_view.assert_not_called()
                writer.view.assert_not_called()

    def test_optional_event_sink_io_error_is_diagnostic_and_user_interrupt_is_preserved(self):
        from lab_stage_observation.session import Session
        writer = Mock(); writer.event.side_effect = OSError("synthetic event sink closed")
        session = Session(self.teaching, self.candidates, self.base, self.calibration, "synthetic", self.backend,
                          policy=self.policy, clock=self.backend.clock, writer=writer)
        session.event("synthetic")
        self.assertEqual(["synthetic", "event_sink_error"], [event["event"] for event in session.events])
        self.assertEqual(session.events[0]["at"], session.events[1]["at"])
        interrupt = KeyboardInterrupt()
        writer.event.side_effect = interrupt
        with self.assertRaises(KeyboardInterrupt) as caught:
            session.event("synthetic interrupt")
        self.assertIs(interrupt, caught.exception)


if __name__ == "__main__":
    unittest.main()
