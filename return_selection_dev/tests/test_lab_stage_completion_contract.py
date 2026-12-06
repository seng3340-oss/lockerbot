"""최신 수납 연결의 보류 목록/실패 목록/실제 파지 직전 시각 계약. 모든 동작과 기록은 Mock."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np

sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'scripts'),str(Path(__file__).resolve().parent)]
from lab_model_layout import cabinet_positions,REFERENCE_UPPER_GRIP
from lab_entry_vision import ItemDetection
from lab_tray_types import TrayObservation,TrayResult,TrayPlanExpired
from lab_tray_flow import store_tray,ObservationStopped
from lab_tray_integration import run_entry_tray
import test_lab_stage_handoff as fixtures


def clear(label):
    return TrayObservation((),np.empty((0,3)),np.array([],dtype=str),100.,1.,detected_labels=(label,),
                           scan_detections=[ItemDetection(label,(365.,0.,20.),40.,0.)],overlap_detected=False)


class CompletionContractTests(unittest.TestCase):
    def flow(self,*,record_progress=True,failed=(),bad_metadata=False):
        observations=[clear('candy_can'),clear('lip_balm')]
        class Provider:
            calls=0
            def __call__(self,**kwargs):
                self.current=observations[self.calls];self.calls+=1;return self.current
            def metadata_for(self,obs):
                assert obs is self.current
                if bad_metadata:return []
                return dict(known_labels=('candy_can','lip_balm'),eligible_labels=obs.detected_labels,
                            deferred_labels=('lip_balm',) if self.calls==1 else (),
                            unobserved_labels=('lip_balm',) if self.calls==1 else ())
            def validate_for_execution(self,obs):
                assert obs is self.current
        provider=Provider();executor=Mock();executor.in_hand=False;executor.last_failures=()
        executor.record_spy=executor.record
        def normal(obs,record):
            if record_progress:
                for label in obs.detected_labels:record(label,'BELONGING','mock-only')
            return list(failed)
        with redirect_stdout(io.StringIO()):
            result=store_tray(Mock(),Mock(),np.eye(4),cabinet_positions(REFERENCE_UPPER_GRIP),Mock(),executor,
                              normal,lambda *a:10.,-10.,observation_provider=provider)
        return result,provider,executor

    def test_deferred_item_requires_new_observation_before_complete(self):
        result,provider,executor=self.flow()
        self.assertTrue(result.complete)
        self.assertEqual(provider.calls,2)
        self.assertEqual(result.stored,('candy_can','lip_balm'))
        self.assertEqual(executor.record_spy.call_count,2)

    def test_no_progress_keeps_deferred_without_infinite_rescan(self):
        result,provider,executor=self.flow(record_progress=False)
        self.assertFalse(result.complete)
        self.assertEqual(result.deferred,('candy_can','lip_balm'))
        self.assertEqual(provider.calls,1)
        executor.record_spy.assert_not_called()

    def test_original_failure_list_is_not_treated_as_normal_completion(self):
        result,provider,_=self.flow(record_progress=False,failed=('candy_can',))
        self.assertFalse(result.complete)
        self.assertEqual(result.failed,('candy_can',))
        self.assertIn('candy_can',result.item_failures())
        self.assertEqual(provider.calls,1)

    def test_unknown_partial_still_maps_to_latest_session_failure(self):
        self.assertEqual(TrayResult(reason='no candidates').item_failures(),('물품',))
        self.assertEqual(TrayResult(complete=True).item_failures(),())

    def test_malformed_handoff_metadata_is_not_silently_ignored(self):
        with self.assertRaisesRegex(TypeError,'metadata_for'):self.flow(bad_metadata=True)

    def make_handoff(self):
        provider,context,sessions,backends=fixtures.HandoffTests().setup_factory()
        with redirect_stdout(io.StringIO()):observation=provider(**context)
        return provider,observation,sessions[0],backends[0]

    def test_pick_guard_accepts_original_approach_pose_without_requiring_nbview(self):
        provider,obs,session,backend=self.make_handoff()
        backend.position=session.candidates[-1]
        provider.validate_pick(obs,'candy_can')
        self.assertEqual(provider.metadata_for(obs)['eligible_labels'],('candy_can',))

    def test_expiry_during_drawer_planning_revokes_handoff_for_reobservation(self):
        provider,obs,_,backend=self.make_handoff();stamp=obs.observed_at
        backend.now+=16.
        with self.assertRaises(TrayPlanExpired):provider.validate_pick(obs,'candy_can')
        self.assertEqual(obs.observed_at,stamp)
        with self.assertRaises(ObservationStopped):provider.metadata_for(obs)

    def test_rpc_time_is_included_in_pick_guard(self):
        provider,obs,_,backend=self.make_handoff();original=backend.current
        def slow_current():
            backend.now+=16.;return original()
        backend.current=slow_current
        with self.assertRaises(TrayPlanExpired):provider.validate_pick(obs,'candy_can')

    def test_confirmed_scene_change_before_pick_invalidates_history(self):
        provider,obs,_,backend=self.make_handoff();moves=len(backend.moves)
        backend.change='confirmed rearrangement'
        with self.assertRaises(ObservationStopped):provider.validate_pick(obs,'candy_can')
        self.assertTrue(provider.last_result.scene.invalidated)
        self.assertEqual(len(backend.moves),moves)

    def test_real_integration_preserves_latest_session_error_result_and_original_exception(self):
        from lab_stage_observation.types import Result, Stop
        for error, status in ((RuntimeError("synthetic original sensor error"), Stop.ERROR), (KeyboardInterrupt(), Stop.USER)):
            with self.subTest(status=status):
                scene = SimpleNamespace(original_times=(100., 101.))
                current = Result(status, "synthetic stopped result", scene, (), 1, 1)
                provider = SimpleNamespace(sessions=[SimpleNamespace(last_result=current)], last_result=None,
                    validate_for_execution=Mock(), validate_pick=Mock(), metadata_for=Mock())
                motion, vision, record = Mock(), Mock(), Mock()
                with patch("lab_tray_flow.store_tray", side_effect=error):
                    with self.assertRaises(type(error)) as caught:
                        run_entry_tray(motion=motion, vision=vision, calibration=np.eye(4),
                            teaching=cabinet_positions(REFERENCE_UPPER_GRIP), floors={}, level_order=(2,),
                            correction=-10., record=record, wait_rearrangement=Mock(), observation_provider=provider)
                self.assertIs(error, caught.exception)
                self.assertIs(error, motion.tray_execution_error)
                self.assertIs(current, motion.tray_observation_result)
                self.assertEqual((current,), motion.tray_observation_history)
                self.assertEqual((100., 101.), current.scene.original_times)
                self.assertFalse(motion.tray_auto_recovery_allowed)
                record.assert_not_called(); vision.close.assert_not_called()
                self.assertFalse(motion.robot.mock_calls)

    def test_current_result_fallback_respects_explicit_context_and_does_not_revive_older_session(self):
        from lab_tray_integration import _observation_context
        from lab_stage_observation.types import Result, Stop
        older = Result(Stop.FULFILLED, "previous", None, (), 1, 1)
        newest = Result(Stop.ERROR, "current", None, (), 1, 1)
        explicit = Result(Stop.USER, "explicit error context", None, (), 1, 1)
        result_context = Result(Stop.PARTIAL, "explicit returned context", None, (), 1, 1)
        provider = SimpleNamespace(sessions=[SimpleNamespace(last_result=older), SimpleNamespace(last_result=newest)], last_result=None)
        motion = SimpleNamespace()
        _observation_context(motion,provider)
        self.assertIs(newest,motion.tray_observation_result)
        self.assertEqual((older,newest),motion.tray_observation_history)
        provider.last_result=older
        _observation_context(motion,provider)
        self.assertIs(older,motion.tray_observation_result)  # 실제 provider 결과를 fallback보다 우선.
        value=_observation_context(motion,provider,TrayResult(observation_result=result_context),observation_result=explicit)
        self.assertIs(result_context,value.observation_result)
        self.assertIs(result_context,motion.tray_observation_result)
        _observation_context(motion,provider,observation_result=explicit)
        self.assertIs(explicit,motion.tray_observation_result)
        provider.last_result=None;provider.sessions[-1].last_result=None
        _observation_context(motion,provider)
        self.assertIsNone(motion.tray_observation_result)
        self.assertEqual((older,),motion.tray_observation_history)

    def test_opaque_active_normal_callback_is_rejected_before_actions(self):
        motion=Mock();record=Mock()
        with self.assertRaisesRegex(TypeError,'guarded_motion'):
            run_entry_tray(motion=motion,vision=Mock(),calibration=np.eye(4),teaching={},floors={},
                           level_order=(2,),correction=-10.,record=record,wait_rearrangement=Mock(),
                           observation_provider=Mock(),normal_store=lambda items,save:None)
        self.assertFalse(motion.mock_calls);record.assert_not_called()


if __name__=='__main__':unittest.main()
