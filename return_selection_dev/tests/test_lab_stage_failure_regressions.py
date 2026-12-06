"""수납 시행착오를 참고한 관측 오류/인계 재사용 회귀 시험. 모든 장비는 모의 객체."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock,patch

sys.path[:0]=[str(Path(__file__).resolve().parents[2]/'scripts'),str(Path(__file__).resolve().parent)]
import test_lab_stage_handoff as fixtures
from lab_entry_vision import LabVisionError,LabVisionTimeout
from lab_tray_flow import ObservationStopped
from lab_stage_observation.types import Stop
import lab_stage_observation.handoff as handoff_module
import lab_stage_observation.session as session_module


class FailureRegressionTests(unittest.TestCase):
    def provider(self):
        return fixtures.HandoffTests().setup_factory()

    def invoke(self,provider,context):
        with redirect_stdout(io.StringIO()):return provider(**context)

    def test_unclassified_hardware_error_is_not_automatically_retried(self):
        provider,context,_,_=self.provider()
        session=provider.session_factory(context);backend=session.backend;backend.offline=False
        error=RuntimeError('synthetic controller state 6 / unknown cause')
        backend.capture=Mock(side_effect=error)
        with self.assertRaises(RuntimeError) as caught:session.run(allow_observation_motion=True)
        self.assertEqual(backend.capture.call_count,1)
        self.assertIs(caught.exception,error)
        self.assertFalse(backend.moves)

    def test_recognized_vision_timeout_can_retry_without_rearrangement_or_motion(self):
        provider,context,_,_=self.provider()
        session=provider.session_factory(context);backend=session.backend;backend.offline=False
        original=backend.capture;attempts=[]
        def capture(candidate,timeout):
            attempts.append(candidate.candidate_id)
            if len(attempts)==1:raise LabVisionTimeout('synthetic inference timeout; 0 stationary rejects')
            return original(candidate,timeout)
        backend.capture=capture;session.started=backend.clock()
        self.assertTrue(session.visit(session.baseline))
        self.assertEqual(len(attempts),2);self.assertFalse(backend.moves)

    def test_camera_device_failure_is_not_retried_as_stability_timeout(self):
        provider,context,_,_=self.provider()
        session=provider.session_factory(context);session.backend.offline=False
        session.backend.capture=Mock(side_effect=LabVisionError('RealSense read failed: synthetic disconnect'))
        with self.assertRaises(LabVisionError):session.run(allow_observation_motion=True)
        self.assertEqual(session.backend.capture.call_count,1)
        self.assertFalse(session.backend.moves)

    def test_scan_processing_time_hits_limit_before_publishing_view(self):
        provider,context,_,_=self.provider();session=provider.session_factory(context)
        import lab_stage_observation.session as session_module
        original=session_module.process_view
        def slow_processing(*args,**kwargs):
            view=original(*args,**kwargs)
            session.backend.now=session.started+session.policy.max_seconds+.01
            return view
        with patch('lab_stage_observation.session.process_view',side_effect=slow_processing):
            result=session.run()
        self.assertEqual(result.status,Stop.LIMIT)
        self.assertFalse(result.scene.views)

    def test_legacy_processing_time_for_reused_capture_is_included_in_global_limit(self):
        provider,context,sessions,backends=self.provider();original=handoff_module.legacy_observation
        def slow_processing(*args,**kwargs):
            view=original(*args,**kwargs)
            backends[0].now=sessions[0].started+sessions[0].policy.max_seconds+.01
            return view
        with patch('lab_stage_observation.handoff.legacy_observation',side_effect=slow_processing):
            with self.assertRaises(ObservationStopped) as caught:self.invoke(provider,context)
        self.assertEqual(caught.exception.status,Stop.LIMIT.value)
        self.assertEqual(len(provider.handoffs),0)

    def test_preexecution_does_not_extend_observation_session_limit_into_storage(self):
        provider,context,sessions,backends=self.provider();observation=self.invoke(provider,context)
        sessions[0].policy=replace(sessions[0].policy,max_seconds=.1)
        provider.validate_for_execution(observation)  # 완료된 관측 상한과 원본 plan 15초는 별개다.

    def test_new_cycle_factory_failure_clears_last_success(self):
        provider,context,_,_=self.provider();self.invoke(provider,context)
        provider.session_factory=Mock(side_effect=ValueError('new cycle config failed'))
        with self.assertRaises(ObservationStopped):self.invoke(provider,context)
        self.assertTrue(provider.last_result is None)

    def test_previous_handoff_is_revoked_when_a_new_cycle_fails(self):
        provider,context,_,_=self.provider();old=self.invoke(provider,context)
        provider.session_factory=Mock(side_effect=ValueError('new cycle config failed'))
        with self.assertRaises(ObservationStopped):self.invoke(provider,context)
        with self.assertRaises(ObservationStopped):provider.validate_for_execution(old)

    def test_handoff_is_published_only_after_final_state_validation(self):
        provider,context,_,_=self.provider();events=[]
        provider.trace=lambda name,**values:events.append(name)
        def changed_before_execution(observation):
            provider.stop(Stop.CHANGED,'synthetic last moment rearrangement',provider.last_result)
        with patch.object(provider,'validate_for_execution',side_effect=changed_before_execution):
            with self.assertRaises(ObservationStopped):self.invoke(provider,context)
        self.assertEqual(len(provider.handoffs),0)
        self.assertNotIn('active_observation_handoff',events)

    def test_optional_trace_io_failure_does_not_mask_observation_stop(self):
        provider,context,_,_=self.provider()
        provider.session_factory=Mock(side_effect=ValueError('invalid input'))
        provider.trace=Mock(side_effect=OSError('synthetic diagnostics disk full'))
        with self.assertRaises(ObservationStopped) as caught:self.invoke(provider,context)
        self.assertIn('invalid input',str(caught.exception))
        self.assertTrue(provider.trace_errors)

    def test_normal_scan_is_not_blocked_by_extra_surface_stability(self):
        provider,context,_,_=self.provider();original=session_module.process_view
        def unstable(*args,**kwargs):
            view=original(*args,**kwargs)
            return replace(view,surfaces=tuple(replace(s,stable=False,reason='synthetic surface spread') for s in view.surfaces))
        with patch('lab_stage_observation.session.process_view',side_effect=unstable):
            observation=self.invoke(provider,context)
        self.assertFalse(observation.overlap_detected)
        self.assertFalse(observation.scan_error)
        self.assertEqual(provider.handoffs[-1]['eligible_labels'],('candy_can',))


if __name__=='__main__':unittest.main()
