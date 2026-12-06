"""능동 수납의 중단 원인/외부 복구 계약. 장비·DB는 모두 Mock이다."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "scripts")]

import lab_tray_integration as api
from lab_tray_flow import ObservationStopped, store_tray
from lab_tray_types import TrayObservation, TrayPlanExpired, TrayResult, TrayScanTimeout, TrayUncertain
from lab_stage_observation.types import Stop


TEACHING = {"tray_corner_a": {"tcp": [0., 0., 0.]},
            "tray_corner_b": {"tcp": [250., 250., 0.]},
            "tray_pick_axis": {"tcp": [125., 125., 0., 0., 180., 0.]}}


class StopStatusTests(unittest.TestCase):
    def executor(self):
        value = Mock()
        value.in_hand = False
        value.record = Mock()
        value.original_record = value.record
        value.last_failures = ()
        return value

    def flow(self, provider, executor=None, normal=None):
        executor = self.executor() if executor is None else executor
        outcome = store_tray(Mock(), Mock(), None, TEACHING, Mock(), executor,
                             Mock() if normal is None else normal, Mock(), 0.,
                             observation_provider=provider)
        return outcome, executor

    def test_each_observation_stop_keeps_machine_status_reason_and_has_no_cleanup(self):
        for status in Stop:
            if status is Stop.FULFILLED:
                continue
            with self.subTest(status=status):
                provider = Mock(side_effect=ObservationStopped(status, "original reason", labels=("lip_balm",)))
                outcome, executor = self.flow(provider)
                self.assertEqual(outcome.stop_status, status.value)
                self.assertEqual(outcome.reason, "original reason")
                self.assertFalse(outcome.auto_recovery_allowed)
                self.assertFalse(outcome.complete)
                self.assertEqual(outcome.item_failures(), ("lip_balm",))
                executor.close.assert_not_called()
                executor.park.assert_not_called()
                executor.original_record.assert_not_called()

    def test_stopped_while_holding_propagates_same_exception(self):
        executor = self.executor()
        error = ObservationStopped(Stop.CHANGED, "moved")
        # 모델 상태가 관측 호출 도중 파지로 바뀌었다는 방어 사례.
        def interrupted(**_):
            executor.in_hand = True
            raise error
        with self.assertRaises(ObservationStopped) as caught:
            self.flow(interrupted, executor)
        self.assertIs(caught.exception, error)
        executor.close.assert_not_called()
        executor.park.assert_not_called()

    def test_active_timeout_and_expiry_limit_stop_without_park_or_close(self):
        for error, status, calls in ((TrayScanTimeout("slow"), Stop.ERROR.value, 1),
                                     (TrayPlanExpired("old"), Stop.LIMIT.value, 4)):
            with self.subTest(error=type(error).__name__):
                provider = Mock(side_effect=error)
                outcome, executor = self.flow(provider)
                self.assertEqual(outcome.stop_status, status)
                self.assertFalse(outcome.auto_recovery_allowed)
                self.assertEqual(provider.call_count, calls)
                executor.close.assert_not_called()
                executor.park.assert_not_called()

    def test_normal_partial_result_keeps_existing_recovery_permission_and_no_extra_record(self):
        observation = TrayObservation((), None, None, 42., 1., detected_labels=("lip_balm",),
                                      scan_detections=[])
        provider = Mock(return_value=observation)
        provider.metadata_for.return_value = {}
        analysis = SimpleNamespace(state="clear", labels=("lip_balm",), candidates=(), reason="")
        normal = Mock(return_value=["lip_balm"])
        with patch("lab_tray_flow.analyze_overlap", return_value=analysis):
            outcome, executor = self.flow(provider, normal=normal)
        self.assertFalse(outcome.complete)
        self.assertIsNone(outcome.stop_status)
        self.assertTrue(outcome.auto_recovery_allowed)
        self.assertEqual(outcome.item_failures(), ("lip_balm",))
        executor.original_record.assert_not_called()

    def test_partial_progress_before_later_stop_keeps_record_and_deferred_separate(self):
        observation = TrayObservation((), None, None, 42., 1., detected_labels=("candy_can",),
                                      scan_detections=[])
        executor = self.executor()
        events = []
        executor.close.side_effect = lambda: events.append("close")
        executor.original_record.side_effect = lambda *args: events.append(("record", args[0]))
        count = [0]
        def observe(**_):
            count[0] += 1
            if count[0] == 1:
                return observation
            events.append("stop")
            raise ObservationStopped(Stop.LIMIT, "time limit", labels=("lip_balm",))
        provider = Mock(side_effect=observe)
        provider.metadata_for.return_value = dict(known_labels=("candy_can", "lip_balm"),
                                                  eligible_labels=("candy_can",),
                                                  unobserved_labels=("lip_balm",))
        def normal(_, record):
            record("candy_can", "BELONGING", "drawer:main:level:2")
        analysis = SimpleNamespace(state="clear", labels=("candy_can",), candidates=(), reason="")
        with patch("lab_tray_flow.analyze_overlap", return_value=analysis):
            outcome, _ = self.flow(provider, executor, normal)
        self.assertEqual(outcome.stored, ("candy_can",))
        self.assertEqual(outcome.deferred, ("lip_balm",))
        self.assertEqual(outcome.item_failures(), ("lip_balm",))
        self.assertFalse(outcome.auto_recovery_allowed)
        self.assertEqual(events[-1], "stop")
        executor.original_record.assert_called_once()

    def test_active_rearrangement_responses_keep_status_without_commands_after_response(self):
        for response, status in (("cancelled", Stop.USER.value), ("timeout", Stop.LIMIT.value),
                                  ("input_error", Stop.ERROR.value)):
            with self.subTest(response=response):
                executor = self.executor()
                events = []
                executor.park.side_effect = lambda: events.append("park")
                executor.close.side_effect = lambda: events.append("close")
                dialog = Mock()
                dialog.wait_for_rearrangement.side_effect = lambda *a, **k: events.append(response) or response
                result = store_tray(Mock(), Mock(), None, TEACHING, dialog, executor, Mock(), Mock(), 0.,
                                    observation_provider=Mock(side_effect=TrayUncertain("insufficient surface")))
                self.assertEqual(result.stop_status, status)
                self.assertFalse(result.auto_recovery_allowed)
                self.assertEqual(events, ["park", response])
                executor.original_record.assert_not_called()

    def test_native_rearrangement_cancel_keeps_existing_close_policy(self):
        executor = self.executor()
        vision = Mock()
        vision.observe_tray.side_effect = TrayUncertain("surface")
        dialog = Mock()
        dialog.wait_for_rearrangement.return_value = "cancelled"
        result = store_tray(vision, Mock(), None, TEACHING, dialog, executor, Mock(), Mock(), 0.)
        self.assertIsNone(result.stop_status)
        self.assertTrue(result.auto_recovery_allowed)
        executor.close.assert_called_once()

    def test_latched_execution_uncertainty_is_not_reinterpreted_as_rearrangement(self):
        executor = self.executor()
        error = TrayUncertain("release confirmation failed")
        executor.execution_error = error
        with self.assertRaises(TrayUncertain) as caught:
            self.flow(Mock(side_effect=error), executor)
        self.assertIs(caught.exception, error)
        executor.park.assert_not_called()
        executor.close.assert_not_called()

    def run_api(self, motion, provider, outcome=None, error=None):
        if isinstance(provider, Mock):
            if "last_result" not in provider.__dict__:
                provider.last_result = None
            if "sessions" not in provider.__dict__:
                provider.sessions = []
        owner = self.executor()
        with patch("lab_tray_motion.TrayMotion", return_value=owner), \
             patch.object(api, "borrow_vision", return_value=Mock()), \
             patch("lab_tray_flow.store_tray", return_value=outcome, side_effect=error):
            return api.run_entry_tray(motion=motion, vision=Mock(), calibration=None,
                                      teaching=TEACHING, floors={}, level_order=(2,), correction=0.,
                                      record=Mock(), wait_rearrangement=Mock(), observation_provider=provider)

    def test_integration_exports_result_and_preserves_native_path_state(self):
        stopped = TrayResult(deferred=("lip_balm",), reason="limit", stop_status=Stop.LIMIT.value,
                             auto_recovery_allowed=False)
        motion = SimpleNamespace(robot=Mock())
        self.assertIs(self.run_api(motion, Mock(), stopped), stopped)
        self.assertTrue(motion.tray_active_cycle)
        self.assertFalse(motion.tray_auto_recovery_allowed)
        self.assertEqual(motion.tray_stop_status, Stop.LIMIT.value)
        self.assertIs(motion.tray_result, stopped)
        self.assertEqual(motion.last_failures, ("lip_balm",))
        native = SimpleNamespace(robot=Mock(), tray_active_cycle="untouched", tray_auto_recovery_allowed="untouched")
        self.run_api(native, None, TrayResult((), (), True))
        self.assertEqual(native.tray_active_cycle, "untouched")
        self.assertEqual(native.tray_auto_recovery_allowed, "untouched")

    def test_execution_exception_and_interrupt_keep_original_identity_and_holding(self):
        for error in (RuntimeError("lift failed"), KeyboardInterrupt()):
            with self.subTest(error=type(error).__name__):
                motion = SimpleNamespace(robot=Mock(), tray_in_hand=True)
                with self.assertRaises(type(error)) as caught:
                    self.run_api(motion, Mock(), error=error)
                self.assertIs(caught.exception, error)
                self.assertIs(motion.tray_execution_error, error)
                self.assertTrue(motion.tray_in_hand)
                self.assertFalse(motion.tray_auto_recovery_allowed)
                self.assertEqual(motion.tray_stop_status,
                                 Stop.USER.value if isinstance(error, KeyboardInterrupt) else "execution_error")

    def test_success_clears_recovered_expiry_but_holding_return_is_not_success(self):
        motion = SimpleNamespace(robot=Mock(), tray_execution_error=TrayPlanExpired("old"))
        result = TrayResult(("lip_balm",), (), True)
        self.assertIs(self.run_api(motion, Mock(), result), result)
        self.assertTrue(motion.tray_auto_recovery_allowed)
        self.assertIsNone(motion.tray_execution_error)
        motion.tray_in_hand = True
        with self.assertRaisesRegex(RuntimeError, "파지 상태"):
            self.run_api(motion, Mock(), result)
        self.assertFalse(motion.tray_auto_recovery_allowed)
        self.assertEqual(motion.tray_stop_status, "execution_error")

    def test_normal_return_cannot_erase_latched_execution_fault(self):
        error = RuntimeError("prior actuator fault")
        motion = SimpleNamespace(robot=Mock(), tray_execution_error=error)
        with self.assertRaises(RuntimeError) as caught:
            self.run_api(motion, Mock(), TrayResult((), (), True))
        self.assertIs(caught.exception, error)
        self.assertIs(motion.tray_execution_error, error)
        self.assertFalse(motion.tray_auto_recovery_allowed)

    def test_stop_and_integration_keep_original_observation_references_on_all_exit_paths(self):
        original = SimpleNamespace(captured_at=42., rgb=np.zeros((1, 1, 3), np.uint8))
        previous = object()
        stopped, _ = self.flow(Mock(side_effect=ObservationStopped(Stop.LIMIT, "limit",
                                                                   observation_result=original)))
        self.assertIs(stopped.observation_result, original)
        for outcome, error in ((TrayResult((), (), True), None), (stopped, None),
                               (None, RuntimeError("motion failure"))):
            with self.subTest(error=error, status=getattr(outcome, "stop_status", None)):
                provider = SimpleNamespace(last_result=original,
                    sessions=[SimpleNamespace(last_result=previous), SimpleNamespace(last_result=original)],
                    validate_pick=Mock(), validate_for_execution=Mock(), metadata_for=Mock())
                motion = SimpleNamespace(robot=Mock())
                if error is None:
                    result = self.run_api(motion, provider, outcome)
                    self.assertIs(result.observation_result, original)
                    self.assertEqual(tuple(map(id, result.observation_history)), (id(previous), id(original)))
                else:
                    with self.assertRaises(RuntimeError) as caught:
                        self.run_api(motion, provider, error=error)
                    self.assertIs(caught.exception, error)
                self.assertIs(motion.tray_observation_result, original)
                self.assertEqual(tuple(map(id, motion.tray_observation_history)), (id(previous), id(original)))
                self.assertEqual(original.captured_at, 42.)
        # 파지 상태에서 재전파된 중단 예외의 원자료도 provider의 현재 결과 유무와 무관하게 보존한다.
        error = ObservationStopped(Stop.CHANGED, "changed while held", observation_result=original)
        provider.last_result = None
        motion = SimpleNamespace(robot=Mock(), tray_in_hand=True)
        with self.assertRaises(ObservationStopped) as caught:
            self.run_api(motion, provider, error=error)
        self.assertIs(caught.exception, error)
        self.assertIs(motion.tray_observation_result, original)

    def test_real_runtime_phase_allows_only_approved_pregrasp_expiry_retry(self):
        from lab_stage_observation.entry import ActiveEntryRuntime
        from lab_stage_observation.types import Intrinsics
        from lab_stage_observation.session import Session
        teaching = {**TEACHING, "tray_scan": {"tcp": [125., 125., 300., 0., 180., 0.], "joints": [0.] * 6}}
        config = {"candidates": [{"id": f"synthetic-{i}", "rotation_base_xyz_deg": [0., 0., 0.],
                                  "translation_base_mm": [0., 0., 0.]} for i in range(8)],
                  "adaptive": {"max_aim_shift_mm": 1., "max_rotation_deg": 1.},
                  "gripper_occlusion": {"opening_mm": 55., "mounting_verified": True}}
        # 그리퍼 폭은 실제 상수를 읽는다. 좌표/카메라 수치는 합성 자료이며 설정에 저장하지 않는다.
        import lab_entry as lab
        config["gripper_occlusion"]["opening_mm"] = lab.RG2_IDLE_OPENING / 10.
        runtime = ActiveEntryRuntime(config, lambda ctx: "observing", lambda ctx: "", Mock(), Mock(),
            lambda frame, **kw: frame, lambda ctx: Intrinsics(640, 480, 600., 600., 320., 240.),
            lambda ctx: np.eye(4), Mock(), "synthetic calibration", prepare_candidate=lambda c, *_: c)
        executor = self.executor()
        robot = Mock()
        robot.flange.return_value = [125., 125., 300., 0., 180., 0.]
        robot.request.return_value = SimpleNamespace(pos=[0.] * 6)
        executor.motion = SimpleNamespace(tray_in_hand=False, tray_execution_error=None)
        executor.execution_error = None
        context = dict(motion=executor.motion, vision=Mock(), robot=robot,
                       calibration=np.eye(4), teaching=teaching)
        observation = TrayObservation((), None, None, 42., 1., detected_labels=("lip_balm",), scan_detections=[])
        phases, sessions = [], []
        def observe(**_):
            session = runtime.session(context)  # 실제 runtime/factory/Session/BorrowedBackend를 구성한다.
            self.assertIsInstance(session, Session)
            sessions.append(session)
            phases.append(session.backend.phase())
            self.assertEqual(phases[-1], "observing")
            return observation
        provider = Mock(side_effect=observe)
        provider.metadata_for.return_value = {}
        expired = TrayPlanExpired("expired before descent")
        attempts = [0]
        def normal(_, record):
            attempts[0] += 1
            if attempts[0] == 1:
                executor.execution_error = expired
                executor.motion.tray_execution_error = expired
                self.assertEqual(sessions[-1].backend.phase(), "stopped")
                raise expired
            record("lip_balm", "BELONGING", "drawer:main:level:2")
        analysis = SimpleNamespace(state="clear", labels=("lip_balm",), candidates=(), reason="")
        with patch("lab_tray_flow.analyze_overlap", return_value=analysis):
            result = store_tray(Mock(), robot, np.eye(4), teaching, Mock(), executor, normal, Mock(), 0.,
                                observation_provider=provider)
        self.assertTrue(result.complete)
        self.assertEqual(phases, ["observing", "observing"])
        self.assertIsNone(executor.execution_error)
        self.assertIsNone(executor.motion.tray_execution_error)
        runtime.move_checked.assert_not_called()

    def test_retry_does_not_clear_a_different_execution_error_or_held_state(self):
        for held in (False, True):
            with self.subTest(held=held):
                executor = self.executor()
                expired = TrayPlanExpired("pregrasp expiry")
                error = expired if held else RuntimeError("new actuator failure")
                executor.execution_error = expired
                executor.motion = SimpleNamespace(tray_in_hand=held, tray_execution_error=error)
                provider = Mock(side_effect=expired)
                with self.assertRaises(type(error)) as caught:
                    self.flow(provider, executor)
                self.assertIs(caught.exception, error)
                self.assertIs(executor.motion.tray_execution_error, error)
                self.assertEqual(provider.call_count, 1)


if __name__ == "__main__":
    unittest.main()
