"""구체 runtime의 실제 API 계약. 모든 로봇·영상·입력은 합성 자료/Mock이다."""
from copy import deepcopy
import builtins
from dataclasses import replace
from pathlib import Path
import io
import sys
from types import SimpleNamespace, MethodType
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker")]
from lab_stage_observation.runtime import ExistingRuntime, build, requirements, validate_config
from lab_stage_observation.geometry import pose_matrix
from lab_stage_observation.types import Candidate, Current, Frame, Intrinsics, BudgetExceeded


def fixture():
    import lab_entry as lab
    q0, q1 = [0., 0., 0., 0., 20., 0.], [1., 2., 3., 4., 25., 6.]
    tcp_transform = np.eye(4); tcp_transform[2, 3] = 250.
    camera = np.eye(4); camera[0, 3] = 10.
    candidate = Candidate("synthetic-view", camera, Intrinsics(64, 48, 60., 60., 32., 24.), tuple(q1))
    certificate = dict(candidate_id=candidate.candidate_id, verified=True,
        source="synthetic certificate fixture; NOT field evidence", tcp_name="grip",
        controller_path="HandoverRobot.move_camera_view/MoveJ", opening_mm=lab.RG2_IDLE_OPENING / 10.,
        calibration_mm=np.eye(4).tolist(), flange_tcp_mm=tcp_transform.tolist(),
        start_joints_deg=q0, target_joints_deg=q1, via_joints_deg=[], exit_joints_deg=[q0],
        checks={k: dict(verified=True, source="synthetic " + k) for k in ("swept_path", "exit_path", "tool_clearance")})
    config = dict(runtime=dict(max_segment_joint_change_deg=[20.] * 6, route_certificates=[certificate]),
                  gripper_occlusion=dict(opening_mm=lab.RG2_IDLE_OPENING / 10.))
    robot = Mock()
    robot.flange.return_value = [0.] * 6
    robot.tcp.return_value = ([0., 0., 250., 0., 0., 0.], 0)
    robot.camera_target_joints.return_value = np.array(q1)
    robot.view_joints = {}
    def request(key, **kw):
        if key == "tcp_name": return SimpleNamespace(info="grip")
        if key == "joints": return SimpleNamespace(pos=q0)
        if key == "view_fk": return SimpleNamespace(conv_posx=[10., 0., 250., 0., 0., 0.])
        raise AssertionError("Unexpected robot request: " + key)
    robot.request.side_effect = request
    source = SimpleNamespace(intr=SimpleNamespace(fx=60., fy=60., cx=32., cy=24.),
                             latest=np.zeros((48, 64, 3), np.uint8), read=Mock())
    vision = SimpleNamespace(_source=source)
    context = dict(robot=robot, vision=vision, calibration=np.eye(4),
                   motion=SimpleNamespace(tray_in_hand=False, tray_execution_error=None))
    current = Current(np.eye(4), tuple(q0), 100., "observing")
    return config, robot, context, candidate, current, tcp_transform


class RuntimeTests(unittest.TestCase):
    def test_builder_is_device_free_and_missing_field_evidence_fails_early(self):
        config, robot, _, _, _, _ = fixture()
        with patch("lab_entry.open_robot", side_effect=AssertionError("device access")), \
             patch("lab_entry_vision.LabVision.__init__", side_effect=AssertionError("camera access")):
            runtime = build(config)
        self.assertTrue(callable(runtime.live_preflight))
        self.assertTrue(callable(runtime.sensor_observer_factory))
        robot.assert_not_called()
        with self.assertRaisesRegex(ValueError, "미설정"):
            build({})
        self.assertTrue(requirements({}))
        bad = deepcopy(config); bad["runtime"]["route_certificates"][0]["checks"]["swept_path"]["source"] = ""
        with self.assertRaisesRegex(ValueError, "현장 증거"):
            validate_config(bad)

    def test_full_flange_tcp_transform_and_intrinsics_reuse_existing_measurements(self):
        config, robot, context, _, _, _ = fixture()
        flange = [20., 30., 40., 12., 23., 34.]
        transform = pose_matrix([5., 7., 250., 3., 4., 5.])
        tcp = pose_matrix(flange) @ transform
        from lab_stage_observation.runtime import _pose
        robot.flange.return_value = flange
        robot.tcp.return_value = (_pose(tcp), 0)
        runtime = ExistingRuntime(config)
        np.testing.assert_allclose(runtime.flange_tcp(context), transform, atol=1e-10)
        self.assertEqual(runtime.intrinsics(context), Intrinsics(64, 48, 60., 60., 32., 24.))
        context["vision"]._source.read.assert_not_called()
        robot.gripper.assert_not_called()

    def test_wrong_tcp_and_moving_measurement_are_rejected_without_setting_tcp(self):
        config, robot, context, _, _, _ = fixture()
        robot.request.side_effect = lambda *a, **k: SimpleNamespace(info="other")
        with self.assertRaisesRegex(ValueError, "grip"):
            ExistingRuntime(config).flange_tcp(context)
        self.assertFalse(any(c.args[0] == "set_tcp" for c in robot.request.call_args_list))
        config, robot, context, _, _, _ = fixture()
        robot.flange.side_effect = [[0.] * 6, [1., 0., 0., 0., 0., 0.]]
        with self.assertRaisesRegex(ValueError, "움직"):
            ExistingRuntime(config).flange_tcp(context)

    def test_ik_fk_never_substitute_for_missing_swept_exit_tool_evidence(self):
        config, robot, context, candidate, current, _ = fixture()
        config["runtime"]["route_certificates"] = []
        proof = ExistingRuntime(config, clock=lambda:100.).evaluate_route(candidate, current, 100., context=context)
        self.assertTrue(proof.checks["ik"])
        self.assertTrue(proof.checks["fk"])
        self.assertTrue(proof.checks["joint_limits"])
        for key in ("swept_path", "exit_path", "tool_clearance"):
            self.assertFalse(proof.checks[key])
        self.assertFalse(proof.complete(current, 100., .25, candidate))
        robot.move_camera_view.assert_not_called()

    def test_certificate_is_bound_to_current_route_mount_and_opening(self):
        config, robot, context, candidate, current, _ = fixture()
        proof = ExistingRuntime(config, clock=lambda:100.).evaluate_route(candidate, current, 100., context=context)
        self.assertTrue(proof.complete(current, 100., .25, candidate))
        for field, value in (("start_joints_deg", [2., 0., 0., 0., 20., 0.]),
                             ("opening_mm", 12.), ("candidate_id", "different"),
                             ("calibration_mm", pose_matrix([1., 0., 0., 0., 0., 0.]).tolist())):
            with self.subTest(field=field):
                bad = deepcopy(config); bad["runtime"]["route_certificates"][0][field] = value
                result = ExistingRuntime(bad, clock=lambda:100.).evaluate_route(candidate, current, 100., context=context)
                self.assertFalse(result.checks["swept_path"])

    def test_continuity_wrist_and_joint_limits_cover_start_via_target_and_exit(self):
        config, robot, context, candidate, current, _ = fixture()
        runtime = ExistingRuntime(config)
        self.assertFalse(runtime._path_checks([current.joints, [0., 0., 0., 0., -20., 0.]])["wrist"])
        self.assertFalse(runtime._path_checks([current.joints, [0., 0., 151., 0., 20., 0.]])["joint_limits"])
        self.assertFalse(runtime._path_checks([current.joints, [100., 0., 0., 0., 20., 0.]])["continuity"])
        config["runtime"]["route_certificates"][0]["exit_joints_deg"] = [[0., 0., 0., 0., 0., 0.]]
        result = ExistingRuntime(config, clock=lambda:100.).evaluate_route(candidate, current, 100., context=context)
        self.assertFalse(result.checks["exit_path"])

    def test_approved_motion_uses_native_method_and_restores_borrowed_cache(self):
        config, robot, context, candidate, current, _ = fixture()
        runtime = ExistingRuntime(config, clock=lambda:100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        runtime.move_checked(candidate, proof, 200., context=context)
        robot.move_camera_view.assert_called_once_with([0., 0., 250., 0., 0., 0.], [10., 0., 250., 0., 0., 0.])
        self.assertEqual(robot.view_joints, {})
        robot.gripper.assert_not_called()
        robot.close.assert_not_called()

    def test_motion_fault_does_not_trigger_retreat_release_or_retry(self):
        config, robot, context, candidate, current, _ = fixture()
        runtime = ExistingRuntime(config, clock=lambda:100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        error = RuntimeError("controller failure")
        robot.move_camera_view.side_effect = error
        with self.assertRaises(RuntimeError) as caught:
            runtime.move_checked(candidate, proof, 200., context=context)
        self.assertIs(caught.exception, error)
        self.assertEqual(robot.move_camera_view.call_count, 1)
        self.assertEqual(robot.view_joints, {})
        robot.gripper.assert_not_called()

    def test_changed_state_deadline_or_unverified_route_prevents_native_move(self):
        for failure in ("held", "deadline", "no_evidence"):
            with self.subTest(failure=failure):
                config, robot, context, candidate, current, _ = fixture()
                runtime = ExistingRuntime(config, clock=lambda:100.)
                proof = runtime.evaluate_route(candidate, current, 100., context=context)
                if failure == "held": context["motion"].tray_in_hand = True
                if failure == "no_evidence": config["runtime"]["route_certificates"] = []
                with self.assertRaises((RuntimeError, TimeoutError)):
                    runtime.move_checked(candidate, proof, 100.1 if failure == "deadline" else 200., context=context)
                robot.move_camera_view.assert_not_called()

    def test_host_frame_is_not_relabelled_as_exposure_verified(self):
        config, _, context, _, _, _ = fixture()
        frame = Frame("synthetic", 1., (1., 1.1), 1., (0.,)*6, Intrinsics(1,1,1.,1.,0.,0.),
                      np.ones((1,1)), (), True)
        runtime = ExistingRuntime(config)
        with self.assertRaisesRegex(ValueError, "검증되지"):
            runtime.frame_metadata(frame, context=context)
        self.assertFalse(frame.exposure_sync_verified)
        # 진짜 sensor 검증은 다른 모듈 담당이다. 여기서는 해당 검증 객체의 보존만 확인한다.
        metadata = dict(verification="sdk_exposure_pose_bracket", time_domain="global_time", streams={"color":{},"depth":{}})
        verified = replace(frame, exposure_sync_verified=True, timestamp_source="synthetic SDK evidence fixture",
                           sensor_metadata=metadata)
        self.assertIs(runtime.frame_metadata(verified, context=context), verified)

    def test_live_preflight_checks_actual_mount_and_sdk_before_any_motion(self):
        config, robot, context, _, _, _ = fixture()
        report = dict(verification="sdk_exposure_pose_bracket", source="synthetic SDK probe")
        observer = Mock()
        observer.probe.return_value = report
        with patch("lab_stage_observation.camera_metadata.SensorFrameObserver", return_value=observer):
            result = ExistingRuntime(config).live_preflight(context)
        self.assertIs(result["sensor"], report)
        observer.probe.assert_called_once()
        robot.move_camera_view.assert_not_called()
        robot.gripper.assert_not_called()
        bad = deepcopy(config); bad["runtime"]["route_certificates"][0]["opening_mm"] += 1.
        with patch("lab_stage_observation.camera_metadata.SensorFrameObserver") as factory:
            with self.assertRaisesRegex(ValueError, "개방 폭"):
                ExistingRuntime(bad).live_preflight(context)
        factory.assert_not_called()

    def test_scoped_sdk_clock_request_option_is_shared_by_factory_and_live_probe(self):
        for flag in (True, False):
            with self.subTest(flag=flag):
                config, _, context, _, _, _ = fixture()
                config["sensor_sync"] = {"request_global_time": flag}
                runtime = build(config)
                observer = Mock()
                observer.probe.return_value = {"source": "synthetic verified probe"}
                with patch("lab_stage_observation.camera_metadata.SensorFrameObserver", return_value=observer) as factory:
                    self.assertIs(runtime.sensor_observer_factory(context), observer)
                    runtime.live_preflight(context)
                self.assertEqual(factory.call_count, 2)
                for call in factory.call_args_list:
                    self.assertIs(call.args[0], context["vision"]._source)
                    self.assertIs(call.kwargs["request_global_time"], flag)
        config, _, _, _, _, _ = fixture()
        self.assertTrue(ExistingRuntime(config).request_global_time)
        for value in ("true", 1, None):
            with self.subTest(invalid=value), self.assertRaisesRegex(ValueError, "true/false"):
                build({**config, "sensor_sync": {"request_global_time": value}})

    def test_rearrangement_keyboard_timeout_is_bounded_without_native_hear_fallback(self):
        config, _, _, _, _, _ = fixture()
        runtime = ExistingRuntime(config, clock=lambda:100.)
        dialog = SimpleNamespace(typed=True, input_fn=builtins.input, say=Mock(), hear=Mock())
        selector = Mock()
        selector.__enter__ = Mock(return_value=selector)
        selector.__exit__ = Mock(return_value=False)
        for answer, ready, expected in (("네\n", True, "confirmed"), ("취소\n", True, "cancelled"),
                                        ("", False, "timeout")):
            with self.subTest(expected=expected):
                selector.select.return_value = [object()] if ready else []
                with patch("lab_stage_observation.runtime.selectors.DefaultSelector", return_value=selector), \
                     patch("lab_stage_observation.runtime.sys.stdin", io.StringIO(answer)):
                    self.assertEqual(runtime.wait_rearrangement("synthetic", timeout=3., dialog=dialog), expected)
                selector.select.assert_called_with(3.)
        dialog.hear.assert_not_called()
        dialog.typed = False
        self.assertEqual(runtime.wait_rearrangement("unsupported fallback", timeout=3., dialog=dialog), "input_error")


def native_fixture():
    config, robot, context, candidate, current, transform = fixture()
    config["runtime"] = {"validation_mode": "native", "frame_metadata_mode": "native_stationary"}
    return config, robot, context, candidate, current, transform


class NativeRuntimeTests(unittest.TestCase):
    def test_native_mode_requires_no_extra_route_or_joint_step_documents(self):
        config, robot, context, _, _, _ = native_fixture()
        self.assertEqual((), requirements(config))
        runtime = build(config)
        self.assertTrue(callable(runtime.move_checked))
        self.assertIsNone(runtime.sensor_observer_factory(context))
        self.assertIs(config, validate_config(config))
        self.assertTrue(requirements({}))  # 생략한 기존 설정은 certified 조건을 보존한다.
        for name, bad in (("validation_mode", "always_true"), ("frame_metadata_mode", "host_time_is_exposure")):
            with self.subTest(name=name), self.assertRaises(ValueError):
                build({"runtime": {name: bad}})
        robot.assert_not_called()

    def test_native_phase_is_owner_state_only_without_repeated_state_rpcs(self):
        config, robot, context, _, _, _ = native_fixture()
        runtime = ExistingRuntime(config)
        for _ in range(5): self.assertEqual("observing", runtime.phase(context))
        robot.require_standby.assert_not_called()
        context["motion"].tray_in_hand = True
        self.assertEqual("grasping", runtime.phase(context))
        context["motion"].tray_in_hand = False
        context["motion"].tray_execution_error = RuntimeError("synthetic fault")
        self.assertEqual("stopped", runtime.phase(context))
        robot.require_standby.assert_not_called()

    def test_fixed_tcp_transform_is_measured_once_per_session_context(self):
        config, robot, context, _, _, transform = native_fixture()
        runtime = ExistingRuntime(config)
        np.testing.assert_allclose(runtime.flange_tcp(context), transform)
        first_calls = list(robot.mock_calls)
        for _ in range(8):
            np.testing.assert_allclose(runtime.flange_tcp(context), transform)
        self.assertEqual(first_calls, robot.mock_calls)
        another_context = {key: value for key, value in context.items() if not key.startswith("_stage_")}
        runtime.flange_tcp(another_context)
        self.assertEqual(4, robot.flange.call_count)  # 두 Session 각각 before/after 1회.

    def test_prepared_candidate_gets_one_native_fk_without_another_ik_or_current_lookup(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config, clock=lambda: 100.)
        runtime.flange_tcp(context)
        robot.reset_mock()
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        self.assertEqual("native_controller", proof.validation_scope)
        self.assertTrue(proof.matches(current, candidate))
        self.assertEqual({"ik", "fk", "joint_limits"}, {key for key, value in proof.checks.items() if value})
        for name in ("swept_path", "exit_path", "tool_clearance", "continuity", "wrist"):
            self.assertFalse(proof.checks[name])
        robot.validate_view_target.assert_called_once()
        robot.camera_target_joints.assert_not_called()
        robot.require_standby.assert_not_called(); robot.flange.assert_not_called()
        robot.tcp.assert_not_called(); robot.request.assert_not_called()

    def test_native_does_not_accept_an_unprepared_or_out_of_range_target(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config)
        for target in (None, (999.,)*6):
            with self.subTest(target=target):
                prepared = replace(candidate, target_joints=target)
                proof = runtime.evaluate_route(prepared, current, 100., context=context)
                self.assertFalse(any(proof.checks.values()))
        robot.validate_view_target.assert_not_called(); robot.camera_target_joints.assert_not_called()

    def test_controller_fk_failure_is_not_reinterpreted_as_an_unreachable_candidate(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config)
        error = RuntimeError("synthetic controller FK RPC failed")
        robot.validate_view_target.side_effect = error
        with self.assertRaises(RuntimeError) as caught:
            runtime.evaluate_route(candidate, current, 100., context=context)
        self.assertIs(error, caught.exception)
        robot.move_camera_view.assert_not_called()
        robot.camera_target_joints.assert_not_called()

    def test_native_move_delegates_once_without_repeated_evaluation_or_pessimistic_budget_gate(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config, clock=lambda: 100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        robot.reset_mock()
        with patch.object(runtime, "evaluate_route", side_effect=AssertionError("duplicate evaluation")):
            runtime.move_checked(candidate, proof, 100.1, context=context)
        robot.move_camera_view.assert_called_once()
        robot.tcp.assert_called_once()
        robot.request.assert_not_called(); robot.require_standby.assert_not_called()
        robot.camera_target_joints.assert_not_called(); robot.validate_view_target.assert_not_called()
        self.assertEqual({}, robot.view_joints)

    def test_native_own_deadline_raises_budget_exceeded_without_starting_motion(self):
        for when in ("before_tcp", "after_tcp"):
            with self.subTest(when=when):
                config, robot, context, candidate, current, _ = native_fixture()
                clock = [100.]
                runtime = ExistingRuntime(config, clock=lambda: clock[0])
                proof = runtime.evaluate_route(candidate, current, 100., context=context)
                robot.reset_mock()
                if when == "after_tcp":
                    def slow_tcp():
                        clock[0] += .2
                        return [0., 0., 250., 0., 0., 0.], 0
                    robot.tcp.side_effect = slow_tcp
                with self.assertRaises(BudgetExceeded) as caught:
                    runtime.move_checked(candidate, proof, 100. if when == "before_tcp" else 100.1, context=context)
                self.assertIs(type(caught.exception), BudgetExceeded)
                self.assertEqual(0 if when == "before_tcp" else 1, robot.tcp.call_count)
                robot.move_camera_view.assert_not_called()

    def test_native_rpc_timeout_remains_the_original_exception(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config, clock=lambda: 100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        error = TimeoutError("synthetic controller TCP RPC timeout")
        robot.tcp.side_effect = error
        with self.assertRaises(TimeoutError) as caught:
            runtime.move_checked(candidate, proof, 200., context=context)
        self.assertIs(error, caught.exception)
        self.assertNotIsInstance(caught.exception, BudgetExceeded)
        robot.move_camera_view.assert_not_called()

    def test_native_frame_is_returned_unchanged_without_claiming_sdk_exposure_verification(self):
        config, robot, context, _, _, _ = native_fixture()
        source = "native_stationary_before_after_flange"
        frame = Frame("native", 1., (1., 1.1), 1., (0.,)*6, Intrinsics(1,1,1.,1.,0.,0.),
                      np.ones((1,1)), (), True, timestamp_source=source,
                      scan_settings={"native_stationary_verified": True}, sensor_metadata={"verification": source})
        runtime = ExistingRuntime(config)
        self.assertIs(frame, runtime.frame_metadata(frame, context=context))
        self.assertFalse(frame.exposure_sync_verified)
        with self.assertRaisesRegex(ValueError, "전후 flange"):
            runtime.frame_metadata(replace(frame, scan_settings={}), context=context)
        robot.assert_not_called()

    def test_native_live_preflight_has_no_sdk_probe_or_camera_read(self):
        config, robot, context, _, _, _ = native_fixture()
        runtime = ExistingRuntime(config)
        with patch("lab_stage_observation.camera_metadata.SensorFrameObserver", side_effect=AssertionError("SDK probe forbidden")):
            report = runtime.live_preflight(context)
        self.assertFalse(report["sensor"]["sdk_exposure_sync_verified"])
        self.assertFalse(report["physical_path_validated"])
        context["vision"]._source.read.assert_not_called()
        robot.move_camera_view.assert_not_called(); robot.gripper.assert_not_called()

    def actual_native_robot(self, robot, candidate):
        from track_card_v2 import ApproachRobot
        from track_card_v5 import HandoverRobot
        pose = [0., 0., 250., 0., 0., 0.]
        initial = [0., 0., 0., 0., 20., 0.]
        state = {"pose": pose, "joints": initial}
        robot.tcp.side_effect = lambda: (state["pose"], 0)
        def request(key, **kw):
            if key == "state": return SimpleNamespace(robot_state=1)
            if key == "joints": return SimpleNamespace(pos=state["joints"])
            if key == "view_fk":
                x = 0. if np.allclose(kw["pos"], initial) else 10.
                return SimpleNamespace(conv_posx=[x, 0., 250., 0., 0., 0.])
            if key == "view_movej":
                state["pose"] = [10., 0., 250., 0., 0., 0.]
                state["joints"] = list(candidate.target_joints)
                return SimpleNamespace(success=True)
            raise AssertionError("non-native/duplicate request: " + key)
        robot.request.side_effect = request
        for name in ("require_standby", "require_path_start"):
            setattr(robot, name, MethodType(getattr(ApproachRobot, name), robot))
        for name in ("validate_view_target", "camera_target_joints", "move_camera_view"):
            setattr(robot, name, MethodType(getattr(HandoverRobot, name), robot))

    def test_actual_native_method_keeps_start_fk_arrival_checks_without_ik_rpc(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config, clock=lambda: 100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        self.actual_native_robot(robot, candidate)
        robot.request.reset_mock()
        with patch("builtins.print"):
            runtime.move_checked(candidate, proof, 200., context=context)
        keys = [call.args[0] for call in robot.request.call_args_list]
        self.assertEqual(["state", "joints", "view_fk", "view_fk", "view_movej", "state"], keys)
        self.assertNotIn("ik", keys)
        self.assertNotIn((10., 0., 250., 0., 0., 0.), robot.view_joints)
        self.assertIn((0., 0., 250., 0., 0., 0.), robot.view_joints)  # native가 출발 관절을 저장하는 동작은 보존.

    def test_native_move_fault_preserves_original_stop_and_restores_joint_cache(self):
        config, robot, context, candidate, current, _ = native_fixture()
        runtime = ExistingRuntime(config, clock=lambda: 100.)
        proof = runtime.evaluate_route(candidate, current, 100., context=context)
        self.actual_native_robot(robot, candidate)
        original = robot.request.side_effect
        error = RuntimeError("synthetic native MoveJ fault")
        def fail_move(key, **kw):
            if key == "view_movej": raise error
            return original(key, **kw)
        robot.request.side_effect = fail_move
        with patch("track_card_v5.stop_if_needed") as stop, patch("builtins.print"):
            with self.assertRaises(RuntimeError) as caught:
                runtime.move_checked(candidate, proof, 200., context=context)
        self.assertIs(error, caught.exception)
        stop.assert_called_once_with(robot)
        self.assertNotIn((10., 0., 250., 0., 0., 0.), robot.view_joints)
        robot.gripper.assert_not_called()


if __name__ == "__main__":
    unittest.main()
