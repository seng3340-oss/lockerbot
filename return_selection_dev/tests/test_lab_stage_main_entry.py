"""최신 main의 명시 관측 교체 계약. 합성 자료/Mock만 사용하며 장비·DB를 열지 않는다."""
import ast
from contextlib import ExitStack, redirect_stdout
from dataclasses import replace
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker"),
               str(ROOT / "return_selection_dev"), str(ROOT / "ws_cobot2/src/lockerbot_storage")]
import lab_entry as lab
from lab_stage_observation.entry import ActiveEntryRuntime, prepare_entry, recovery_blocked, run_storage, result_exit_code
from lab_tray_types import TrayResult


def runtime():
    # 실물 설정 파일을 채우지 않는 명시적 합성 fixture. Session/로봇 이동은 실행하지 않는다.
    config = {"candidates": [{"id": f"synthetic-{i}", "rotation_base_xyz_deg": [0., 0., 0.],
        "translation_base_mm": [0., 0., 0.]} for i in range(8)],
        "adaptive": {"max_aim_shift_mm": 1., "max_rotation_deg": 1.},
        "gripper_occlusion": {"opening_mm": lab.RG2_IDLE_OPENING / 10., "mounting_verified": True}}
    return ActiveEntryRuntime(config, lambda context: "observing", lambda context: "",
        lambda candidate, current, now, *, context: object(),
        lambda candidate, evidence, deadline, *, context: None,
        lambda frame, *, context: frame, lambda context: object(), lambda context: object(),
        lambda reason, *, timeout, dialog: "timeout", "synthetic identity calibration; not field evidence")


class MainEntryTests(unittest.TestCase):
    def test_default_import_help_and_missing_active_settings_never_initialize(self):
        for mode, args, expected in (("import", [], 0), ("main", [], 0), ("main", ["--help"], 0),
                ("main", ["--active-stage-observation"], 2),
                ("main", ["--execute", "--drawer-plan", "--active-stage-observation"], 2),
                ("main", ["--execute", "--drawer-plan", "--active-stage-observation",
                 "--stage-observation-config", str(ROOT / "config/lab/stage-observation.json"),
                 "--stage-observation-runtime", "unconfigured_runtime:build"], 2)):
            with self.subTest(args=args):
                script = '''
import sys,sqlite3,types
import lab_entry as lab
import lab_entry_vision as vision
def forbidden(*a,**k): raise AssertionError('DEVICE_INITIALIZATION_FORBIDDEN')
lab.configure_imports=forbidden
lab.prepare_terminal_mic=forbidden
lab.open_robot=forbidden
vision.LabVision.__init__=forbidden
sqlite3.connect=forbidden
sys.modules['pyrealsense2']=types.SimpleNamespace(context=forbidden)
if %r=='main':
 sys.argv=['lab_entry',*%r]
 lab.main()
''' % (mode, args)
                env = {**os.environ, "PYTHONPATH": str(ROOT / "scripts"), "PYTHONDONTWRITEBYTECODE": "1"}
                p = subprocess.run([sys.executable, "-B", "-c", script], cwd=ROOT, env=env,
                                   capture_output=True, text=True, timeout=20)
                self.assertEqual(expected, p.returncode, p.stderr)
                self.assertNotIn("DEVICE_INITIALIZATION_FORBIDDEN", p.stderr)

    def test_direct_script_and_adapters_share_canonical_module_class_and_dialog(self):
        # 실제 python scripts/lab_entry.py 경로를 실행한다. sitecustomize는 검증과
        # 장비 금지만 삽입하며 별도 lab_entry 모듈을 미리 import하지 않는다.
        guard = """
import builtins,sys,sqlite3
original_import=builtins.__import__
marker=object()
def forbidden(*a,**k): raise AssertionError('DEVICE_INITIALIZATION_FORBIDDEN')
sqlite3.connect=forbidden
def guarded_import(name,*args,**kwargs):
 if name=='lab_stage_observation.entry':
  main=sys.modules['__main__']
  canonical=original_import('lab_entry')
  assert canonical is main, 'DUPLICATE_ENTRY_MODULE'
  assert canonical.LabMotion is main.LabMotion, 'DUPLICATE_MOTION_CLASS'
  canonical.DIALOG=marker
  assert main.DIALOG is marker, 'DUPLICATE_DIALOG_STATE'
  canonical.configure_imports=forbidden
  canonical.prepare_terminal_mic=forbidden
  canonical.LabMotion.__init__=forbidden
  print('CANONICAL_MODULE_CLASS_DIALOG_SHARED',flush=True)
 return original_import(name,*args,**kwargs)
builtins.__import__=guarded_import
"""
        with tempfile.TemporaryDirectory(prefix="lockerbot-main-canonical-") as folder:
            Path(folder, "sitecustomize.py").write_text(guard)
            env={**os.environ,"PYTHONPATH":folder+os.pathsep+str(ROOT/"scripts"),"PYTHONDONTWRITEBYTECODE":"1"}
            for args,expected in (([],0),(["--help"],0),(["--execute","--drawer-plan","--active-stage-observation"],2)):
                with self.subTest(args=args):
                    p=subprocess.run([sys.executable,"-B",str(ROOT/"scripts/lab_entry.py"),*args],
                        cwd=ROOT,env=env,capture_output=True,text=True,timeout=20)
                    self.assertEqual(expected,p.returncode,p.stderr)
                    self.assertIn("CANONICAL_MODULE_CLASS_DIALOG_SHARED",p.stdout)
                    self.assertNotIn("DUPLICATE_",p.stderr)
                    self.assertNotIn("DEVICE_INITIALIZATION_FORBIDDEN",p.stderr)

    def test_preflight_requires_real_route_sync_and_owner_context_contract(self):
        original = runtime()
        for name in ("evaluate_route", "move_checked", "frame_metadata", "phase", "scene_change", "intrinsics", "flange_tcp"):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                replace(original, **{name: None}).validate()
        with self.assertRaisesRegex(ValueError, "context"):
            replace(original, evaluate_route=lambda a, b, c: True).validate()
        with self.assertRaisesRegex(ValueError, "drawer-plan"):
            prepare_entry(SimpleNamespace(active_stage_observation=True, drawer_plan=False))
        with self.assertRaisesRegex(ValueError, "개방 폭"):
            replace(original, config={**original.config, "gripper_occlusion": {"opening_mm": 99., "mounting_verified": True}}).validate()

    def test_preflight_program_injection_does_not_call_device_callbacks(self):
        r = runtime()
        args = SimpleNamespace(active_stage_observation=True, drawer_plan=True, stage_observation_runtime=r)
        with patch.object(ActiveEntryRuntime, "session", side_effect=AssertionError("session must not start")):
            self.assertIs(r, prepare_entry(args))
            self.assertIs(r, prepare_entry(args))
        self.assertIsNone(prepare_entry(SimpleNamespace(active_stage_observation=False)))

    def test_borrowed_runtime_binds_actual_context_and_blocks_held_or_error_phase(self):
        r = runtime()
        route, move, metadata = Mock(return_value=object()), Mock(), Mock(side_effect=lambda frame, **kw: frame)
        r = replace(r, evaluate_route=route, move_checked=move, frame_metadata=metadata)
        owner = SimpleNamespace(tray_in_hand=False, tray_execution_error=None)
        ctx = {"vision": Mock(), "robot": Mock(), "calibration": object(), "teaching": {}, "motion": owner, "dialog": Mock()}
        def factory(config, **kw):
            return lambda context: kw["backend_factory"](context, object())
        with patch("lab_stage_observation.factory.active_session_factory", side_effect=factory):
            backend = r.session(ctx)
        self.assertIs(backend.vision, ctx["vision"])
        self.assertIs(backend.robot, ctx["robot"])
        self.assertEqual("observing", backend.phase())
        candidate, current, frame = object(), object(), object()
        backend.evaluate(candidate, current, 1.)
        route.assert_called_once_with(candidate, current, 1., context=ctx)
        backend.move(candidate, object(), 2.)
        self.assertIs(move.call_args.kwargs["context"], ctx)
        self.assertIs(frame, backend.frame_metadata(frame))
        metadata.assert_called_once_with(frame, context=ctx)
        owner.tray_in_hand = True
        self.assertEqual("grasping", backend.phase())
        with self.assertRaisesRegex(RuntimeError, "상태"):
            backend.move(candidate, object(), 2.)
        owner.tray_in_hand = False; owner.tray_execution_error = RuntimeError("fault")
        self.assertEqual("stopped", backend.phase())
        ctx["vision"].close.assert_not_called()
        ctx["robot"].close.assert_not_called()

    def test_bridge_forwards_existing_objects_once_and_adds_owner_context(self):
        r = runtime(); motion, vision, dialog, record = Mock(), Mock(), Mock(), Mock()
        teaching, calibration, floors, result = {}, object(), {}, object()
        args = SimpleNamespace(active_stage_observation=True, drawer_plan=True, _active_stage_runtime=r,
                               level=2, contact_z=-10., space_file=Path("not-loaded.json"),
                               tray_grasp_method="reflection")
        with patch("lab_tray_integration.run_entry_tray_active", return_value=result) as call:
            self.assertIs(result, run_storage(args, motion=motion, vision=vision, calibration=calibration,
                teaching=teaching, floors=floors, record=record, dialog=dialog))
        kw = call.call_args.kwargs
        for name, value in (("motion", motion), ("vision", vision), ("calibration", calibration), ("teaching", teaching), ("record", record)):
            self.assertIs(value, kw[name])
        self.assertTrue(kw["allow_observation_motion"])
        self.assertEqual("reflection", kw["method"])  # 사용자가 명시한 실험 방식을 그대로 전달.
        with patch.object(ActiveEntryRuntime, "session", return_value=result) as session:
            self.assertIs(result, kw["session_factory"]({"robot": motion.robot}))
            self.assertIs(motion, session.call_args.args[0]["motion"])
            self.assertIs(dialog, session.call_args.args[0]["dialog"])
        record.assert_not_called(); vision.close.assert_not_called()
        motion.taught.assert_not_called(); motion.store_items_planned.assert_not_called()

    def session_case(self, *, active, outcome=None, fault=None, unknown_scan=False):
        motion = SimpleNamespace(robot=Mock(), taught=Mock(), store_items_planned=Mock(return_value=[]),
            store_items=Mock(return_value=[]), recover_open_drawer=Mock())
        vision, dialog, storage = Mock(), Mock(), Mock()
        dialog.ask_task.return_value = "RESUME"
        args = SimpleNamespace(active_stage_observation=active, model_layout=False, accept_any_card=False,
            db=Path("not-opened.sqlite3"), drawer_plan=True, level=2, contact_z=-10., no_unknown_scan=not unknown_scan)
        def active_call(args, **kw):
            motion.tray_active_cycle = True
            motion.tray_auto_recovery_allowed = False if fault else outcome.auto_recovery_allowed
            if fault:
                motion.tray_execution_error = fault
                raise fault
            motion.tray_result = outcome
            kw["record"]("candy_can", "BELONGING", "drawer:2")
            return outcome
        with ExitStack() as stack:
            stack.enter_context(patch.object(lab, "wait_for_registered_face", return_value="jihwan"))
            stack.enter_context(patch.object(lab, "open_storage", return_value=storage))
            stack.enter_context(patch.object(lab, "operator"))
            restore = stack.enter_context(patch.object(lab, "_restore_cycle_to_waiting"))
            record = stack.enter_context(patch.object(lab, "record_store"))
            scan = stack.enter_context(patch.object(lab, "scan_with_retries", return_value=[]))
            stack.enter_context(patch.object(lab, "tray_ceiling", return_value=100.))
            stack.enter_context(patch("lab_world.world_context", return_value=None))
            bridge = stack.enter_context(patch("lab_stage_observation.entry.run_storage", side_effect=active_call))
            unknown_store = Mock()
            stack.enter_context(patch.dict(sys.modules, {"scripts.lab_unknown_scan": SimpleNamespace(
                run_integrated_unknown_storage=unknown_store)}))
            if fault:
                with self.assertRaises(type(fault)) as caught:
                    lab.run_session(args, motion.robot, vision, dialog, {}, motion, {}, object(), None, {}, None, Mock())
                self.assertIs(fault, caught.exception)
                value = None
            else:
                value = lab.run_session(args, motion.robot, vision, dialog, {}, motion, {}, object(), None, {}, None, Mock())
        return SimpleNamespace(motion=motion, vision=vision, storage=storage, restore=restore, record=record,
                               scan=scan, bridge=bridge, value=value, unknown_store=unknown_store)

    def test_latest_unknown_storage_is_skipped_after_active_stop(self):
        outcome = TrayResult((), ("candy_can",), False, "partial", (), auto_recovery_allowed=False)
        case = self.session_case(active=True, outcome=outcome, unknown_scan=True)
        case.unknown_store.assert_not_called()
        case.restore.assert_not_called()
        self.assertIs(outcome, case.value)

    def test_latest_native_unknown_storage_remains_on_inactive_path(self):
        case = self.session_case(active=False, unknown_scan=True)
        case.unknown_store.assert_called_once()
        self.assertIs(case.vision, case.unknown_store.call_args.args[1])
        case.bridge.assert_not_called()

    def test_latest_unknown_bin_teaching_mode_is_preserved_without_device_access(self):
        with patch.object(sys, "argv", ["lab_entry", "--teach-unknown-bin", "--typed-input"]), \
                patch.object(lab, "configure_imports"), \
                patch.object(lab, "prepare_terminal_mic", side_effect=AssertionError("microphone forbidden")), \
                patch.object(lab, "open_robot", side_effect=AssertionError("robot forbidden")), \
                patch.object(lab, "teach_unknown_bin") as teach:
            self.assertIsNone(lab.main())
        teach.assert_called_once()

    def test_active_session_replaces_entire_scan_store_block_and_records_once(self):
        outcome = TrayResult(("candy_can",), ("lip_balm",), False, "partial", ())
        case = self.session_case(active=True, outcome=outcome)
        case.bridge.assert_called_once(); case.scan.assert_not_called()
        case.motion.taught.assert_not_called(); case.motion.store_items_planned.assert_not_called()
        case.record.assert_called_once()
        self.assertEqual(("candy_can", "BELONGING", "drawer:2"), case.record.call_args.args[2:])
        # 물품 실패와 무관하게 출입증 실패가 없으면 근태 기록하는 원본 정책 유지.
        case.storage.record_attendance.assert_called_once()
        self.assertIn("립밤", case.restore.call_args.kwargs["speech"])
        self.assertIs(outcome, case.value)
        self.assertEqual(2, result_exit_code(case.value))

    def test_observation_stop_and_execution_exception_never_add_recovery(self):
        outcome = TrayResult((), ("lip_balm",), False, "unconfirmed", (), "time_or_visit_limit", False)
        case = self.session_case(active=True, outcome=outcome)
        self.assertIs(outcome, case.value)
        case.restore.assert_not_called(); case.motion.recover_open_drawer.assert_not_called()
        case.storage.record_attendance.assert_called_once()
        fault = RuntimeError("same original failure")
        case = self.session_case(active=True, fault=fault)
        case.restore.assert_not_called(); case.motion.recover_open_drawer.assert_not_called()
        case.record.assert_not_called(); case.storage.record_attendance.assert_not_called()

    def test_default_session_retains_original_normal_path(self):
        case = self.session_case(active=False)
        case.bridge.assert_not_called(); case.motion.taught.assert_called_once_with("tray_scan")
        case.scan.assert_called_once(); case.motion.store_items_planned.assert_called_once()
        case.storage.record_attendance.assert_called_once(); case.restore.assert_called_once()
        self.assertIsNone(case.value)  # 비active 원본의 None 반환 계약 유지.

    def test_active_complete_result_is_returned_after_unchanged_attendance_and_recovery(self):
        outcome = TrayResult(("candy_can",), (), True)
        case = self.session_case(active=True, outcome=outcome)
        self.assertIs(outcome, case.value)
        case.record.assert_called_once()
        case.storage.record_attendance.assert_called_once()
        case.restore.assert_called_once()
        self.assertIn("모두 마쳤어요", case.restore.call_args.kwargs["speech"])

    def test_restore_guard_applies_only_to_active_path(self):
        result = object(); owner = SimpleNamespace(tray_active_cycle=True, tray_auto_recovery_allowed=False, tray_result=result)
        self.assertIs(result, lab._restore_cycle_to_waiting(Mock(), owner, {}, {}, Mock(), Mock()))
        self.assertFalse(recovery_blocked(SimpleNamespace(tray_active_cycle=False, tray_in_hand=True)))

    def test_stop_report_and_cli_exit_codes_preserve_incomplete_state(self):
        from lab_stage_observation.entry import report_stopped, result_exit_code
        for status, expected in (("time_or_visit_limit", 2), ("partial_information", 2), ("user_interrupted", 130)):
            with self.subTest(status=status):
                result = TrayResult((), ("lip_balm",), False, "original stop reason", (), status, False)
                owner = SimpleNamespace(tray_result=result)
                panel = Mock()
                with redirect_stdout(io.StringIO()) as output:
                    self.assertIs(result, report_stopped(owner, panel))
                self.assertIn(status, output.getvalue())
                self.assertIn(result.reason, output.getvalue())
                self.assertEqual("error", panel.update.call_args.kwargs["phase"])
                self.assertIn(status, panel.update.call_args.kwargs["message"])
                self.assertEqual(expected, result_exit_code(result))
                # 실제 CLI 말단 코드만 격리해 종료 코드를 확인한다. main/장비 초기화는 실행하지 않는다.
                tree = ast.parse((ROOT / "scripts/lab_entry.py").read_text())
                final = tree.body[-1]
                namespace = {"__name__": "__main__", "main": lambda: result, "sys": sys, "subprocess": subprocess}
                with self.assertRaises(SystemExit) as exit:
                    exec(compile(ast.Module(body=[final], type_ignores=[]), "synthetic-cli-tail", "exec"), namespace)
                self.assertEqual(expected, exit.exception.code)
        self.assertEqual(0, result_exit_code(None))
        self.assertEqual(0, result_exit_code(TrayResult(complete=True)))

    def test_main_non_ui_returns_run_result_and_ui_does_not_swallow_active_error(self):
        # main의 최종 dispatch만 추출한다. 파일 검사/센서 조회/음성 준비는 실행하지 않는다.
        import contextlib
        tree = ast.parse((ROOT / "scripts/lab_entry.py").read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")
        dispatch = main.body[-1]
        function = ast.FunctionDef(name="dispatch", args=ast.arguments(posonlyargs=[],args=[ast.arg(arg="args")],
            kwonlyargs=[],kw_defaults=[],defaults=[]), body=[dispatch], decorator_list=[])
        code = compile(ast.fix_missing_locations(ast.Module(body=[function],type_ignores=[])), "synthetic-main-dispatch", "exec")
        result = TrayResult(complete=False, reason="stopped", stop_status="time_or_visit_limit",auto_recovery_allowed=False)
        runner = Mock(return_value=result)
        namespace = {"run":runner,"VOICE":Path("unused"),"sys":sys,"time":__import__("time")}
        exec(code,namespace)
        self.assertIs(result, namespace["dispatch"](SimpleNamespace(ui=False)))
        modules={"lab_web":SimpleNamespace(Panel=Mock(),serve=lambda *a: contextlib.nullcontext())}
        args=SimpleNamespace(ui=True,active_stage_observation=True,db=None,ui_admin=False,ui_mic=None,
            ui_host="synthetic",ui_port=0,ui_cert=None,ui_key=None)
        with patch.dict(sys.modules,modules),redirect_stdout(io.StringIO()):
            self.assertIs(result,namespace["dispatch"](args))
            error=RuntimeError("original UI fault");runner.side_effect=error
            with self.assertRaises(RuntimeError) as caught:namespace["dispatch"](args)
            self.assertIs(error,caught.exception)

    def test_outer_loop_preserves_fault_and_stop_before_owner_close_without_recovery(self):
        cases = ((RuntimeError("fault"), True, False), (KeyboardInterrupt(), True, False), (object(), True, False),
                 (TrayResult(("candy_can",), ("lip_balm",), False, "capacity partial"), True, True),
                 (TrayResult(("candy_can",), (), True), True, True), (None, False, True))
        for outcome, active, once in cases:
            with self.subTest(outcome=type(outcome).__name__,active=active,once=once):
                events=[]; robot, vision, motion = Mock(), Mock(), SimpleNamespace()
                robot.tcp.return_value=([0.]*6, 0)
                robot.flange.return_value=[0.]*6
                robot.close.side_effect=lambda: events.append("robot.close")
                vision.close.side_effect=lambda: events.append("vision.close")
                def cycle(*a):
                    motion.tray_active_cycle=active
                    motion.tray_auto_recovery_allowed=(outcome.auto_recovery_allowed if isinstance(outcome,TrayResult) else not active)
                    events.append("cycle")
                    if isinstance(outcome, BaseException):
                        motion.tray_execution_error=outcome
                        raise outcome
                    motion.tray_result=outcome
                    return outcome
                def prepare(*a,**kw): events.append("prepare")
                modules={"track_card":SimpleNamespace(angular_error=lambda *a:0.,load_calibration=lambda *a:object()),
                    "track_card_v4":SimpleNamespace(stop_if_needed=lambda *a:events.append("stop")),
                    "track_card_v5":SimpleNamespace(HandoverRobot=lambda *a:robot,load_views=lambda *a:{"waiting":[],"card_view":[]},prepare_handover=prepare)}
                args=SimpleNamespace(teaching=Path("none"),poses=Path("none"),calibration=Path("none"),card_drop_top=True,
                    drawer_plan=True,space_file=Path("none"),card_weights=None,item_weights=None,accept_any_card=False,
                    no_preview=True,prefix="synthetic",card_view_dx=0.,card_view_tilt=0.,model_layout=False,drawer_io="controller",
                    card_reach_mm=0.,card_entry="movej",no_soft_grip=False,wall_push=False,card_holder_view=False,no_card_follow=False,
                    active_stage_observation=active,once=once)
                with patch.dict(sys.modules,modules),patch("lab_stage_observation.entry.prepare_entry"), \
                        patch.object(lab,"load_teaching",return_value={}),patch("lab_drawer_space.load_space",return_value={}), \
                        patch("lab_entry_vision.LabVision",return_value=vision),patch.object(lab,"face_settings",return_value={}), \
                        patch.object(lab,"new_dialog"),patch.object(lab,"operator"),patch.object(lab,"LabMotion",return_value=motion), \
                        patch.object(lab,"run_session",side_effect=cycle),patch.object(lab,"_restore_cycle_to_waiting") as restore:
                    if isinstance(outcome,BaseException):
                        with self.assertRaises(type(outcome)) as caught:lab.run(args)
                        self.assertIs(outcome,caught.exception)
                        self.assertEqual(["prepare","cycle","stop","vision.close","robot.close"],events)
                    else:
                        value = lab.run(args)
                        self.assertIs(outcome, value)
                        from lab_stage_observation.entry import result_exit_code
                        expected = 2 if isinstance(outcome,TrayResult) and not outcome.complete else 0
                        self.assertEqual(expected, result_exit_code(value))
                        self.assertEqual(["prepare","cycle","vision.close","robot.close"],events)
                    restore.assert_not_called()
                    robot.require_path_start.assert_called_once()


if __name__ == "__main__":
    unittest.main()
