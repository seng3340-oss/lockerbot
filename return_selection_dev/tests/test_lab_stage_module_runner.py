"""단독 runner 교차 시험. 생성자는 모두 가짜이고 기록은 임시 폴더만 사용한다."""
from contextlib import contextmanager, ExitStack, redirect_stdout, redirect_stderr
from copy import deepcopy
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker")]
import lab_entry as lab
import lab_stage_test as runner
from lab_stage_observation.types import Stop
from lab_tray_types import TrayResult


TEACHING = {
    "tray_corner_a": {"tcp": [0., 0., 0., 0., 180., 0.]},
    "tray_corner_b": {"tcp": [250., 250., 0., 0., 180., 0.]},
    "tray_pick_axis": {"tcp": [125., 125., 0., 0., 180., 0.]},
    "tray_scan": {"tcp": [125., 125., 300., 0., 180., 0.], "joints": [0.] * 6},
    "drawer_view_1": {"tcp": [1.] * 6, "joints": [1.] * 6, "level": 1},
}
POSES = {"waiting": [0.] * 6, "greeting": [1.] * 6, "card_view": [2.] * 6}


class NoDeepcopy:
    def __deepcopy__(self, memo):
        raise AssertionError("raw observation deepcopy forbidden")


class ModuleRunnerTests(unittest.TestCase):
    @contextmanager
    def fixture(self, extra=(), *, record=True):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            files = {name: folder / name for name in ("config.json", "teaching.json", "poses.json", "calibration.json", "weights.pt", "space.json")}
            for path in files.values():
                path.write_text("{}")
            files["teaching.json"].write_text(json.dumps(TEACHING))
            args = runner.parser().parse_args(["--execute", "--teaching", str(files["teaching.json"]),
                "--config", str(files["config.json"]), "--poses", str(files["poses.json"]),
                "--calibration", str(files["calibration.json"]), "--item-weights", str(files["weights.pt"]),
                "--space-file", str(files["space.json"]), "--log-dir", str(folder / "logs"), *extra])
            timeline = []
            vision = SimpleNamespace(close=Mock(side_effect=lambda: timeline.append("vision.close")))
            robot = Mock()
            robot.close.side_effect = lambda: timeline.append("robot.close")
            robot.tcp.return_value = ([0., 0., 250., 0., 0., 0.], 0)
            robot.flange.return_value = [0.] * 6
            motion = SimpleNamespace()
            observed = SimpleNamespace(status=Stop.FULFILLED, reason="", visits=3, valid_views=3, scene=NoDeepcopy())
            session = SimpleNamespace(run=Mock(side_effect=lambda **kw: timeline.append("observe") or observed))
            runtime = SimpleNamespace(live_preflight=Mock(side_effect=lambda ctx: timeline.append("preflight")),
                                      session=Mock(return_value=session))
            logger = Mock()
            logger.event.side_effect = lambda event: timeline.append(("event", event["event"]))
            def prepare(robot, poses, *, opening):
                timeline.append(("prepare", opening))
            store_result = TrayResult(("candy_can",), (), True, observation_result=NoDeepcopy(),
                                      observation_history=(NoDeepcopy(),))
            def store(args, **kwargs):
                timeline.append("store")
                if record:
                    kwargs["record"]("candy_can", "BELONGING", "drawer:main:level:2")
                return store_result
            with ExitStack() as stack:
                def mocked(target, **kwargs):
                    return stack.enter_context(patch(target, **kwargs))
                patches = dict(
                    prepare_entry=mocked("lab_stage_observation.entry.prepare_entry", return_value=runtime),
                    imports=mocked("lab_entry.configure_imports"),
                    vision=mocked("lab_tray_vision.TrayVision", side_effect=lambda *a, **k: timeline.append("vision") or vision),
                    robot=mocked("lab_entry.open_robot", side_effect=lambda *a: timeline.append("robot") or robot),
                    motion=mocked("lab_entry.LabMotion", return_value=motion),
                    store=mocked("lab_stage_observation.entry.run_storage", side_effect=store),
                    space=mocked("lab_drawer_space.load_space", return_value={1: {}, 2: {}}),
                    calibration=mocked("track_card.load_calibration", return_value=np.eye(4)),
                    poses=mocked("track_card_v5.load_views", return_value=deepcopy(POSES)),
                    prepare=mocked("track_card_v5.prepare_handover", side_effect=prepare),
                    stop=mocked("track_card_v4.stop_if_needed"),
                    logger=mocked("lab_stage_observation.eventlog.EventWriter", return_value=logger),
                    model=mocked("lab_entry.model_teaching", return_value={**deepcopy(TEACHING), "model_only": "synthetic"}),
                    shifted=mocked("lab_model_layout.shifted_card_view", return_value=[3.] * 6),
                )
                for target in ("sqlite3.connect", "lab_entry.run", "lab_entry.run_session", "lab_entry.new_dialog",
                               "lab_entry_vision.LabVision._load_face", "lab_entry_vision.LabVision._load_card_model"):
                    mocked(target, side_effect=AssertionError("workflow/DB/face/card forbidden"))
                stdout, stderr = io.StringIO(), io.StringIO()
                stack.enter_context(redirect_stdout(stdout)); stack.enter_context(redirect_stderr(stderr))
                yield SimpleNamespace(args=args, files=files, folder=folder, timeline=timeline, vision=vision,
                    robot=robot, motion=motion, runtime=runtime, session=session, observed=observed,
                    logger=logger, patches=patches, stdout=stdout, stderr=stderr)

    def test_import_default_and_help_never_construct_resources_or_open_database(self):
        for mode in ("import", "default", "help"):
            with self.subTest(mode=mode):
                script = '''
import sqlite3,sys,types
import lab_entry as lab
import lab_entry_vision as native
def forbidden(*args,**kwargs): raise AssertionError('RESOURCE_FORBIDDEN')
sqlite3.connect=forbidden
lab.configure_imports=forbidden
lab.open_robot=forbidden
native.LabVision.__init__=forbidden
sys.modules['pyrealsense2']=types.SimpleNamespace(context=forbidden,pipeline=forbidden)
import lab_stage_test as runner
if %r=='default': raise SystemExit(runner.main([]))
if %r=='help': runner.main(['--help'])
''' % (mode, mode)
                result = subprocess.run([sys.executable, "-B", "-c", script], cwd=ROOT,
                    env={**os.environ, "PYTHONPATH": str(ROOT / "scripts"), "PYTHONDONTWRITEBYTECODE": "1"},
                    capture_output=True, text=True, timeout=15)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertNotIn("RESOURCE_FORBIDDEN", result.stderr)

    def test_direct_run_without_execute_cannot_bypass_boundary(self):
        with self.fixture() as f:
            f.args.execute=False
            with self.assertRaises(ValueError):
                runner.run(f.args)
            f.patches['prepare_entry'].assert_not_called()
            f.patches['vision'].assert_not_called()
            f.patches['robot'].assert_not_called()

    def test_default_store_uses_guarded_api_with_no_faces_cards_or_db_and_small_summary(self):
        with self.fixture() as f:
            self.assertEqual(runner.run(f.args), 0)
            call=f.patches['vision'].call_args
            self.assertEqual(call.args, (None,None,f.args.item_weights))
            self.assertIs(call.kwargs['load_face'],False)
            self.assertIs(call.kwargs['load_card'],False)
            f.patches['store'].assert_called_once()
            self.assertIs(f.patches['store'].call_args.kwargs['vision'],f.vision)
            self.assertIs(f.patches['store'].call_args.kwargs['motion'],f.motion)
            self.assertFalse(f.motion.wall_push)
            f.runtime.session.assert_not_called()
            f.patches['prepare'].assert_called_once_with(f.robot, f.patches['poses'].return_value,
                                                       opening=str(lab.RG2_IDLE_OPENING))
            self.assertLess(f.timeline.index('vision'),f.timeline.index('robot'))
            self.assertLess(f.timeline.index('preflight'),f.timeline.index(('prepare',str(lab.RG2_IDLE_OPENING))))
            recorded=[c.args[0] for c in f.logger.event.call_args_list if c.args[0]['event']=='test_storage_completed']
            self.assertEqual(recorded[0]['kind'],'BELONGING')
            self.assertFalse(recorded[0]['operational_database_written'])
            summary=json.loads(next((f.folder/'logs').glob('session-*/summary.json')).read_text())
            self.assertEqual(summary['result']['stored'],['candy_can'])
            self.assertNotIn('observation_history',summary['result'])
            self.assertNotIn('observation_result',summary['result'])
            f.vision.close.assert_called_once(); f.robot.close.assert_called_once()
            f.patches['stop'].assert_not_called()

    def test_observation_only_never_constructs_motion_or_loads_drawer_space(self):
        with self.fixture(['--observe-only']) as f:
            f.args.space_file=Path('/does/not/exist/drawer.json')
            self.assertEqual(runner.run(f.args), 0)
            f.patches['space'].assert_not_called()
            f.patches['motion'].assert_not_called()
            f.patches['store'].assert_not_called()
            f.session.run.assert_called_once_with(allow_observation_motion=True)
            context=f.runtime.session.call_args.args[0]
            self.assertIs(context['robot'],f.robot)
            self.assertIs(context['vision'],f.vision)
            self.assertFalse(context['motion'].tray_in_hand)
            f.vision.close.assert_called_once(); f.robot.close.assert_called_once()

    def test_camera_or_item_model_initialization_failure_precedes_robot_creation(self):
        for reason in ('model load failed','camera missing'):
            with self.subTest(reason=reason), self.fixture() as f:
                error=RuntimeError(reason)
                f.patches['vision'].side_effect=error
                with self.assertRaises(RuntimeError) as caught: runner.run(f.args)
                self.assertIs(caught.exception,error)
                f.patches['robot'].assert_not_called()
                f.patches['prepare'].assert_not_called()
                f.patches['stop'].assert_not_called()
                f.robot.close.assert_not_called()

    def test_live_preflight_failure_precedes_any_preparation_and_closes_once(self):
        with self.fixture() as f:
            error=RuntimeError('synthetic read-only preflight failed')
            f.runtime.live_preflight.side_effect=error
            with self.assertRaises(RuntimeError) as caught: runner.run(f.args)
            self.assertIs(caught.exception,error)
            f.patches['prepare'].assert_not_called()
            f.patches['model'].assert_not_called()
            f.patches['store'].assert_not_called()
            f.patches['stop'].assert_called_once_with(f.robot)
            f.vision.close.assert_called_once();f.robot.close.assert_called_once()

    def test_original_execution_exception_survives_log_stop_and_close_failures(self):
        for error in (RuntimeError('synthetic move failure'),KeyboardInterrupt()):
            with self.subTest(error=type(error).__name__),self.fixture() as f:
                f.patches['store'].side_effect=error
                f.logger.event.side_effect=OSError('synthetic log denied')
                f.patches['stop'].side_effect=RuntimeError('synthetic protected controller')
                f.vision.close.side_effect=OSError('synthetic camera close failed')
                f.robot.close.side_effect=RuntimeError('synthetic robot close failed')
                with self.assertRaises(type(error)) as caught:runner.run(f.args)
                self.assertIs(caught.exception,error)
                f.patches['stop'].assert_called_once_with(f.robot)
                f.vision.close.assert_called_once();f.robot.close.assert_called_once()
                f.robot.gripper.assert_not_called()

    def test_native_announce_uses_terminal_only_and_restores_global_dialog(self):
        with self.fixture() as f:
            old=SimpleNamespace(say=Mock(side_effect=AssertionError("old voice dialog called")))
            def store(args,**kwargs):
                lab.announce("모듈 시험 안내")
                return TrayResult(complete=True)
            f.patches["store"].side_effect=store
            with patch.object(lab,"DIALOG",old),patch("subprocess.run",side_effect=AssertionError("TTS process forbidden")):
                self.assertEqual(runner.run(f.args),0)
                self.assertIs(lab.DIALOG,old)
            old.say.assert_not_called()
            self.assertIn("모듈 시험 안내",f.stdout.getvalue())

    def test_model_generation_reuses_native_preparation_and_preserves_saved_teaching(self):
        with self.fixture(['--model-layout']) as f:
            generated={**deepcopy(TEACHING),'model_only':'synthetic generated'}
            generated['tray_pick_axis']={'tcp':[999.,999.,0.,0.,180.,0.]}
            f.patches['model'].return_value=generated
            self.assertEqual(runner.run(f.args),0)
            f.patches['model'].assert_called_once()
            call=f.patches['model'].call_args
            self.assertIs(call.args[0],f.robot)
            self.assertEqual(call.args[1],[3.]*6)
            np.testing.assert_array_equal(call.args[2],np.eye(4))
            self.assertEqual(call.kwargs,dict(include_drawer_center=False,include_card_drop=False))
            teaching=f.patches['store'].call_args.kwargs['teaching']
            self.assertEqual(teaching['tray_pick_axis'],TEACHING['tray_pick_axis'])
            self.assertEqual(teaching['drawer_view_1'],TEACHING['drawer_view_1'])
            self.assertEqual(teaching['model_only'],'synthetic generated')

    def test_profile_teaching_is_used_without_silent_model_override(self):
        with self.fixture() as f:
            f.files['config.json'].write_text(json.dumps({'module_test':{'teaching_file':'teaching.json'}}))
            f.args.teaching=None;f.args.model_layout=None
            self.assertEqual(runner.run(f.args),0)
            self.assertEqual(f.args.teaching,f.files['teaching.json'])
            self.assertFalse(f.args.model_layout)
            f.patches['model'].assert_not_called()

    def test_missing_files_and_bad_settings_fail_before_any_resource_creation(self):
        for problem in ('weights','space','contact'):
            with self.subTest(problem=problem),self.fixture() as f:
                if problem=='weights':f.args.item_weights=Path('/missing/weights.pt')
                if problem=='space':f.args.space_file=Path('/missing/space.json')
                if problem=='contact':f.args.contact_z=100.
                with self.assertRaises(ValueError):runner.run(f.args)
                f.patches['vision'].assert_not_called()
                f.patches['robot'].assert_not_called()


if __name__=='__main__':
    unittest.main()
