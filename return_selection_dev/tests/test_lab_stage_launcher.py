"""단일 실행기/사전 점검의 무장비 계약. --execute 경로는 실제로 실행하지 않는다."""
from contextlib import redirect_stdout
import hashlib
import io
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
import lab_stage_preflight as preflight
LAUNCHER=ROOT/'scripts/run_lockerbot_stage.sh'


class StageLauncherTests(unittest.TestCase):
    def shell(self,args=(),*,env=None):
        return subprocess.run(['bash',str(LAUNCHER),*args],cwd=ROOT,
            env={**os.environ,**(env or {})},capture_output=True,text=True,timeout=20)

    def test_help_and_command_preview_do_not_require_python_or_open_anything(self):
        missing='/no-such-python-for-offline-test'
        result=self.shell(['--help'],env={'LOCKERBOT_LAB_PYTHON':missing})
        self.assertEqual(0,result.returncode,result.stderr)
        self.assertIn('--execute',result.stdout)
        result=self.shell(['--print-command','--tray-grasp-method','reflection','--once'],
            env={'LOCKERBOT_LAB_PYTHON':missing,'LOCKERBOT_DSR_WS':'/synthetic external dsr',
                 'LOCKERBOT_LAB_DOMAIN_ID':'30'})
        self.assertEqual(0,result.returncode,result.stderr)
        command=shlex.split(result.stdout)
        self.assertIn('LOCKERBOT_LAB_PYTHON='+missing,command)
        self.assertIn('LOCKERBOT_DSR_WS=/synthetic external dsr',command)
        self.assertIn('LOCKERBOT_LAB_DOMAIN_ID=30',command)
        self.assertIn(str(ROOT/'scripts/run_lockerbot_lab.sh'),command)
        for arg in ['--execute','--drawer-plan','--active-stage-observation','--typed-input','--no-voice','--no-wall-push','--model-layout','--once']:
            self.assertIn(arg,command)
        self.assertEqual('reflection',command[command.index('--tray-grasp-method')+1])
        self.assertEqual('lab_stage_observation.runtime:build',command[command.index('--stage-observation-runtime')+1])

    def test_local_profile_priority_never_generates_physical_settings(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);scripts=root/'scripts';scripts.mkdir()
            launcher=scripts/'run_lockerbot_stage.sh';launcher.write_bytes(LAUNCHER.read_bytes())
            local=root/'config/local/stage-observation.json'
            def chosen(extra=(),env_config=None):
                env={**os.environ,'LOCKERBOT_LAB_PYTHON':'/not-needed-in-preview'}
                env.pop('LOCKERBOT_STAGE_CONFIG',None)
                if env_config:env['LOCKERBOT_STAGE_CONFIG']=env_config
                result=subprocess.run(['bash',str(launcher),'--print-command',*extra],env=env,capture_output=True,text=True,timeout=10)
                self.assertEqual(0,result.returncode,result.stderr)
                words=shlex.split(result.stdout)
                return words[words.index('--stage-observation-config')+1]
            self.assertEqual(str(root/'config/lab/stage-observation.json'),chosen())
            self.assertFalse(local.exists())
            local.parent.mkdir(parents=True);local.write_text('{}')
            self.assertEqual(str(local),chosen())
            self.assertEqual('/synthetic env profile',chosen(env_config='/synthetic env profile'))
            self.assertEqual('/synthetic explicit profile',chosen(['--config','/synthetic explicit profile'],env_config='/synthetic env profile'))
            with patch.object(preflight,'ROOT',root),patch.dict(os.environ,{'LOCKERBOT_STAGE_CONFIG':''}):
                self.assertEqual(local,preflight.default_config())
            with patch.object(preflight,'ROOT',root),patch.dict(os.environ,{'LOCKERBOT_STAGE_CONFIG':'/synthetic env profile'}):
                self.assertEqual(Path('/synthetic env profile'),preflight.default_config())

    def test_default_and_check_call_only_preflight_using_selected_python(self):
        with tempfile.TemporaryDirectory(prefix='lockerbot launcher ') as folder:
            log=Path(folder)/'args.log';python=Path(folder)/'python stub'
            python.write_text('#!/bin/sh\nprintf "%s\\n" "$@" > '+shlex.quote(str(log))+'\nexit 2\n')
            python.chmod(0o700)
            env={'LOCKERBOT_LAB_PYTHON':str(python),'LOCKERBOT_DSR_WS':'/synthetic dsr','LOCKERBOT_LAB_DOMAIN_ID':'30'}
            for args in ([],['--check','--json']):
                with self.subTest(args=args):
                    result=self.shell(args,env=env)
                    self.assertEqual(2,result.returncode,result.stderr)
                    values=log.read_text().splitlines()
                    self.assertIn(str(ROOT/'scripts/lab_stage_preflight.py'),values)
                    self.assertNotIn('--execute',values)
                    self.assertNotIn(str(ROOT/'scripts/lab_entry.py'),values)
                    self.assertEqual('/synthetic dsr',values[values.index('--dsr-ws')+1])
                    self.assertEqual('reuse',values[values.index('--driver-mode')+1])
        self.assertEqual('reuse',preflight.parser().parse_args([]).driver_mode)

    def test_invalid_or_unexecutable_inputs_fail_before_execution(self):
        for args in (['--check','--execute'],['--tray-grasp-method','unknown'],['--domain-id','$(touch /tmp/forbidden)'],['--unknown-option']):
            with self.subTest(args=args):
                self.assertEqual(2,self.shell(args).returncode)
        result=self.shell(['--check'],env={'LOCKERBOT_LAB_PYTHON':'/no-such-python'})
        self.assertEqual(2,result.returncode)
        self.assertIn('noexec',result.stderr)

    def test_preview_preserves_spaces_and_shell_metacharacters_as_single_values(self):
        with tempfile.TemporaryDirectory() as folder:
            marker=Path(folder)/'must-not-exist'
            value=str(Path(folder)/('config $(touch '+str(marker)+') with spaces.json'))
            result=self.shell(['--print-command','--config',value])
            self.assertEqual(0,result.returncode,result.stderr)
            words=shlex.split(result.stdout)
            self.assertEqual(value,words[words.index('--stage-observation-config')+1])
            self.assertFalse(marker.exists())

    def test_preflight_checks_specs_and_files_without_importing_runtime_or_opening_db(self):
        args=preflight.parser().parse_args([])
        path=ROOT/'config/lab/stage-observation.json'
        before=hashlib.sha256(path.read_bytes()).hexdigest()
        with patch('sqlite3.connect',side_effect=AssertionError('DB forbidden')), \
                patch('socket.socket',side_effect=AssertionError('network forbidden')), \
                patch('importlib.import_module',side_effect=AssertionError('runtime import forbidden')):
            report=preflight.collect(args,find_spec=lambda name:SimpleNamespace(origin='synthetic package spec'))
        self.assertFalse(report['hardware_or_db_opened'])
        self.assertFalse(report['ros_sourced'])
        self.assertFalse(report['drivers_started'])
        self.assertFalse(report['settings_written'])
        checks={c['name']:c for c in report['checks']}
        for name in ('controller','gripper_service','camera'):
            self.assertEqual('connection_wait',checks[name]['state'])
        self.assertEqual('unchecked',checks['database']['state'])
        self.assertEqual(before,hashlib.sha256(path.read_bytes()).hexdigest())

    def test_runtime_source_lookup_does_not_execute_parent_or_factory(self):
        with tempfile.TemporaryDirectory() as folder:
            package=Path(folder)/'synthetic_stage_plugin';package.mkdir()
            (package/'__init__.py').write_text("raise AssertionError('parent import forbidden')\n")
            source=package/'runtime.py'
            source.write_text("raise AssertionError('module import forbidden')\ndef build(config):\n raise AssertionError('factory forbidden')\n")
            with patch.object(sys,'path',[folder,*sys.path]):
                self.assertEqual(str(source.resolve()),preflight._runtime_source('synthetic_stage_plugin.runtime:build'))
            self.assertNotIn('synthetic_stage_plugin',sys.modules)
            self.assertNotIn('synthetic_stage_plugin.runtime',sys.modules)

    def test_malformed_calibration_and_missing_motion_are_not_approved(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'config.json';config.write_text(json.dumps({'candidates':[],'adaptive':{},'gripper_occlusion':{}}))
            calibration=Path(folder)/'calibration.json';calibration.write_text(json.dumps({'T_flange_camera_mm':[[0.]*4]*3+[[0.,0.,0.,1.]]}))
            args=preflight.parser().parse_args(['--config',str(config),'--calibration',str(calibration)])
            report=preflight.collect(args,find_spec=lambda name:SimpleNamespace())
            self.assertEqual('blocked',report['status'])
            for name in ('candidate_settings','adaptive_settings','gripper_occlusion','calibration_matrix'):
                self.assertIn(name,report['blocked'])

    def test_explicit_live_probe_uses_only_read_requests_and_device_inventory_with_mock_modules(self):
        request = type("SyntheticReadRequest", (), {})
        kinds = [SimpleNamespace(Request=request) for _ in range(3)]
        state, tcp, gripper = Mock(), Mock(), Mock()
        state.call_async.return_value.done.return_value = True
        state.call_async.return_value.result.return_value = SimpleNamespace(success=True, robot_state=1)
        tcp.call_async.return_value.done.return_value = True
        tcp.call_async.return_value.result.return_value = SimpleNamespace(success=True, info="grip")
        for client in (state, tcp, gripper):client.wait_for_service.return_value = True
        node = Mock(); node.create_client.side_effect = [state, tcp, gripper]
        ros = Mock(); ros.ok.return_value = False; ros.create_node.return_value = node
        device = Mock(); device.get_info.return_value = "Intel RealSense D435I"
        rs = Mock(); rs.context.return_value.query_devices.return_value = [device]
        args = SimpleNamespace(connect_timeout=3., prefix="/synthetic/controller", controller_only=False)
        report = preflight.live_report(args, modules=(ros, *kinds, rs))
        self.assertTrue(report["ready"])
        state.call_async.assert_called_once(); tcp.call_async.assert_called_once()
        gripper.call_async.assert_not_called()  # 존재 확인만; RG2 명령은 절대 보내지 않음.
        rs.pipeline.assert_not_called()
        node.destroy_node.assert_called_once(); ros.shutdown.assert_called_once()
        self.assertFalse(report["frame_sync_verified"])
        self.assertFalse(report["motion_command_sent"])
        self.assertFalse(report["database_opened"])

    def test_live_probe_reports_unready_state_without_activating_controller_or_touching_camera(self):
        request = type("SyntheticReadRequest", (), {})
        kinds = [SimpleNamespace(Request=request) for _ in range(3)]
        clients = [Mock() for _ in range(3)]
        for client in clients:client.wait_for_service.return_value = True
        clients[0].call_async.return_value.done.return_value = True
        clients[0].call_async.return_value.result.return_value = SimpleNamespace(success=True,robot_state=6)
        clients[1].call_async.return_value.done.return_value = True
        clients[1].call_async.return_value.result.return_value = SimpleNamespace(success=True,info="wrong_tcp")
        ros = Mock(); ros.ok.return_value = True; ros.create_node.return_value.create_client.side_effect = clients
        camera = Mock()
        args = SimpleNamespace(connect_timeout=3.,prefix="/synthetic/controller",controller_only=True)
        report = preflight.live_report(args,modules=(ros,*kinds,camera))
        self.assertFalse(report["ready"])
        self.assertEqual(["controller_state","active_tcp"],[x["name"] for x in report["checks"] if x["state"]=="connection_wait"])
        self.assertFalse(camera.mock_calls)
        ros.init.assert_not_called(); ros.shutdown.assert_not_called()
        clients[2].call_async.assert_not_called()

    def test_cli_check_in_guarded_subprocess_does_not_initialize_devices(self):
        code="""
import runpy,sys,sqlite3,socket,types
import lab_entry as lab
def forbidden(*a,**k):raise AssertionError('DEVICE_OR_DB_FORBIDDEN')
lab.configure_imports=forbidden
lab.open_robot=forbidden
lab.prepare_terminal_mic=forbidden
sqlite3.connect=forbidden
socket.socket=forbidden
sys.modules['pyrealsense2']=types.SimpleNamespace(__spec__=None,context=forbidden,pipeline=forbidden)
sys.argv=['lab_stage_preflight','--check','--json']
runpy.run_module('lab_stage_preflight',run_name='__main__')
"""
        env={**os.environ,'PYTHONPATH':str(ROOT/'scripts'),'PYTHONDONTWRITEBYTECODE':'1'}
        p=subprocess.run([sys.executable,'-B','-c',code],cwd=ROOT,env=env,capture_output=True,text=True,timeout=20)
        self.assertIn(p.returncode,(0,2),p.stderr)
        report=json.loads(p.stdout)
        self.assertFalse(report['hardware_or_db_opened'])
        self.assertNotIn('DEVICE_OR_DB_FORBIDDEN',p.stderr)


if __name__=='__main__':unittest.main()
