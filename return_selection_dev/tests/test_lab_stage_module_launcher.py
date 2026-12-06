"""단독 모듈 셸 경계 시험. execute 분기도 복제된 셸과 가짜 Python/driver만 실행한다."""
import json
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
LAUNCHER = ROOT / "scripts/run_lockerbot_stage_test.sh"


class ModuleLauncherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / "synthetic project"
        scripts = self.root / "scripts"; scripts.mkdir(parents=True)
        self.setup = self.root / "synthetic ros setup.bash"
        self.setup.write_text('printf "ros\\n" >> "$SOURCE_TRACE"\n')
        self.launcher = scripts / LAUNCHER.name
        self.launcher.write_text(LAUNCHER.read_text().replace('/opt/ros/jazzy/setup.bash', str(self.setup)))
        self.dsr = self.root / "external ws_dsr" / "ws_dsr"
        (self.dsr / "install").mkdir(parents=True)
        (self.dsr / "install/local_setup.bash").write_text('printf "dsr\\n" >> "$SOURCE_TRACE"\n')
        self.audit = self.root / "calls.jsonl"
        self.source_trace = self.root / "source.txt"
        self.driver_trace = self.root / "driver.txt"
        self.docker_trace = self.root / "docker.txt"
        self.bin = self.root / "fake bin"; self.bin.mkdir()
        self.python = self.bin / "fake python"
        self.python.write_text('''#!/usr/bin/env python3
import json,os,sys
from pathlib import Path
args=sys.argv[1:]
kind='runner' if any(a.endswith('/lab_stage_test.py') for a in args) else 'preflight'
with Path(os.environ['AUDIT_LOG']).open('a') as stream:
 stream.write(json.dumps({'kind':kind,'args':args,'domain':os.environ.get('ROS_DOMAIN_ID')})+'\\n')
if kind=='runner': raise SystemExit(int(os.environ.get('RUNNER_EXIT','0')))
if '--check' in args: raise SystemExit(int(os.environ.get('CHECK_EXIT','0')))
if '--import-check' in args: raise SystemExit(int(os.environ.get('ABI_EXIT','0')))
if '--controller-only' in args:
 p=Path(os.environ['QUERY_COUNT']);count=int(p.read_text())+1 if p.exists() else 1;p.write_text(str(count))
 if count<=int(os.environ.get('QUERY_FAIL_UNTIL','0')):
  print('SYNTHETIC_CONTROLLER_NOT_READY');raise SystemExit(2)
 raise SystemExit(0)
raise SystemExit(int(os.environ.get('LIVE_EXIT','0')))
''')
        self.python.chmod(0o700)
        driver = scripts / "start_lockerbot_lab_driver.sh"
        driver.write_text('#!/bin/bash\nprintf "%s\\n" "$@" >> "$DRIVER_TRACE"\nif [[ "${DRIVER_EXIT:-0}" != 0 ]]; then echo MOCK_DRIVER_FAILURE; fi\nexit "${DRIVER_EXIT:-0}"\n')
        (self.bin / "pgrep").write_text('#!/bin/sh\nexit "${MOCK_PGREP_EXIT:-1}"\n')
        (self.bin / "pgrep").chmod(0o700)
        docker = self.bin / "docker"
        docker.write_text('''#!/bin/sh
printf '%s\\n' "$@" >> "$DOCKER_TRACE"
if [ "${MOCK_DOCKER_MODE:-missing}" = missing ]; then exit 1; fi
if [ "$1" = container ]; then exit 0; fi
if [ "${MOCK_DOCKER_MODE}" = stopped ]; then printf 'false\\n'; else printf 'true\\n'; fi
''')
        docker.chmod(0o700)
        self.env = {k:v for k,v in os.environ.items() if not k.startswith('LOCKERBOT_')}
        self.env.update(LOCKERBOT_LAB_PYTHON=str(self.python), LOCKERBOT_DSR_WS=str(self.dsr),
            LOCKERBOT_LAB_DOMAIN_ID='30', PATH=str(self.bin)+os.pathsep+os.environ['PATH'],
            AUDIT_LOG=str(self.audit), QUERY_COUNT=str(self.root/'query-count.txt'),
            SOURCE_TRACE=str(self.source_trace), DRIVER_TRACE=str(self.driver_trace), DOCKER_TRACE=str(self.docker_trace),
            TMPDIR=str(self.root))

    def shell(self, args=(), **env):
        return subprocess.run(['bash',str(self.launcher),*args],cwd=self.root,
            env={**self.env,**env},capture_output=True,text=True,timeout=15)

    def calls(self):
        return [json.loads(line) for line in self.audit.read_text().splitlines()] if self.audit.exists() else []

    def test_default_check_is_module_storage_without_ros_or_driver(self):
        result=self.shell()
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(len(self.calls()),1)
        call=self.calls()[0]
        self.assertEqual(call['kind'],'preflight')
        for flag in ('--check','--module-only'): self.assertIn(flag,call['args'])
        self.assertNotIn('--observation-only',call['args'])
        self.assertEqual(call['args'][call['args'].index('--driver-mode')+1],'reuse')
        self.assertFalse(self.source_trace.exists())
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(self.docker_trace.exists())
        result=self.shell(['--check','--observe-only'])
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('--observation-only',self.calls()[-1]['args'])

    def test_help_and_preview_do_not_require_interpreter_and_never_call_workflow(self):
        result=self.shell(['--help'],LOCKERBOT_LAB_PYTHON='/does/not/exist')
        self.assertEqual(result.returncode,0,result.stderr)
        result=self.shell(['--print-command'],LOCKERBOT_LAB_PYTHON='/does/not/exist')
        self.assertEqual(result.returncode,0,result.stderr)
        command=shlex.split(result.stdout)
        self.assertIn(str(self.root/'scripts/lab_stage_test.py'),command)
        self.assertIn('--store',command)
        self.assertNotIn('--observe-only',command)
        self.assertNotIn('--model-layout',command)  # 암묵 모델값이 profile 교시를 덮어쓰지 않는다.
        self.assertNotIn('--teaching',command)
        self.assertNotIn('--once',command)
        self.assertFalse(any('lab_entry.py' in value or 'run_lockerbot_lab.sh' in value or 'face' in value for value in command))
        self.assertFalse(self.calls())

    def test_test_profile_priority_and_explicit_profile_override(self):
        def chosen(extra=(), **env):
            result=self.shell(['--print-command',*extra],**env)
            self.assertEqual(result.returncode,0,result.stderr)
            command=shlex.split(result.stdout)
            return command[command.index('--config')+1]
        stage=self.root/'config/local/stage-observation.json';stage.parent.mkdir(parents=True)
        stage.write_text('{}')
        self.assertEqual(chosen(),str(stage))
        bundled=self.root/'config/lab/stage-observation-test.json';bundled.parent.mkdir(parents=True)
        bundled.write_text('{}')
        self.assertEqual(chosen(),str(bundled))
        self.assertEqual(chosen(LOCKERBOT_STAGE_CONFIG='/synthetic/stage.json'),'/synthetic/stage.json')
        test=self.root/'config/local/stage-observation-test.json';test.write_text('{}')
        self.assertEqual(chosen(),str(test))
        self.assertEqual(chosen(LOCKERBOT_STAGE_CONFIG='/synthetic/stage.json'),'/synthetic/stage.json')
        self.assertEqual(chosen(LOCKERBOT_STAGE_TEST_CONFIG='/synthetic/test.json'),'/synthetic/test.json')
        self.assertEqual(chosen(['--config','/explicit/test.json'],LOCKERBOT_STAGE_TEST_CONFIG='/synthetic/test.json'),'/explicit/test.json')

    def test_store_and_explicit_model_teaching_overrides_are_forwarded(self):
        result=self.shell(['--print-command','--store','--model-layout','--teaching','/synthetic teaching.json',
                           '--tray-grasp-method','reflection','--no-preview','--log-dir','/synthetic logs'])
        self.assertEqual(result.returncode,0,result.stderr)
        command=shlex.split(result.stdout)
        for flag in ('--store','--model-layout','--typed-input','--no-voice','--no-wall-push','--no-preview'):
            self.assertIn(flag,command)
        self.assertEqual(command[command.index('--teaching')+1],'/synthetic teaching.json')
        self.assertEqual(command[command.index('--tray-grasp-method')+1],'reflection')
        result=self.shell(['--check','--store','--no-model-layout'])
        self.assertEqual(result.returncode,0,result.stderr)
        args=self.calls()[0]['args']
        self.assertNotIn('--observation-only',args)
        self.assertIn('--no-model-layout',args)

    def test_shell_metacharacters_are_literal_values(self):
        marker=self.root/'must-not-exist'
        profile=str(self.root/('config $(touch '+str(marker)+') with spaces.json'))
        result=self.shell(['--print-command','--config',profile])
        self.assertEqual(result.returncode,0,result.stderr)
        command=shlex.split(result.stdout)
        self.assertEqual(command[command.index('--config')+1],profile)
        self.assertFalse(marker.exists())

    def test_invalid_options_never_start_interpreter(self):
        for args in (['--execute','--check'],['--observe-only','--store'],['--driver','restart'],
                     ['--domain-id','$(touch /tmp/forbidden)'],['--domain-id','233'],['--robot-host','999.1.2.3'],
                     ['--tray-grasp-method','unknown'],['--once'],['--card-weights','/forbidden']):
            with self.subTest(args=args):
                self.assertEqual(self.shell(args).returncode,2)
        self.assertFalse(self.calls())

    def test_explicit_import_and_live_checks_only_source_and_probe(self):
        for mode in ('--import-check','--live-check'):
            with self.subTest(mode=mode):
                self.audit.unlink(missing_ok=True)
                result=self.shell([mode])
                self.assertEqual(result.returncode,0,result.stderr)
                self.assertEqual(len(self.calls()),1)
                self.assertIn(mode,self.calls()[0]['args'])
                self.assertIn('--module-only',self.calls()[0]['args'])
                self.assertEqual(self.calls()[0]['domain'],'30')
                self.assertEqual(self.calls()[0]['kind'],'preflight')
                self.assertFalse(self.driver_trace.exists())

    def test_execute_reuses_ready_driver_and_executes_only_module_runner(self):
        result=self.shell(['--execute','--store'])
        self.assertEqual(result.returncode,0,result.stderr)
        calls=self.calls()
        self.assertEqual(len(calls),5)
        self.assertIn('--check',calls[0]['args'])
        self.assertIn('--import-check',calls[1]['args'])
        self.assertIn('--controller-only',calls[2]['args'])
        self.assertIn('--hardware-only',calls[3]['args'])
        self.assertEqual(calls[4]['kind'],'runner')
        self.assertIn('--execute',calls[4]['args']);self.assertIn('--store',calls[4]['args'])
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(self.docker_trace.exists())
        self.assertEqual(self.source_trace.read_text().splitlines(),['ros','dsr'])
        self.assertFalse(any('lab_stage_assets.py' in arg or 'lab_entry.py' in arg for call in calls for arg in call['args']))

    def test_reuse_failure_keeps_diagnostic_and_never_starts_driver_or_runner(self):
        result=self.shell(['--execute'],QUERY_FAIL_UNTIL='99')
        self.assertEqual(result.returncode,2)
        self.assertIn('SYNTHETIC_CONTROLLER_NOT_READY',result.stderr)
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(any(call['kind']=='runner' for call in self.calls()))

    def test_reuse_waits_for_running_container_after_initial_service_race(self):
        result=self.shell(['--execute'],QUERY_FAIL_UNTIL='1',MOCK_DOCKER_MODE='running')
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('기존 드라이버를 유지하며 준비를 기다립니다',result.stdout)
        probes=[call for call in self.calls() if '--controller-only' in call['args']]
        self.assertEqual(len(probes),2)
        self.assertEqual(self.calls()[-1]['kind'],'runner')
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(any(action in self.docker_trace.read_text().splitlines()
                             for action in ('run','start','stop','rm','restart')))

    def test_reuse_waits_for_existing_in_container_process_without_docker(self):
        result=self.shell(['--execute'],QUERY_FAIL_UNTIL='1',LOCKERBOT_CONTAINER='1',MOCK_PGREP_EXIT='0')
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(len([call for call in self.calls() if '--controller-only' in call['args']]),2)
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(self.docker_trace.exists())

    def test_reuse_stopped_container_fails_immediately_without_start_or_wait(self):
        result=self.shell(['--execute'],QUERY_FAIL_UNTIL='99',MOCK_DOCKER_MODE='stopped')
        self.assertEqual(result.returncode,2)
        self.assertIn('동명 중지 컨테이너',result.stderr)
        self.assertIn('SYNTHETIC_CONTROLLER_NOT_READY',result.stderr)
        self.assertEqual(len([call for call in self.calls() if '--controller-only' in call['args']]),1)
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(any(call['kind']=='runner' for call in self.calls()))

    def test_reuse_running_but_unready_driver_keeps_wait_bound_and_diagnostic(self):
        result=self.shell(['--execute','--driver-wait','1'],QUERY_FAIL_UNTIL='99',MOCK_DOCKER_MODE='running')
        self.assertEqual(result.returncode,2)
        self.assertIn('1초 상한',result.stderr)
        self.assertIn('SYNTHETIC_CONTROLLER_NOT_READY',result.stderr)
        self.assertFalse(self.driver_trace.exists())
        self.assertFalse(any(call['kind']=='runner' for call in self.calls()))

    def test_explicit_start_requires_actual_host_and_preserves_stopped_container(self):
        result=self.shell(['--execute','--driver','start'],QUERY_FAIL_UNTIL='99',LOCKERBOT_CONTAINER='1')
        self.assertEqual(result.returncode,2)
        self.assertIn('확인한 로봇 IP',result.stderr)
        self.assertFalse(self.driver_trace.exists())
        result=self.shell(['--execute','--driver','start','--robot-host','192.0.2.44'],
                          QUERY_FAIL_UNTIL='99',MOCK_DOCKER_MODE='stopped')
        self.assertEqual(result.returncode,2)
        self.assertIn('자동 삭제/교체하지',result.stderr)
        self.assertFalse(self.driver_trace.exists())

    def test_explicit_start_uses_existing_driver_script_without_restart_or_install(self):
        result=self.shell(['--execute','--driver','start','--robot-host','192.0.2.44'],
                          QUERY_FAIL_UNTIL='1',LOCKERBOT_CONTAINER='1')
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue(self.driver_trace.exists())
        self.assertIn('192.0.2.44',self.driver_trace.read_text())
        self.assertEqual(self.calls()[-1]['kind'],'runner')
        self.assertIn('--store',self.calls()[-1]['args'])

    def test_preflight_and_abi_failures_prevent_following_actions(self):
        result=self.shell(['--execute'],CHECK_EXIT='2')
        self.assertEqual(result.returncode,2)
        self.assertFalse(self.source_trace.exists())
        self.audit.unlink()
        result=self.shell(['--execute'],ABI_EXIT='2')
        self.assertEqual(result.returncode,2)
        self.assertEqual(len(self.calls()),2)
        self.assertFalse(self.driver_trace.exists())

    def test_failed_driver_start_preserves_driver_reason_and_does_not_execute_runner(self):
        result=self.shell(['--execute','--driver','start','--robot-host','192.0.2.44'],
                          QUERY_FAIL_UNTIL='99',LOCKERBOT_CONTAINER='1',DRIVER_EXIT='7')
        self.assertEqual(result.returncode,2)
        self.assertIn('MOCK_DRIVER_FAILURE',result.stderr)
        self.assertIn('자동 설치/재기동하지',result.stderr)
        self.assertFalse(any(call['kind']=='runner' for call in self.calls()))


if __name__=='__main__':
    unittest.main()
