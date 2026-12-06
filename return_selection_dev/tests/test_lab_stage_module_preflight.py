"""별도 모듈 시험의 의존성 경계. 모든 자료는 합성이며 카메라·로봇·DB를 열지 않는다."""
from contextlib import redirect_stdout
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

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
import lab_entry as lab
import lab_stage_preflight as preflight
import lab_stage_import_check as imports


class ModulePreflightTests(unittest.TestCase):
    def fixture(self,folder,*,observation_only=True):
        folder=Path(folder)
        config={'candidates':[{'id':'synthetic-'+str(i),'rotation_base_xyz_deg':[0.,0.,0.],
            'translation_base_mm':[0.,0.,0.]} for i in range(8)],
            'adaptive':{'max_aim_shift_mm':1.,'max_rotation_deg':1.},
            'runtime':{'validation_mode':'native','frame_metadata_mode':'native_stationary'},
            'gripper_occlusion':{'opening_source':'lab_entry.RG2_IDLE_OPENING / 10','mounting_verified':False}}
        (folder/'config.json').write_text(json.dumps(config))
        (folder/'calibration.json').write_text(json.dumps({'T_flange_camera_mm':[[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]}))
        (folder/'poses.json').write_text(json.dumps({name:[0.]*6 for name in ('waiting','greeting','card_view')}))
        (folder/'item.pt').write_bytes(b'explicit synthetic file; never loaded')
        argv=['--module-only','--python',sys.executable,'--model-layout','--config',str(folder/'config.json'),'--teaching',str(folder/'missing-teaching.json'),
            '--poses',str(folder/'poses.json'),'--calibration',str(folder/'calibration.json'),
            '--item-weights',str(folder/'item.pt'),'--space-file',str(folder/'missing-floor.json'),
            '--card-weights',str(folder/'missing-card.pt'),'--face-models',str(folder/'missing-face'),
            '--card-holder-file',str(folder/'missing-holder.yaml')]
        if observation_only:argv.append('--observation-only')
        return preflight.parser().parse_args(argv)

    def collect_without_identity(self,args):
        requested=[]
        def spec(name):
            requested.append(name)
            if name in ('insightface','onnxruntime'):raise AssertionError('face dependency must not be inspected')
            return SimpleNamespace(origin='synthetic spec only')
        with patch.object(lab,'face_settings',side_effect=AssertionError('face policy must not run')), \
                patch('lab_stage_assets.inspect_assets',side_effect=AssertionError('identity asset cache must not be read')), \
                patch('sqlite3.connect',side_effect=AssertionError('DB forbidden')):
            report=preflight.collect(args,find_spec=spec)
        return report,requested

    def test_observation_only_needs_no_identity_assets_saved_drawer_or_teaching_file(self):
        with tempfile.TemporaryDirectory() as folder:
            args=self.fixture(folder)
            report,requested=self.collect_without_identity(args)
            self.assertEqual([],report['blocked'],report)
            self.assertEqual('module_observation_only',report['execution_scope'])
            self.assertFalse(report['hardware_or_db_opened'])
            checks={c['name']:c for c in report['checks']}
            self.assertEqual('excluded',checks['drawer_space']['state'])
            self.assertEqual('excluded',checks['entry_identity_assets']['state'])
            self.assertEqual('excluded',checks['database']['state'])
            self.assertEqual('source_pending',checks['teaching_poses']['state'])
            self.assertNotIn('card_weights',checks);self.assertNotIn('face_db',checks)
            self.assertNotIn('face_model_cache',checks);self.assertNotIn('card_holder_file',checks)
            self.assertEqual(set(imports.MODULE_ONLY_MODULES)|{'rclpy','dsr_msgs2','onrobot_rg_msgs'},set(requested))
            self.assertFalse((Path(folder)/'missing-teaching.json').exists())
            self.assertFalse((Path(folder)/'missing-floor.json').exists())

    def test_store_module_requires_drawer_field_but_still_excludes_identity(self):
        with tempfile.TemporaryDirectory() as folder:
            args=self.fixture(folder,observation_only=False)
            report,_=self.collect_without_identity(args)
            self.assertIn('drawer_space',report['blocked'])
            self.assertEqual('module_observation_storage',report['execution_scope'])
            checks={c['name']:c for c in report['checks']}
            self.assertEqual('excluded',checks['database']['state'])
            self.assertNotIn('card_weights',checks);self.assertNotIn('face_db',checks)
            args.space_file=Path(folder)/'floor.json'
            args.space_file.write_text(json.dumps({'floors':{'1':{},'2':{}}}))
            report,_=self.collect_without_identity(args)
            self.assertNotIn('drawer_space',report['blocked'])
            self.assertNotIn('drawer_floors',report['blocked'])

    def test_saved_teaching_mode_keeps_stage_pose_and_joint_requirements(self):
        with tempfile.TemporaryDirectory() as folder:
            args=self.fixture(folder);args.model_layout=False
            report,_=self.collect_without_identity(args)
            self.assertIn('teaching',report['blocked'])
            teaching={name:{'tcp':[0.]*6} for name in lab.TRAY_POINTS}
            args.teaching.write_text(json.dumps(teaching))
            report,_=self.collect_without_identity(args)
            self.assertIn('tray_scan_joints',report['blocked'])
            teaching['tray_scan']['joints']=[0.]*6
            args.teaching.write_text(json.dumps(teaching))
            report,_=self.collect_without_identity(args)
            self.assertNotIn('teaching_poses',report['blocked'])
            self.assertNotIn('tray_scan_joints',report['blocked'])

    def test_item_calibration_and_motion_settings_are_still_required(self):
        with tempfile.TemporaryDirectory() as folder:
            args=self.fixture(folder)
            args.item_weights.unlink()
            args.calibration.write_text(json.dumps({'T_flange_camera_mm':[[0.]*4]*4}))
            config=json.loads(args.config.read_text());config['candidates'][0]['translation_base_mm']=None
            args.config.write_text(json.dumps(config))
            report,_=self.collect_without_identity(args)
            for name in ('item_weights','calibration_matrix','candidate_settings'):
                self.assertIn(name,report['blocked'])

    def test_automatic_mode_defers_only_scene_derived_settings_and_keeps_explicit_guard(self):
        with tempfile.TemporaryDirectory() as folder:
            args=self.fixture(folder)
            config=json.loads(args.config.read_text())
            config['candidate_generation']={'mode':'from_baseline_rgbd'}
            config['candidates']=None
            config['adaptive']={'max_aim_shift_mm':None,'max_rotation_deg':None}
            args.config.write_text(json.dumps(config))
            report,_=self.collect_without_identity(args)
            self.assertEqual([],report['blocked'],report)
            self.assertEqual('runtime_pending',report['status'])
            self.assertEqual(['candidate_settings','adaptive_settings'],report['runtime_pending'])
            self.assertFalse(report['physical_motion_validated'])
            config['candidate_generation']['mode']='explicit'
            args.config.write_text(json.dumps(config))
            report,_=self.collect_without_identity(args)
            self.assertIn('candidate_settings',report['blocked'])
            self.assertIn('adaptive_settings',report['blocked'])
            config['candidate_generation']['mode']='from_baseline_rgbd';config['policy']={'candidate_count':0}
            config['adaptive']['max_rotation_deg']=-1.
            args.config.write_text(json.dumps(config))
            report,_=self.collect_without_identity(args)
            self.assertIn('candidate_settings',report['blocked'])
            self.assertIn('adaptive_settings',report['blocked'])

    def test_optional_test_profile_reuses_registered_teaching_but_explicit_values_win(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);profile=root/'config/local/stage-observation-test.json'
            profile.parent.mkdir(parents=True)
            registered=root/'registered-teaching.json'
            profile.write_text(json.dumps({'module_test':{'teaching_file':str(registered),'model_layout':False}}))
            with patch.object(preflight,'ROOT',root),patch.dict(os.environ,{'LOCKERBOT_STAGE_TEST_CONFIG':'','LOCKERBOT_STAGE_CONFIG':''}):
                args=preflight.parser().parse_args(['--module-only'])
                preflight.resolve_module_profile(args)
                self.assertEqual(profile,args.config)
                self.assertEqual(registered,args.teaching)
                self.assertFalse(args.model_layout)
                full=preflight.parser().parse_args([]);before=(full.config,full.teaching,full.model_layout)
                preflight.resolve_module_profile(full)
                self.assertEqual(before,(full.config,full.teaching,full.model_layout))
                explicit=preflight.parser().parse_args(['--module-only','--config',str(profile),
                    '--teaching',str(root/'explicit.json'),'--model-layout'])
                preflight.resolve_module_profile(explicit)
                self.assertEqual(root/'explicit.json',explicit.teaching)
                self.assertTrue(explicit.model_layout)
            self.assertFalse(registered.exists())  # profile 참조만 하며 교시/좌표를 생성하지 않는다.

    def test_explicit_teaching_without_explicit_model_uses_same_mode_as_runner(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);config=root/'profile.json'
            config.write_text(json.dumps({'module_test':{'model_layout':True}}))
            args=preflight.parser().parse_args(['--module-only','--config',str(config),'--teaching',str(root/'actual.json')])
            preflight.resolve_module_profile(args)
            self.assertFalse(args.model_layout)
            self.assertEqual(root/'actual.json',args.teaching)

    def test_module_config_environment_priority_is_separate_from_full_defaults(self):
        with patch.dict(os.environ,{'LOCKERBOT_STAGE_TEST_CONFIG':'/synthetic-test-config','LOCKERBOT_STAGE_CONFIG':'/synthetic-full-config'}):
            self.assertEqual(Path('/synthetic-test-config'),preflight.default_test_config())
            self.assertEqual(Path('/synthetic-full-config'),preflight.default_config())

    def test_default_full_entry_keeps_identity_dependencies_and_db_owner_description(self):
        args=preflight.parser().parse_args([]);requested=[]
        def spec(name):requested.append(name);return SimpleNamespace()
        with patch.object(lab,'face_settings',return_value={'db':Path('/synthetic missing face.npz'),'backend':'insightface'}):
            report=preflight.collect(args,find_spec=spec)
        checks={c['name']:c for c in report['checks']}
        self.assertIn('insightface',requested);self.assertIn('onnxruntime',requested)
        for name in ('card_holder_file','card_weights','face_db','face_model_cache'):
            self.assertIn(name,checks)
        self.assertEqual('unchecked',checks['database']['state'])
        self.assertEqual('full_entry',report['execution_scope'])

    def test_module_import_selection_and_ros_types_exclude_only_unused_dependencies(self):
        self.assertNotIn('insightface',imports.required_modules(module_only=True))
        self.assertNotIn('onnxruntime',imports.required_modules(module_only=True))
        self.assertIn('insightface',imports.required_modules())
        observed=imports._services(module_only=True,observation_only=True)
        stored=imports._services(module_only=True,observation_only=False)
        for name in ('Fkin','Ikin','MoveJoint','MoveStop','GetRobotState','GetCurrentTcp'):
            self.assertIn(name,observed)
        for name in ('SetCtrlBoxDigitalOutput','SetToolDigitalOutput','GetToolForce'):
            self.assertNotIn(name,observed);self.assertIn(name,stored)
        with patch('lab_stage_import_check.run_check',return_value={'ready':True,'checks':[]}) as call,redirect_stdout(io.StringIO()):
            self.assertEqual(0,preflight.main(['--module-only','--observation-only','--import-check']))
        call.assert_called_once_with(module_only=True,observation_only=True)
        with self.assertRaises(ValueError):imports.run_check(modules=('math',),include_ros=False,observation_only=True)

    def test_observation_only_without_module_scope_is_rejected_before_checks(self):
        with patch('lab_stage_preflight.collect',side_effect=AssertionError('must not inspect')),redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit) as result:
                preflight.main(['--observation-only'])
        self.assertEqual(2,result.exception.code)

    def test_module_tcp_selection_pending_is_distinct_from_read_failure_and_full_strict_mode(self):
        # 합성 읽기 응답만 사용한다. 선택/그리퍼 명령은 호출할 수 없다.
        request=type("SyntheticReadRequest",(),{})
        kinds=[SimpleNamespace(Request=request) for _ in range(3)]
        for module_only,success,info,ready,pending in ((True,True,"",True,True),
                (True,True,"other_tcp",True,True),(True,True,"grip",True,False),
                (True,False,"",False,None),(False,True,"other_tcp",False,None)):
            with self.subTest(module_only=module_only,success=success,info=info):
                clients=[Mock() for _ in range(3)]
                for client in clients:
                    client.wait_for_service.return_value=True
                    client.call_async.return_value.done.return_value=True
                clients[0].call_async.return_value.result.return_value=SimpleNamespace(success=True,robot_state=1)
                clients[1].call_async.return_value.result.return_value=SimpleNamespace(success=success,info=info)
                ros=Mock();ros.ok.return_value=True
                node=ros.create_node.return_value;node.create_client.side_effect=clients
                camera=Mock()
                args=SimpleNamespace(connect_timeout=3.,prefix="/synthetic/controller",controller_only=True,module_only=module_only)
                report=preflight.live_report(args,modules=(ros,*kinds,camera))
                self.assertEqual(ready,report['ready'],report)
                tcp=next(c for c in report['checks'] if c['name']=='active_tcp')
                if pending is not None:
                    self.assertEqual(pending,tcp['native_selection_pending'])
                    self.assertEqual(info,tcp['current_tcp'])
                else:self.assertNotIn('native_selection_pending',tcp)
                self.assertEqual('ok' if ready else 'connection_wait',tcp['state'])
                self.assertEqual(['/synthetic/controller/system/get_robot_state',
                    '/synthetic/controller/tcp/get_current_tcp','/onrobot/sendCommand'],
                    [call.args[1] for call in node.create_client.call_args_list])
                clients[2].call_async.assert_not_called()
                self.assertFalse(camera.mock_calls)
                self.assertFalse(report['motion_command_sent']);self.assertFalse(report['gripper_command_sent'])
                ros.init.assert_not_called();ros.shutdown.assert_not_called()

    def test_module_cli_static_check_never_loads_models_assets_sensor_or_database(self):
        code="""
import runpy,sys,sqlite3,types
import lab_entry as lab
import lab_stage_assets as assets
def forbidden(*a,**k):raise AssertionError('MODULE_ONLY_FORBIDDEN_INITIALIZATION')
lab.face_settings=forbidden
lab.configure_imports=forbidden
lab.open_robot=forbidden
assets.inspect_assets=forbidden
sqlite3.connect=forbidden
sys.modules['pyrealsense2']=types.SimpleNamespace(__spec__=None,context=forbidden,pipeline=forbidden)
sys.argv=['lab_stage_preflight','--module-only','--observation-only','--check','--json']
runpy.run_module('lab_stage_preflight',run_name='__main__')
"""
        p=subprocess.run([sys.executable,'-B','-c',code],cwd=ROOT,env={**os.environ,'PYTHONPATH':str(ROOT/'scripts'),'PYTHONDONTWRITEBYTECODE':'1'},capture_output=True,text=True,timeout=20)
        self.assertIn(p.returncode,(0,2),p.stderr)
        report=json.loads(p.stdout)
        self.assertEqual('module_observation_only',report['execution_scope'])
        self.assertFalse(report['hardware_or_db_opened'])
        self.assertNotIn('MODULE_ONLY_FORBIDDEN_INITIALIZATION',p.stderr)


if __name__=='__main__':unittest.main()
