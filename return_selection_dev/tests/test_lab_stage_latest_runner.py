"""실물 시험기의 올바른 비전 연결과 무동작 진입점만 확인한다. 장비 초기화/DB 없음."""
import ast
import importlib
import inspect
import os
from pathlib import Path
import subprocess
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))


class LatestRunnerTests(unittest.TestCase):
    def test_runner_binds_tray_vision_that_accepts_no_card_loading(self):
        import lab_tray_test
        import lab_tray_vision
        tree=ast.parse(inspect.getsource(lab_tray_test.run))
        imports=[(node.module,alias.name) for node in ast.walk(tree) if isinstance(node,ast.ImportFrom)
                 for alias in node.names if (alias.asname or alias.name)=='LabVision']
        self.assertEqual([('lab_tray_vision','TrayVision')],imports)
        module,name=imports[0]
        constructor=getattr(importlib.import_module(module),name)
        self.assertIs(constructor,lab_tray_vision.TrayVision)
        # 실제 인스턴스·센서·모델은 만들지 않고 실제 호출 인자만 bind한다.
        inspect.signature(constructor).bind(None,None,ROOT/'not-loaded.pt',load_face=False,load_card=False)

    def test_no_card_loader_override_does_not_call_native_loader(self):
        from lab_tray_vision import TrayVision
        camera=object.__new__(TrayVision)
        camera._tray_load_card=False
        with patch('lab_entry_vision.LabVision._load_card_model',side_effect=AssertionError('model load forbidden')) as loader:
            self.assertIsNone(camera._load_card_model(ROOT/'not-loaded.pt'))
        loader.assert_not_called()

    def test_latest_preparation_width_is_read_from_native_source(self):
        from lab_tray_test import preparation_options
        def latest(robot,poses,*,opening):
            raise AssertionError('preparation must not run')
        # 완성본 상수 대신 합성 값을 주어 55 mm가 중복 하드코딩되지 않았음을 확인한다.
        self.assertEqual({'opening':'470'},preparation_options(latest,source=SimpleNamespace(RG2_IDLE_OPENING=470)))

    def test_legacy_preparation_keeps_original_call_without_idle_constant(self):
        from lab_tray_test import preparation_options
        def legacy(robot,poses):
            raise AssertionError('preparation must not run')
        self.assertEqual({},preparation_options(legacy,source=SimpleNamespace()))

    def test_incompatible_latest_preparation_fails_before_robot_access(self):
        import lab_tray_test
        # 순수 연결 모듈을 먼저 가져온 뒤 장비 드라이버 진입점만 가짜 모듈로 대체한다.
        import lab_tray_vision,lab_tray_flow,lab_tray_grasp,lab_tray_motion
        from unittest.mock import Mock
        def incompatible(robot,poses):
            raise AssertionError('preparation must not run')
        modules={
            'track_card':SimpleNamespace(load_calibration=Mock()),
            'track_card_v4':SimpleNamespace(stop_if_needed=Mock()),
            'track_card_v5':SimpleNamespace(load_views=Mock(),prepare_handover=incompatible),
        }
        with patch.dict(sys.modules,modules),patch.object(lab_tray_test.lab,'configure_imports'), \
                patch.object(lab_tray_test.lab,'RG2_IDLE_OPENING',470,create=True), \
                patch.object(lab_tray_test.lab,'open_robot',side_effect=AssertionError('device access')) as robot:
            with self.assertRaisesRegex(RuntimeError,'장비를 열지 않았습니다'):
                lab_tray_test.run(SimpleNamespace())
        robot.assert_not_called()

    def test_normal_store_wrapper_preserves_original_failure_list(self):
        from lab_tray_test import normal_store
        from unittest.mock import Mock
        motion=Mock();failed=['lip_balm'];detections=[object()]
        motion.store_items_planned.return_value=failed
        observation=SimpleNamespace(scan_error='',scan_detections=detections)
        record=Mock()
        result=normal_store(motion,None,None,None,{}, {},(2,),-10.,observation,record)
        self.assertIs(result,failed)
        self.assertIs(motion.store_items_planned.call_args.args[0],detections)
        record.assert_not_called()

    def test_import_default_and_help_do_not_open_devices_or_database(self):
        for module,mode,args,expected in (
            ('lab_tray_test','import',[],0),
            ('lab_tray_test','main',['--help'],0),
            ('lab_tray_test','main',['--drawer-io','controller'],2),
            ('lab_stage_scan','import',[],0),
            ('lab_stage_scan','main',['--help'],0),
            ('lab_stage_scan','main',[],0),
        ):
            with self.subTest(module=module,mode=mode,args=args):
                code="""
import importlib,runpy,sys,sqlite3
import lab_entry as lab
import lab_entry_vision as vision
def forbidden(*args,**kwargs):
    raise AssertionError('DEVICE_OR_DATABASE_ACCESS_FORBIDDEN')
lab.open_robot=forbidden
vision.LabVision.__init__=forbidden
sqlite3.connect=forbidden
module,mode,args=%r,%r,%r
if mode=='import':
    importlib.import_module(module)
else:
    sys.argv=[module,*args]
    runpy.run_module(module,run_name='__main__')
"""%(module,mode,args)
                env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','PYTHONPATH':str(ROOT/'scripts')}
                result=subprocess.run([sys.executable,'-B','-c',code],cwd=ROOT,env=env,
                                      capture_output=True,text=True,timeout=20)
                self.assertEqual(expected,result.returncode,result.stderr)
                self.assertNotIn('DEVICE_OR_DATABASE_ACCESS_FORBIDDEN',result.stderr)


if __name__=='__main__':
    unittest.main()
