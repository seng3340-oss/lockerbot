"""import guard의 실제 자식 실행 검증. 합성 모듈을 사용하며 장비·설치·네트워크 호출 없음."""
from pathlib import Path
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from lab_stage_import_check import run_check,_services


class ImportCheckTests(unittest.TestCase):
    def test_stdlib_import_in_isolated_child(self):
        report=run_check(modules=('math',),include_ros=False)
        self.assertTrue(report['ready'],report)
        self.assertEqual('guarded_imports_only',report['mode'])
        for name in ('robot_initialized','camera_opened','model_created','database_opened','network_opened'):
            self.assertFalse(report[name])

    def test_forbidden_apis_and_audit_events_cannot_reach_initializers(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);marker=root/'must-not-be-created'
            (root/'pyrealsense2.py').write_text('def context():\n open('+repr(str(marker))+',"w").write("BAD")\n')
            (root/'onnxruntime.py').write_text('class InferenceSession:\n def __init__(self,*a,**k):\n  open('+repr(str(marker))+',"w").write("BAD")\n')
            (root/'rclpy.py').write_text('def init(*a,**k):\n open('+repr(str(marker))+',"w").write("BAD")\n')
            probes=("import sqlite3\nsqlite3.connect("+repr(str(marker))+")\n",
                "import pyrealsense2\npyrealsense2.context()\n",
                "import onnxruntime\nclass Derived(onnxruntime.InferenceSession):pass\nDerived('synthetic-model')\n",
                "import rclpy\nrclpy.init()\n",
                "import sys\nsys.audit('socket.connect',object(),('synthetic-address',0))\n",
                "import sys\nsys.audit('subprocess.Popen','pip',['pip','install','synthetic'],None,None)\n")
            for index,source in enumerate(probes):
                module=f'synthetic_guard_probe_{index}'
                (root/(module+'.py')).write_text(source)
                with self.subTest(index=index),patch.dict(os.environ,{'PYTHONPATH':folder}):
                    report=run_check(modules=(module,),include_ros=False)
                    self.assertFalse(report['ready'],report)
                    self.assertIn('IMPORT_CHECK_FORBIDDEN',report['checks'][0]['error'])
                    self.assertFalse(marker.exists())

    def test_library_settings_are_temporary_and_parent_environment_unchanged(self):
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder)/'synthetic_settings_probe.py').write_text("import os\nfrom pathlib import Path\nassert os.environ['YOLO_OFFLINE']=='true'\nassert os.environ['NO_ALBUMENTATIONS_UPDATE']=='1'\n__version__=os.environ['YOLO_CONFIG_DIR']\np=Path(__version__);p.mkdir(parents=True,exist_ok=True);(p/'synthetic.json').write_text('{}')\n")
            old=os.environ.get('YOLO_CONFIG_DIR')
            with patch.dict(os.environ,{'PYTHONPATH':folder}):
                report=run_check(modules=('synthetic_settings_probe',),include_ros=False)
            self.assertTrue(report['ready'],report)
            temporary=Path(report['checks'][0]['version'])
            self.assertIn('lockerbot-import-check-',str(temporary))
            self.assertFalse(temporary.exists())
            self.assertEqual(old,os.environ.get('YOLO_CONFIG_DIR'))

    def test_ros_service_types_are_checked_without_init_or_request(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);marker=root/'ros-init-forbidden'
            for package in ('rclpy','dsr_msgs2','onrobot_rg_msgs'):
                path=root/package;path.mkdir();(path/'__init__.py').write_text('')
            (root/'rclpy/__init__.py').write_text('def init(*a,**k):\n open('+repr(str(marker))+',"w").write("BAD")\n')
            (root/'rclpy/type_support.py').write_text('def check_for_type_support(kind):\n assert isinstance(kind,type)\n')
            for package,names in (('dsr_msgs2',_services()),('onrobot_rg_msgs',['SetCommand'])):
                path=root/package/'srv';path.mkdir()
                (path/'__init__.py').write_text('\n'.join('class '+name+':\n def __init__(self):raise AssertionError("Request forbidden")' for name in names))
            for module_only,observation_only in ((False,False),(True,False),(True,True)):
                with self.subTest(module_only=module_only,observation_only=observation_only),patch.dict(os.environ,{'PYTHONPATH':folder}):
                    report=run_check(modules=('math',),include_ros=True,
                        module_only=module_only,observation_only=observation_only)
                    self.assertTrue(report['ready'],report)
                    self.assertFalse(marker.exists())
                    self.assertEqual(module_only,report['module_only'])
                    self.assertEqual(observation_only,report['observation_only'])
                    types=next(item for item in report['checks'] if item['module']=='dsr_msgs2.srv')
                    self.assertEqual(_services(module_only=module_only,observation_only=observation_only),types['service_classes'])


if __name__=='__main__':unittest.main()
