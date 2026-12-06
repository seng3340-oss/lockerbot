"""현재 자세 읽기/후보 변환 Mock 시험. 실제 ROS·카메라·그리퍼·DB를 열지 않는다."""
from copy import deepcopy
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace, ModuleType
import unittest
from unittest.mock import Mock, patch
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import lab_stage_teach as teach
from lab_stage_observation.geometry import pose_matrix, rigid
from lab_stage_observation.config import baseline_from_teaching, build_candidates
from lab_stage_observation.types import Policy
from lab_model_layout import cabinet_positions, REFERENCE_UPPER_GRIP


class TeachTests(unittest.TestCase):
    def setUp(self):
        self.calibration = pose_matrix([23., -18., 41., 37., 12., -61.])
        self.flange_tcp = pose_matrix([2., 4., 250., 10., 1., -7.])
        self.teaching = cabinet_positions(REFERENCE_UPPER_GRIP)
        self.config = json.loads((ROOT / "config/lab/stage-observation.json").read_text())
        self.records = {key:self.record(key,i) for i,key in enumerate(("baseline",*teach.VIEW_IDS))}

    def robot(self, index=0):
        flange = [330.+index*11, -70.+index*8, 460.+index*3, 35.+index*2, 100.+index, -28.-index]
        matrix = pose_matrix(flange) @ self.flange_tcp
        from scipy.spatial.transform import Rotation
        tcp = [*matrix[:3,3], *Rotation.from_matrix(matrix[:3,:3]).as_euler("ZYZ", degrees=True)]
        def request(key, **fields):
            self.assertIn(key, {"state", "tcp_name", "joints", "view_fk"})
            return {"state":SimpleNamespace(robot_state=1), "tcp_name":SimpleNamespace(info="grip"),
                    "joints":SimpleNamespace(pos=[float(index+j) for j in range(6)]),
                    "view_fk":SimpleNamespace(conv_posx=[*REFERENCE_UPPER_GRIP,0.,180.,0.])}[key]
        return SimpleNamespace(request=Mock(side_effect=request), flange=Mock(return_value=flange),
                               tcp=Mock(return_value=(tcp,3)), close=Mock())

    def record(self, key, index):
        return teach.capture_snapshot(self.robot(index), key, self.calibration,
                                      calibration_source="synthetic full hand-eye", prefix="/mock", clock=lambda:100.)

    def test_capture_uses_full_rotated_handeye_and_tcp_without_issuing_commands(self):
        robot = self.robot()
        record = teach.capture_snapshot(robot,"baseline",self.calibration,calibration_source="synthetic",prefix="/mock")
        np.testing.assert_allclose(record["T_base_camera_mm"],pose_matrix(robot.flange.return_value)@self.calibration)
        np.testing.assert_allclose(record["T_flange_tcp_mm"],self.flange_tcp,atol=1e-10)
        self.assertEqual([c.args[0] for c in robot.request.call_args_list],["state","tcp_name","joints","state","tcp_name","view_fk"])
        self.assertFalse(record["physical_path_verified"])
        self.assertFalse(record["camera_created"])
        robot.close.assert_not_called()

    def test_capture_refuses_wrong_tcp_moving_flange_or_not_standby(self):
        for reason in ("tcp", "moving", "state"):
            robot=self.robot()
            if reason=="tcp":
                robot.request.side_effect=lambda key:SimpleNamespace(robot_state=1,info="other")
            elif reason=="state":
                robot.request.side_effect=lambda key:SimpleNamespace(robot_state=2,info="grip")
            else:
                initial=robot.flange.return_value
                robot.flange.side_effect=[initial,[initial[0]+1.,*initial[1:]]]
            with self.subTest(reason=reason),self.assertRaises(ValueError):
                teach.capture_snapshot(robot,"baseline",self.calibration,calibration_source="synthetic",prefix="/mock")

    def test_offline_inverse_matches_all_eight_taught_camera_transforms(self):
        teaching,config=teach.build_from_snapshots(self.teaching,self.config,self.records,self.calibration,source="synthetic records")
        self.assertNotIn("tray_scan",self.teaching)
        self.assertIsNone(self.config["candidates"][0]["translation_base_mm"])
        baseline=baseline_from_teaching(teaching,self.calibration,self.flange_tcp,None,source="synthetic")
        built=build_candidates(teaching,baseline,config["candidates"],Policy(),source="synthetic")
        for candidate in built:
            np.testing.assert_allclose(candidate.camera_pose,self.records[candidate.candidate_id]["T_base_camera_mm"],atol=1e-9)
            self.assertEqual(candidate.target_joints,tuple(self.records[candidate.candidate_id]["joints_deg"]))
        self.assertEqual(config["adaptive"]["max_rotation_deg"],0.)
        self.assertEqual(config["adaptive"]["max_aim_shift_mm"],0.)
        self.assertFalse(config["manual_teaching"]["physical_boundary_confirmed"])

    def test_caller_tray_scan_has_priority_over_captured_baseline(self):
        current=deepcopy(self.teaching)
        current["tray_scan"]={"tcp":[350.,-10.,340.,20.,90.,10.],"joints":[4.]*6,"user_key":"keep"}
        teaching,config=teach.build_from_snapshots(current,self.config,self.records,self.calibration,source="synthetic")
        self.assertEqual(teaching["tray_scan"],current["tray_scan"])
        baseline=baseline_from_teaching(teaching,self.calibration,self.flange_tcp,None,source="synthetic")
        built=build_candidates(teaching,baseline,config["candidates"],Policy(),source="synthetic")
        for candidate in built:
            np.testing.assert_allclose(candidate.camera_pose,self.records[candidate.candidate_id]["T_base_camera_mm"],atol=1e-9)
        self.assertEqual(config["manual_teaching"]["baseline_source"],"caller teaching tray_scan")

    def test_missing_or_inconsistent_records_never_get_model_or_trial_pose_fallback(self):
        for mutation in ("view", "baseline", "calibration", "transform", "tcp"):
            records=deepcopy(self.records)
            if mutation=="view": records.pop("view-3")
            if mutation=="baseline": records.pop("baseline")
            if mutation=="calibration": records["view-3"]["T_flange_camera_mm"][0][3]+=1.
            if mutation=="transform": records["view-3"]["T_base_camera_mm"][0][3]+=1.
            if mutation=="tcp": records["view-3"]["tcp_name"]="other"
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):
                teach.build_from_snapshots(self.teaching,self.config,records,self.calibration,source="synthetic")

    def test_explicit_adaptive_limits_and_original_teaching_are_preserved(self):
        cfg=deepcopy(self.config)
        cfg["adaptive"].update(max_aim_shift_mm=4.,max_rotation_deg=2.)
        new_teaching,new_cfg=teach.build_from_snapshots(self.teaching,cfg,self.records,self.calibration,source="synthetic")
        self.assertEqual(new_cfg["adaptive"],cfg["adaptive"])
        for key,value in self.teaching.items():self.assertEqual(new_teaching[key],value)

    def test_main_capture_closes_only_owned_reader_and_refuses_overwrite_before_connect(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory);cal=target/"cal.json"
            cal.write_text(json.dumps({"T_flange_camera_mm":self.calibration.tolist()}))
            robot=self.robot();factory=Mock(return_value=robot)
            args=["--capture-view","baseline","--snapshot-dir",str(target),"--calibration",str(cal)]
            with contextlib.redirect_stdout(io.StringIO()):self.assertEqual(teach.main(args,robot_factory=factory),0)
            robot.close.assert_called_once()
            with self.assertRaises(FileExistsError):teach.main(args,robot_factory=factory)
            factory.assert_called_once()
            data=json.loads((target/"baseline.json").read_text())
            self.assertEqual(data["tcp_name"],"grip")

    def test_offline_cli_writes_new_config_and_teaching_without_robot_factory(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory)
            for key,record in self.records.items():(target/(key+".json")).write_text(json.dumps(record))
            cal=target/"cal.json";cal.write_text(json.dumps({"T_flange_camera_mm":self.calibration.tolist()}))
            output_cfg,output_teach=target/"new-config.json",target/"new-teaching.json"
            factory=Mock(side_effect=AssertionError("offline must not open robot"))
            args=["--build-config","--model-layout","--snapshot-dir",str(target),"--calibration",str(cal),
                  "--output-config",str(output_cfg),"--output-teaching",str(output_teach)]
            with contextlib.redirect_stdout(io.StringIO()):self.assertEqual(teach.main(args,robot_factory=factory),0)
            self.assertEqual(len(json.loads(output_cfg.read_text())["candidates"]),8)
            self.assertEqual(json.loads(output_cfg.read_text())["module_test"]["teaching_file"],str(output_teach.resolve()))
            self.assertIs(json.loads(output_cfg.read_text())["module_test"]["model_layout"],False)
            self.assertIn("tray_scan",json.loads(output_teach.read_text()))
            with self.assertRaises(FileExistsError):teach.main(args,robot_factory=factory)
            factory.assert_not_called()

    def test_import_default_help_never_import_hardware_or_models(self):
        source="""import builtins,runpy,sys
original=builtins.__import__
def guarded(name,*a,**kw):
 if name.split('.')[0] in {'rclpy','dsr_msgs2','pyrealsense2','sqlite3','torch','ultralytics','cv2','numpy','scipy'}: raise AssertionError('forbidden '+name)
 return original(name,*a,**kw)
builtins.__import__=guarded
sys.argv=['lab_stage_teach.py']+sys.argv[1:]
runpy.run_path('scripts/lab_stage_teach.py',run_name='__main__')
"""
        for argv in ([],["--help"]):
            result=subprocess.run([sys.executable,"-B","-c",source,*argv],cwd=ROOT,text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn("capture-view",result.stdout)

    def test_reader_constructs_only_read_service_clients_with_no_motion_or_gripper_service(self):
        rclpy=ModuleType("rclpy");rclpy.init=Mock();rclpy.try_shutdown=Mock()
        node=SimpleNamespace(create_client=Mock(side_effect=lambda cls,path:SimpleNamespace(
            srv_name=path,wait_for_service=Mock(return_value=True))),destroy_node=Mock())
        rclpy.create_node=Mock(return_value=node)
        signals=ModuleType("rclpy.signals");signals.SignalHandlerOptions=SimpleNamespace(NO=0)
        dsr=ModuleType("dsr_msgs2");srv=ModuleType("dsr_msgs2.srv")
        for name in ("GetCurrentPosj","GetCurrentPosx","GetCurrentToolFlangePosx","GetCurrentTcp","GetRobotState","Fkin"):
            setattr(srv,name,type(name,(),{}))
        with patch.dict(sys.modules,{"rclpy":rclpy,"rclpy.signals":signals,"dsr_msgs2":dsr,"dsr_msgs2.srv":srv}):
            robot=teach.open_readonly_robot("/mock")
            self.assertEqual(set(robot.client),{"tcp","flange","joints","tcp_name","state","view_fk"})
            self.assertEqual(len(node.create_client.call_args_list),6)
            robot.close()
        node.destroy_node.assert_called_once();rclpy.try_shutdown.assert_called_once()

    def test_cli_existing_operating_area_and_tray_scan_override_model_request(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory)
            for key,record in self.records.items():(target/(key+".json")).write_text(json.dumps(record))
            cal=target/"cal.json";cal.write_text(json.dumps({"T_flange_camera_mm":self.calibration.tolist()}))
            original=deepcopy(self.teaching)
            original["tray_pick_axis"]["tcp"][0]=300.
            original["tray_scan"]={"tcp":[350.,-10.,340.,20.,90.,10.],"joints":[4.]*6}
            input_teaching=target/"input-teaching.json";input_teaching.write_text(json.dumps(original))
            out_cfg,out_teach=target/"cfg.json",target/"teaching.json"
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(teach.main(["--build-config","--model-layout","--snapshot-dir",str(target),
                    "--calibration",str(cal),"--teaching",str(input_teaching),"--output-config",str(out_cfg),
                    "--output-teaching",str(out_teach)],robot_factory=Mock(side_effect=AssertionError("offline"))),0)
            self.assertEqual(json.loads(out_teach.read_text()),original)


if __name__ == "__main__":
    unittest.main()
