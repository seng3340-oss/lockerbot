"""Missing/invalid teaching never reaches a driver. Filled data lives only in /tmp."""

from copy import deepcopy
from dataclasses import FrozenInstanceError
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from _support import DEV_ROOT
import test_drawer_search as drawer_fixtures
from lockerbot_return_selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.drawer_search import DrawerSearch
from lockerbot_return_selection.search_input import MockSearchInput
from lockerbot_return_selection.teaching import (
    TaughtCameraInput, camera_name, handle_name, load_teaching, station_name,
)


class TeachingTests(unittest.TestCase):
    def setUp(self):
        directory=TemporaryDirectory(prefix="lockerbot-teaching-tests-")
        self.addCleanup(directory.cleanup)
        self.path=Path(directory.name)/"teaching.json"
        self.template=json.loads((DEV_ROOT/"robot_teaching.json").read_text())

    def load(self,data=None):
        self.path.write_text(json.dumps(self.template if data is None else data))
        return load_teaching(self.path)

    def filled(self):
        data=deepcopy(self.template)
        data["base_frame"],data["tcp_frame"]="fixture_base","fixture_tcp"
        index=0
        # These are deliberately synthetic test coordinates, never saved to the template.
        for drawer in data["drawers"].values():
            for group in (drawer["handle"],drawer["observation"]):
                for key in group:
                    group[key]={"position":[.2+index*.01,.1,.4],"orientation":[0,0,0,1],"taught":True}
                    index+=1
        for group in data["stations"].values():
            for key in group:
                group[key]={"position":[.2+index*.01,.2,.3],"orientation":[0,0,0,1],"taught":True}
                index+=1
        return data

    def test_shipped_template_contains_no_live_coordinates(self):
        teaching=self.load()
        self.assertEqual(20,len(teaching.entries))
        self.assertEqual(22,len(teaching.missing()))
        self.assertIsNone(teaching.base_frame)
        self.assertIsNone(teaching.tcp_frame)
        self.assertTrue(all(e.position is None and e.orientation is None and not e.taught for e in teaching.entries))

    def test_empty_teaching_blocks_camera_callback(self):
        teaching=self.load()
        calls=[]
        bridge=TaughtCameraInput(teaching,MockSearchInput({}),lambda pose:calls.append(pose))
        result=bridge.select_view("drawer:main:level:1",45,now=None)
        self.assertEqual(Code.STATE_UNKNOWN,result.code)
        self.assertEqual([],calls)

    def test_batch_preflight_blocks_even_first_valid_pose_if_second_is_missing(self):
        data=self.filled()
        data["drawers"]["drawer:main:level:2"]["observation"]["60"]=None
        teaching=self.load(data);calls=[]
        with self.assertRaises(SelectionError):
            teaching.dispatch((camera_name("drawer:main:level:1",45),camera_name("drawer:main:level:2",60)),
                              lambda pose:calls.append(pose))
        self.assertEqual([],calls)

    def test_frames_and_confirmation_are_required_in_addition_to_numbers(self):
        for change in ("base_frame","tcp_frame","taught"):
            data=self.filled()
            if change=="taught":data["drawers"]["drawer:main:level:1"]["observation"]["45"]["taught"]=False
            else:data[change]=None
            teaching=self.load(data);calls=[]
            with self.subTest(change=change),self.assertRaises(SelectionError):
                teaching.dispatch((camera_name("drawer:main:level:1",45),),lambda pose:calls.append(pose))
            self.assertEqual([],calls)

    def test_partial_coordinate_is_not_completed_with_zero_or_identity(self):
        for field in ("position","orientation"):
            data=self.filled()
            data["drawers"]["drawer:main:level:1"]["observation"]["45"][field]=None
            teaching=self.load(data)
            with self.subTest(field=field),self.assertRaises(SelectionError):
                teaching.camera_pose("drawer:main:level:1",45)

    def test_filled_view_delivers_exact_base_tcp_and_pose_to_fake_driver(self):
        data=self.filled();teaching=self.load(data);calls=[]
        def fake_move(pose):calls.append(pose);return OperationStatus(Code.OK,"test fake only")
        bridge=TaughtCameraInput(teaching,MockSearchInput({}),fake_move,
                                validate_pose=lambda pose:OperationStatus(Code.OK,"test validation"))
        status=bridge.select_view("drawer:main:level:2",60,now=None)
        self.assertTrue(status.success)
        self.assertEqual(1,len(calls))
        pose=calls[0]
        self.assertEqual("camera_main_level_2_view_60",pose.name)
        self.assertEqual("fixture_base",pose.frame_id)
        self.assertEqual("fixture_tcp",pose.tcp_frame)
        self.assertEqual(tuple(data["drawers"]["drawer:main:level:2"]["observation"]["60"]["position"]),pose.position)
        with self.assertRaises(FrozenInstanceError):pose.frame_id="changed"

    def test_open_close_and_station_roles_resolve_without_inferred_offsets(self):
        teaching=self.load(self.filled())
        opened=teaching.drawer_poses("drawer:main:level:1",opening=True)
        closed=teaching.drawer_poses("drawer:main:level:1",opening=False)
        self.assertEqual(tuple(reversed(opened)),closed)
        self.assertEqual("handle_main_level_1_closed_approach",opened[0].name)
        self.assertEqual(["tray_1_approach","tray_1_place","tray_1_retreat"],
                         [p.name for p in teaching.station_poses("tray:1")])
        self.assertEqual(13,len(teaching.require_return_workflow(("drawer:main:level:1",),tray="tray:1",temporary="buffer:1")))

    def test_unknown_pose_or_unconfigured_location_never_falls_back_to_other_floor(self):
        teaching=self.load(self.filled());calls=[]
        for name in ("unknown",camera_name("drawer:other:level:2",45),station_name("tray:2","place")):
            with self.subTest(name=name),self.assertRaises(SelectionError):teaching.dispatch((name,),lambda p:calls.append(p))
        self.assertEqual([],calls)

    def test_driver_failure_stops_later_callbacks(self):
        teaching=self.load(self.filled());calls=[]
        def failed(pose):calls.append(pose);return OperationStatus(Code.EXECUTION_FAILED,"test failure")
        results=teaching.dispatch((camera_name("drawer:main:level:1",45),camera_name("drawer:main:level:1",60)),failed,
                                 validate_pose=lambda pose:OperationStatus(Code.OK,"test validation"))
        self.assertEqual(1,len(calls))
        self.assertFalse(results[0].success)

    def test_bad_numeric_values_and_non_unit_quaternion_are_rejected(self):
        invalid=[("position",[True,0,0]),("position",[1,2]),("position",["1",0,0]),
                 ("position",[float("inf"),0,0]),("position",[10**1000,0,0]),
                 ("orientation",[0,0,0,0]),("orientation",[45,0,0,1]),("orientation",[0,0,1])]
        for field,value in invalid:
            data=self.filled();data["drawers"]["drawer:main:level:1"]["observation"]["45"][field]=value
            with self.subTest(field=field,value=str(value)[:30]),self.assertRaises(ValueError):self.load(data)

    def test_units_mock_frames_and_mismatched_frames_are_rejected(self):
        for field,value in (("units",{"position":"mm","orientation":"degrees"}),
                            ("base_frame","mock_robot_base"),("tcp_frame","robot/sim_tcp"),
                            ("base_frame","/fixture_base"),("tcp_frame","fixture_base")):
            data=self.filled();data[field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):self.load(data)

    def test_invalid_schema_and_duplicate_json_keys_are_rejected(self):
        data=self.filled();data["unknown_key"]=True
        with self.assertRaises(ValueError):self.load(data)
        self.path.write_text('{"schema_version":1,"schema_version":1}')
        with self.assertRaises(ValueError):load_teaching(self.path)

    def test_both_floors_and_both_stations_are_required_in_template(self):
        for group,key in (("drawers","drawer:main:level:2"),("stations","buffer:1")):
            data=self.filled();del data[group][key]
            with self.subTest(group=group),self.assertRaises(ValueError):self.load(data)

    def test_cli_reports_missing_fields_from_another_directory_without_moving(self):
        result=subprocess.run([sys.executable,str(DEV_ROOT/"check_teaching.py")],cwd=self.path.parent,
                              capture_output=True,text=True,timeout=15)
        self.assertEqual(1,result.returncode,result.stderr)
        data=json.loads(result.stdout)
        self.assertFalse(data["teaching_complete"])
        self.assertFalse(data["robot_motion_executed"])
        self.assertFalse(data["driver_connected"])
        self.assertEqual(22,len(data["missing_fields"]))
        self.assertEqual(str(DEV_ROOT/"robot_teaching.json"),data["config_path"])

    def test_cli_filled_fixture_only_checks_and_does_not_dispatch(self):
        self.load(self.filled())
        result=subprocess.run([sys.executable,str(DEV_ROOT/"check_teaching.py"),"--config",str(self.path)],
                              cwd=self.path.parent,capture_output=True,text=True,timeout=15)
        self.assertEqual(0,result.returncode,result.stderr)
        data=json.loads(result.stdout)
        self.assertTrue(data["teaching_complete"])
        self.assertFalse(data["robot_motion_executed"])
        self.assertFalse(data["driver_connected"])

    def test_drawer_cli_cannot_start_when_teaching_is_required_but_missing(self):
        result=subprocess.run([sys.executable,str(DEV_ROOT/"drawer_demo.py"),"--teaching-config","robot_teaching.json"],
                              cwd=self.path.parent,capture_output=True,text=True,timeout=15)
        self.assertNotEqual(0,result.returncode)
        self.assertEqual("",result.stdout)
        self.assertIn("티칭 미완료",result.stderr)


class TeachingWorkflowTests(unittest.TestCase):
    setUp=drawer_fixtures.DrawerSearchTests.setUp
    plan=drawer_fixtures.DrawerSearchTests.plan
    search=drawer_fixtures.DrawerSearchTests.search

    def test_workflow_preflight_blocks_before_open_scan_or_driver_callback(self):
        teaching=load_teaching(DEV_ROOT/"robot_teaching.json")
        calls=[]
        class Perception:
            def scan(inner,*args,**kwargs):raise AssertionError("preflight must precede perception")
        bridge=TaughtCameraInput(teaching,Perception(),lambda pose:calls.append(pose))
        controller=DrawerSearch(self.executor,"u1",search_input=bridge)
        with self.assertRaises(SelectionError):controller.run(self.plan(),self.search(),now=self.now)
        self.assertEqual([],controller.steps)
        self.assertEqual([],calls)
        self.assertEqual({},self.executor.simulated_return_counts)
        self.assertEqual([],self.db.item_history("key"))

    def test_missing_station_blocks_before_any_drawer_step_even_with_valid_views(self):
        with TemporaryDirectory(prefix="lockerbot-teaching-partial-") as directory:
            helper=TeachingTests();helper.template=json.loads((DEV_ROOT/"robot_teaching.json").read_text())
            data=helper.filled();data["stations"]["buffer:1"]["place"]=None
            path=Path(directory)/"teaching.json";path.write_text(json.dumps(data))
            teaching=load_teaching(path)
            controller=DrawerSearch(self.executor,"u1",teaching=teaching)
            with self.assertRaises(SelectionError):controller.run(self.plan(),self.search(),now=self.now)
            self.assertEqual([],controller.steps)
            self.assertEqual({},self.executor.simulated_return_counts)

    def test_filled_teaching_keeps_demo_simulated_without_connecting_a_robot(self):
        with TemporaryDirectory(prefix="lockerbot-teaching-complete-") as directory:
            helper=TeachingTests();helper.template=json.loads((DEV_ROOT/"robot_teaching.json").read_text())
            path=Path(directory)/"teaching.json";path.write_text(json.dumps(helper.filled()))
            controller=DrawerSearch(self.executor,"u1",teaching=load_teaching(path))
            report=controller.run(self.plan(),self.search(),now=self.now)
            self.assertTrue(report.status.success)
            self.assertEqual({"key":1},self.executor.simulated_return_counts)

    def test_incomplete_other_floor_also_blocks_teaching_required_mode(self):
        with TemporaryDirectory(prefix="lockerbot-teaching-unused-floor-") as directory:
            helper=TeachingTests();helper.template=json.loads((DEV_ROOT/"robot_teaching.json").read_text())
            data=helper.filled();data["drawers"]["drawer:main:level:1"]["observation"]["60"]=None
            path=Path(directory)/"teaching.json";path.write_text(json.dumps(data))
            controller=DrawerSearch(self.executor,"u1",teaching=load_teaching(path))
            with self.assertRaises(SelectionError):controller.run(self.plan(),self.search(),now=self.now)
            self.assertEqual([],controller.steps)
            self.assertEqual({},self.executor.simulated_return_counts)
