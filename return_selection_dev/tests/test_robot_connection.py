"""Only recording fakes are used. No ROS client, launch or SDK connection occurs."""

from copy import deepcopy
from dataclasses import replace
import importlib.util
import json
import threading
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from _support import DEV_ROOT
import test_teaching as teaching_fixtures
from lockerbot_return_selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.robot_connection import (
    ConnectionPolicy, GuardedRobotConnection, Workspace, load_connection_policy, result_message,
)
from lockerbot_return_selection.teaching import load_teaching, camera_name


class RecordingBackend:
    base_frame="fixture_base"
    tcp_frame="fixture_tcp"

    def __init__(self):
        self.checked=[];self.executed=[]
        self.reject_validation=None;self.reject_execution=None;self.raise_execution=False

    def validate_step(self,step):
        self.checked.append(step)
        return OperationStatus(Code.POSE_INVALID if step.step_id==self.reject_validation else Code.OK,"fake path check")

    def execute_step(self,step):
        self.executed.append(step)
        if self.raise_execution:raise OSError("fake lost acknowledgement")
        return OperationStatus(Code.EXECUTION_FAILED if step.step_id==self.reject_execution else Code.OK,"fake final result")


class RobotConnectionTests(unittest.TestCase):
    def setUp(self):
        temporary=TemporaryDirectory(prefix="lockerbot-connection-test-")
        self.addCleanup(temporary.cleanup)
        self.path=Path(temporary.name)/"teaching.json"
        self.template=json.loads((DEV_ROOT/"robot_teaching.json").read_text())
        helper=teaching_fixtures.TeachingTests();helper.template=self.template
        self.filled=helper.filled()
        self.backend=RecordingBackend()
        self.policy=ConnectionPolicy(True,Workspace("fixture_base",(0.,0.,0.),(1.,1.,1.),True))
        self.teaching=self.load(self.filled)

    def load(self,data):
        self.path.write_text(json.dumps(data))
        return load_teaching(self.path)

    def goal(self,step="step-1",*,operation="MOVE_NAMED_POSE",named_pose=None,location="drawer:main:level:1"):
        return SimpleNamespace(session_id="session",task_id="task",step_id=step,operation=operation,
            named_pose=camera_name(location,45) if named_pose is None else named_pose,user_id="u1",
            target_location=location,timeout=SimpleNamespace(sec=10,nanosec=0))

    def connection(self,*,teaching=None,policy=None,backend=None,clock=None):
        options={} if clock is None else {"clock":clock}
        return GuardedRobotConnection(self.teaching if teaching is None else teaching,
            self.policy if policy is None else policy,backend=self.backend if backend is None else backend,**options)

    def test_empty_and_partially_taught_data_never_reaches_any_backend_method(self):
        partial=deepcopy(self.filled)
        partial["drawers"]["drawer:main:level:2"]["observation"]["60"]=None
        for data in (self.template,partial):
            backend=RecordingBackend();connection=self.connection(teaching=self.load(data),backend=backend)
            goals=[self.goal(),self.goal("step-2",named_pose=camera_name("drawer:main:level:2",60))]
            report=connection.execute(goals)
            self.assertTrue(report.blocked)
            self.assertFalse(report.started)
            self.assertEqual([],backend.checked)
            self.assertEqual([],backend.executed)

    def test_bad_coordinates_and_units_are_rejected_before_connection(self):
        cases=[("position",[None,0,0]),("position",[True,0,0]),("position",[float("nan"),0,0]),
               ("position",[float("inf"),0,0]),("position",[0,0]),("position",["0",0,0]),
               ("orientation",[0,0,0,0]),("orientation",[0,45,0,1])]
        for field,value in cases:
            data=deepcopy(self.filled);data["drawers"]["drawer:main:level:1"]["observation"]["45"][field]=value
            with self.subTest(field=field,value=value),self.assertRaises(ValueError):self.load(data)
        self.assertEqual([],self.backend.executed)

    def test_single_filled_camera_pose_in_partial_installation_cannot_move(self):
        data=deepcopy(self.template)
        data["base_frame"],data["tcp_frame"]="fixture_base","fixture_tcp"
        data["drawers"]["drawer:main:level:1"]["observation"]["45"] = self.filled["drawers"]["drawer:main:level:1"]["observation"]["45"]
        teaching=self.load(data)
        report=self.connection(teaching=teaching).execute([self.goal()])
        self.assertTrue(report.blocked)
        self.assertEqual([],self.backend.executed)
        with self.assertRaises(SelectionError):
            teaching.dispatch((camera_name("drawer:main:level:1",45),),
                lambda p:self.backend.executed.append(p),validate_pose=lambda p:OperationStatus(Code.OK,"fake"))
        self.assertEqual([],self.backend.executed)

    def test_numeric_but_out_of_workspace_coordinate_blocks_entire_batch(self):
        data=deepcopy(self.filled)
        data["drawers"]["drawer:main:level:2"]["observation"]["60"]["position"]=[9999,0,0]
        report=self.connection(teaching=self.load(data)).execute(
            [self.goal(),self.goal("step-2",named_pose=camera_name("drawer:main:level:2",60))])
        self.assertEqual(Code.POSE_INVALID,report.status.code)
        self.assertFalse(report.started)
        self.assertEqual([],self.backend.checked)
        self.assertEqual([],self.backend.executed)

    def test_default_connection_file_is_disabled_and_has_no_guessed_workspace(self):
        policy=load_connection_policy(DEV_ROOT/"robot_connection.json")
        self.assertFalse(policy.execution_enabled)
        self.assertIsNone(policy.workspace.minimum)
        self.assertFalse(policy.workspace.confirmed)
        report=self.connection(policy=policy).execute([self.goal()])
        self.assertTrue(report.blocked)
        self.assertEqual([],self.backend.executed)

    def test_disabled_connection_does_not_contact_backend_even_with_complete_coordinates(self):
        report=self.connection(policy=replace(self.policy,execution_enabled=False)).execute([self.goal()])
        self.assertTrue(report.blocked)
        self.assertEqual([],self.backend.checked)
        self.assertEqual([],self.backend.executed)

    def test_no_backend_is_not_treated_as_success(self):
        report=GuardedRobotConnection(self.teaching,self.policy).execute([self.goal()])
        self.assertTrue(report.blocked)
        self.assertFalse(report.status.success)

    def test_wrong_base_tcp_or_workspace_frame_is_rejected(self):
        for field in ("base_frame","tcp_frame"):
            backend=RecordingBackend();setattr(backend,field,"incorrect_frame")
            report=self.connection(backend=backend).execute([self.goal()])
            self.assertEqual(Code.POSE_INVALID,report.status.code)
            self.assertEqual([],backend.checked)
            self.assertEqual([],backend.executed)
        policy=replace(self.policy,workspace=replace(self.policy.workspace,frame_id="other_base"))
        self.assertEqual(Code.POSE_INVALID,self.connection(policy=policy).execute([self.goal()]).status.code)

    def test_incomplete_unconfirmed_and_malformed_workspace_are_rejected(self):
        for bounds in (replace(self.policy.workspace,minimum=None),replace(self.policy.workspace,confirmed=False),
                       replace(self.policy.workspace,minimum=()),replace(self.policy.workspace,maximum=(0,0,0))):
            report=self.connection(policy=replace(self.policy,workspace=bounds)).execute([self.goal()])
            self.assertTrue(report.blocked)
            self.assertEqual([],self.backend.executed)

    def test_second_path_validation_failure_prevents_first_motion(self):
        self.backend.reject_validation="step-2"
        report=self.connection().execute([self.goal(),self.goal("step-2")])
        self.assertEqual(Code.POSE_INVALID,report.status.code)
        self.assertEqual(2,len(self.backend.checked))
        self.assertEqual([],self.backend.executed)

    def test_missing_real_path_validator_is_not_replaced_with_success(self):
        class MissingValidator:
            base_frame="fixture_base";tcp_frame="fixture_tcp"
            def execute_step(inner,step):raise AssertionError("must not execute")
        report=self.connection(backend=MissingValidator()).execute([self.goal()])
        self.assertTrue(report.blocked)
        self.assertEqual(Code.STATE_UNKNOWN,report.status.code)

    def test_fully_valid_steps_only_reach_recording_fake_with_exact_taught_poses(self):
        report=self.connection().execute([self.goal(),self.goal("step-2",operation="OPEN_DRAWER")])
        self.assertTrue(report.status.success)
        self.assertTrue(report.started)
        self.assertEqual(2,len(self.backend.executed))
        camera,drawer=self.backend.executed
        self.assertEqual(self.teaching.camera_pose("drawer:main:level:1",45),camera.poses[0])
        self.assertEqual(self.teaching.drawer_poses("drawer:main:level:1",opening=True),drawer.poses)
        self.assertEqual(10,camera.timeout_seconds)

    def test_close_uses_open_to_closed_sequence(self):
        report=self.connection().execute([self.goal(operation="CLOSE_DRAWER")])
        self.assertTrue(report.status.success)
        self.assertEqual(self.teaching.drawer_poses("drawer:main:level:1",opening=False),self.backend.executed[0].poses)

    def test_replayed_step_id_does_not_execute_twice(self):
        connection=self.connection();goal=self.goal()
        self.assertTrue(connection.execute([goal]).status.success)
        replay=connection.execute([goal])
        self.assertTrue(replay.status.success)
        self.assertFalse(replay.started)
        self.assertTrue(replay.steps[0].replayed)
        self.assertEqual(1,len(self.backend.executed))

    def test_changed_content_under_same_step_id_is_rejected(self):
        connection=self.connection();connection.execute([self.goal()])
        report=connection.execute([self.goal(named_pose=camera_name("drawer:main:level:1",60))])
        self.assertEqual(Code.EVENT_CONFLICT,report.status.code)
        self.assertEqual(1,len(self.backend.executed))

    def test_driver_failure_stops_remaining_commands_and_latches_new_requests(self):
        self.backend.reject_execution="step-1"
        connection=self.connection()
        report=connection.execute([self.goal(),self.goal("step-2")])
        self.assertFalse(report.status.success)
        self.assertEqual(1,len(self.backend.executed))
        self.assertTrue(connection.execute([self.goal("step-3")]).blocked)
        self.assertEqual(1,len(self.backend.executed))

    def test_lost_acknowledgement_is_not_retried_even_with_same_id(self):
        self.backend.raise_execution=True
        connection=self.connection();goal=self.goal()
        self.assertEqual(Code.STATE_UNKNOWN,connection.execute([goal]).status.code)
        self.assertEqual(Code.STATE_UNKNOWN,connection.execute([goal]).status.code)
        self.assertEqual(1,len(self.backend.executed))

    def test_late_completion_does_not_continue_to_next_motion(self):
        readings=iter((0.,11.))
        report=self.connection(clock=lambda:next(readings)).execute([self.goal(),self.goal("step-2")])
        self.assertEqual(Code.TIMEOUT,report.status.code)
        self.assertEqual(1,len(self.backend.executed))

    def test_dynamic_item_operations_require_separate_executor_and_cannot_use_static_bridge(self):
        for operation in ("STORE_ITEM","RETURN_ITEM","TEMP_MOVE_ITEM","RESTORE_ITEM"):
            report=self.connection().execute([self.goal(operation=operation)])
            self.assertEqual(Code.INVALID_REQUEST,report.status.code)
        self.assertEqual([],self.backend.executed)

    def test_invalid_timeout_identity_and_duplicate_batch_ids_are_blocked(self):
        for field,value in (("session_id",""),("step_id",""),("timeout",SimpleNamespace(sec=0,nanosec=0)),
                            ("timeout",SimpleNamespace(sec=True,nanosec=0))):
            goal=self.goal();setattr(goal,field,value)
            self.assertTrue(self.connection().execute([goal]).blocked)
        self.assertTrue(self.connection().execute([self.goal(),self.goal()]).blocked)
        self.assertEqual([],self.backend.executed)

    def test_direct_teaching_dispatch_without_path_validation_is_blocked(self):
        calls=[]
        with self.assertRaises(SelectionError):
            self.teaching.dispatch((camera_name("drawer:main:level:1",45),),lambda p:calls.append(p))
        self.assertEqual([],calls)

    def test_direct_dispatch_validates_all_poses_before_any_motion(self):
        calls=[]
        def validate(pose):return OperationStatus(Code.POSE_INVALID if pose.name.endswith("60") else Code.OK,"fake")
        with self.assertRaises(SelectionError):
            self.teaching.dispatch((camera_name("drawer:main:level:1",45),camera_name("drawer:main:level:1",60)),
                                  lambda p:calls.append(p),validate_pose=validate)
        self.assertEqual([],calls)

    def test_concurrent_request_is_busy_without_duplicate_backend_call(self):
        entered,release=threading.Event(),threading.Event()
        backend=self.backend
        def wait_step(step):
            backend.executed.append(step);entered.set()
            if not release.wait(3):raise RuntimeError("test release timeout")
            return OperationStatus(Code.OK,"fake completion")
        backend.execute_step=wait_step
        connection=self.connection();reports=[]
        worker=threading.Thread(target=lambda:reports.append(connection.execute([self.goal()])))
        worker.start()
        try:
            self.assertTrue(entered.wait(2))
            blocked=connection.execute([self.goal()])
            self.assertEqual(Code.BUSY,blocked.status.code)
            self.assertFalse(blocked.started)
        finally:
            release.set();worker.join(4)
        self.assertFalse(worker.is_alive())
        self.assertTrue(reports[0].status.success)
        self.assertEqual(1,len(backend.executed))

    def test_connection_checker_is_offline_and_reports_default_blocking(self):
        process=subprocess.run([sys.executable,str(DEV_ROOT/"check_robot_connection.py")],cwd=self.path.parent,
                               capture_output=True,text=True,timeout=15)
        self.assertEqual(1,process.returncode,process.stderr)
        report=json.loads(process.stdout)
        self.assertFalse(report["connection_configuration_ready"])
        self.assertFalse(report["execution_enabled"])
        self.assertFalse(report["backend_connected"])
        self.assertFalse(report["motion_allowed"])
        self.assertFalse(report["robot_motion_executed"])

    def test_connection_checker_with_complete_fixtures_still_never_connects_robot(self):
        policy={"schema_version":1,"execution_enabled":True,"workspace":{"frame_id":"fixture_base",
                "position_unit":"m","min_position":[0,0,0],"max_position":[1,1,1],"confirmed":True}}
        policy_path=self.path.parent/"connection.json";policy_path.write_text(json.dumps(policy))
        process=subprocess.run([sys.executable,str(DEV_ROOT/"check_robot_connection.py"),"--teaching",str(self.path),
                                "--connection",str(policy_path)],cwd=self.path.parent,capture_output=True,text=True,timeout=15)
        self.assertEqual(0,process.returncode,process.stderr)
        report=json.loads(process.stdout)
        self.assertTrue(report["connection_configuration_ready"])
        self.assertFalse(report["backend_connected"])
        self.assertFalse(report["motion_allowed"])
        self.assertFalse(report["robot_motion_executed"])


HAS_ROS=importlib.util.find_spec("lockerbot_interfaces") is not None


@unittest.skipUnless(HAS_ROS,"ROS 타입 미설치")
class RosConnectionTests(unittest.TestCase):
    setUp=RobotConnectionTests.setUp
    load=RobotConnectionTests.load
    connection=RobotConnectionTests.connection

    def goal(self):
        from lockerbot_interfaces.action import ExecuteRobotStep
        goal=ExecuteRobotStep.Goal()
        goal.session_id,goal.task_id,goal.step_id="session","task","step"
        goal.operation="MOVE_NAMED_POSE"
        goal.named_pose=camera_name("drawer:main:level:1",45)
        goal.timeout.sec=10
        return goal

    def test_native_goal_and_result_serialization_only_uses_fake_backend(self):
        from lockerbot_interfaces.action import ExecuteRobotStep
        from rclpy.serialization import serialize_message,deserialize_message
        goal=deserialize_message(serialize_message(self.goal()),ExecuteRobotStep.Goal)
        result=self.connection().execute_goal(goal)
        result=deserialize_message(serialize_message(result),ExecuteRobotStep.Result)
        self.assertTrue(result.status.success)
        self.assertFalse(result.has_item_result)
        self.assertFalse(result.reached_pose_valid)
        self.assertEqual(1,len(self.backend.executed))

    def test_native_goal_with_missing_coordinates_is_blocked_before_fake_backend(self):
        result=self.connection(teaching=self.load(self.template)).execute_goal(self.goal())
        self.assertFalse(result.status.success)
        self.assertEqual(Code.STATE_UNKNOWN,result.status.code)
        self.assertFalse(result.has_item_result)
        self.assertEqual([],self.backend.executed)
