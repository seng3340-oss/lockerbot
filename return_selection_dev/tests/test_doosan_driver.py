"""M0609/RG2 backend tests: only deterministic in-memory service doubles."""

from copy import deepcopy
from dataclasses import replace
import json
import math
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from _support import DEV_ROOT
import test_robot_connection as connection_fixtures
from lockerbot_return_selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.doosan_driver import (
    DoosanRG2Backend, GripperSample, doosan_posx, load_driver_settings,
    rotation_error_degrees, rotation_from_quaternion, rotation_from_zyz,
)
from lockerbot_return_selection.teaching import TaughtPose


class FakeClock:
    def __init__(self):self.value=1.
    def __call__(self):return self.value
    def sleep(self,value):self.value+=value


class FakeDriverServices:
    def __init__(self,settings,clock):
        self.settings,self.clock=settings,clock
        self.calls=[];self.actual=[0.]*6
        self.tcp=settings.tcp_name;self.state=1;self.motion=0
        self.busy=False;self.grip=False;self.joint=settings.open_joint_rad
        self.fail_key=None;self.raise_key=None;self.endpoint_confirmed=True
        self.stale=False;self.stale_after_command=False
        self.grip_never_detected=False;self.lose_grip_on_pull=False
        self.emergency_after_move=False;self.moves=0;self.commands=0

    def call(self,key,fields,timeout):
        assert timeout > 0
        self.calls.append((key,deepcopy(fields),timeout));self.clock.sleep(.001)
        if key==self.raise_key:raise TimeoutError("fake response lost")
        if key==self.fail_key:return SimpleNamespace(success=False)
        result={"success":True}
        if key=="get_current_tcp":result["info"]=self.tcp
        elif key=="get_robot_state":result["robot_state"]=self.state
        elif key=="check_motion":result["status"]=self.motion
        elif key=="get_current_pose":result["pos"]=self.actual
        elif key=="move_line":
            self.moves+=1
            if self.endpoint_confirmed:self.actual=list(fields["pos"])
            if self.lose_grip_on_pull and self.moves==3:self.grip=False
            if self.emergency_after_move:self.state=6
        elif key=="gripper_command":
            self.commands+=1
            if fields["command"]=="o":self.grip=False;self.joint=self.settings.open_joint_rad
            else:self.grip=not self.grip_never_detected;self.joint=.2
        elif key in ("get_tool_digital_input","get_ctrl_box_digital_input"):
            active=self.busy if fields["index"]==self.settings.busy_index else self.grip
            polarity=self.settings.busy_active_value if fields["index"]==self.settings.busy_index else self.settings.grip_active_value
            result["value"]=polarity if active else 1-polarity
        elif key=="move_stop":self.motion=0
        else:raise AssertionError(key)
        return SimpleNamespace(**result)

    def gripper_sample(self,since,timeout):
        self.clock.sleep(.001)
        received=since-1 if self.stale or (self.stale_after_command and self.commands) else self.clock()
        return GripperSample(self.joint,received)

    def mutations(self):return [c for c in self.calls if c[0] in ("move_line","gripper_command","move_stop")]


class DoosanDriverTests(unittest.TestCase):
    def setUp(self):
        fixture=connection_fixtures.RobotConnectionTests();fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        self.fixture=fixture;self.teaching=fixture.teaching;self.policy=fixture.policy
        self.clock=FakeClock()
        data=json.loads((DEV_ROOT/"doosan_driver.json").read_text())
        data["enabled"]=True
        data["frames"]={"base_frame":"fixture_base","tcp_frame":"fixture_tcp",
                        "controller_tcp_name":"fixture_tcp_preset","base_is_dr_base":True}
        data["motion"].update(linear_speed_mm_s=10,angular_speed_deg_s=10,linear_acc_mm_s2=20,angular_acc_deg_s2=20,
                               position_tolerance_m=.001,orientation_tolerance_deg=.5)
        data["gripper"].update(enabled=True,joint_name="fixture_joint",open_joint_rad=-.5,joint_tolerance_rad=.01,
                               close_command="300",force_limit_confirmed=True,busy_index=1,grip_index=2,feedback_source="tool", command_source="onrobot")
        self.data=data
        path=fixture.path.parent/"driver.json";path.write_text(json.dumps(data))
        self.settings=load_driver_settings(path)
        self.transport=FakeDriverServices(self.settings,self.clock)
        self.checked=[]
        def validator(step,commands):self.checked.append((step,commands));return OperationStatus(Code.OK,"fake path validation")
        self.validator=validator
        self.backend=self.make()

    def make(self,*,settings=None,transport=None,validator=None,policy=None):
        return DoosanRG2Backend(self.teaching,self.policy if policy is None else policy,
            self.settings if settings is None else settings,transport=self.transport if transport is None else transport,
            validate_path=self.validator if validator is None else validator,clock=self.clock,sleep=self.clock.sleep)

    def step(self,operation="MOVE_NAMED_POSE",*,step_id="step-1",timeout=10.):
        goal=self.fixture.goal(step=step_id,operation=operation)
        return replace(self.fixture.connection().prepare(goal),timeout_seconds=timeout)

    def test_disabled_settings_make_zero_service_calls(self):
        backend=self.make(settings=load_driver_settings(DEV_ROOT/"doosan_driver.json"))
        self.assertFalse(backend.execute_step(self.step()).success)
        self.assertEqual([],self.transport.calls)

    def test_disabled_outer_policy_cannot_be_bypassed_by_direct_backend_call(self):
        backend=self.make(policy=replace(self.policy,execution_enabled=False))
        self.assertFalse(backend.execute_step(self.step()).success)
        self.assertEqual([],self.transport.calls)

    def test_missing_path_validator_blocks_before_status_queries_or_motion(self):
        backend=DoosanRG2Backend(self.teaching,self.policy,self.settings,transport=self.transport)
        self.assertFalse(backend.execute_step(self.step()).success)
        self.assertEqual([],self.transport.calls)

    def test_missing_motion_or_tcp_settings_block_all_services(self):
        for settings in (replace(self.settings,tcp_name=None),replace(self.settings,base_is_dr_base=False),
                         replace(self.settings,velocity=(None,None)),replace(self.settings,position_tolerance_m=None)):
            with self.subTest(settings=settings):
                self.assertFalse(self.make(settings=settings).execute_step(self.step()).success)
                self.assertEqual([],self.transport.calls)

    def test_move_request_uses_mm_zyz_absolute_base_and_unblended_async_ack(self):
        step=self.step();status=self.backend.execute_step(step)
        self.assertTrue(status.success,status.message)
        moves=[c for c in self.transport.calls if c[0]=="move_line"]
        self.assertEqual(1,len(moves))
        fields=moves[0][1]
        self.assertEqual(list(doosan_posx(step.poses[0])),fields["pos"])
        self.assertEqual([10.,10.],fields["vel"])
        self.assertEqual([20.,20.],fields["acc"])
        self.assertEqual((0,0,0.,1),(fields["ref"],fields["mode"],fields["radius"],fields["sync_type"]))
        self.assertTrue(any(c[0]=="get_current_pose" for c in self.transport.calls))

    def test_motion_acknowledgement_without_arrival_times_out_and_requests_stop(self):
        self.transport.endpoint_confirmed=False
        status=self.backend.execute_step(self.step(timeout=.12))
        self.assertEqual(Code.TIMEOUT,status.code)
        self.assertEqual(1,self.transport.moves)
        self.assertEqual("move_stop",self.transport.mutations()[-1][0])

    def test_actual_active_tcp_mismatch_prevents_motion(self):
        self.transport.tcp="wrong_preset"
        status=self.backend.execute_step(self.step())
        self.assertEqual(Code.POSE_INVALID,status.code)
        self.assertEqual([],self.transport.mutations())

    def test_not_ready_robot_or_active_motion_prevents_motion(self):
        for state,motion in ((6,0),(2,2),(15,0)):
            self.transport.state,self.transport.motion=state,motion
            status=self.backend.execute_step(self.step())
            self.assertFalse(status.success)
            self.assertEqual([],self.transport.mutations())

    def test_emergency_state_during_motion_stops_without_followup(self):
        self.transport.emergency_after_move=True
        status=self.backend.execute_step(self.step())
        self.assertEqual(Code.STATE_UNKNOWN,status.code)
        self.assertEqual(["move_line","move_stop"],[c[0] for c in self.transport.mutations()])

    def test_open_drawer_runs_four_moves_and_verified_gripper_sequence(self):
        status=self.backend.execute_step(self.step("OPEN_DRAWER"))
        self.assertTrue(status.success,status.message)
        commands=[c[1]["command"] for c in self.transport.calls if c[0]=="gripper_command"]
        self.assertEqual(["o","300","o"],commands)
        moves=[c[1]["pos"] for c in self.transport.calls if c[0]=="move_line"]
        self.assertEqual([list(doosan_posx(p)) for p in self.teaching.drawer_poses("drawer:main:level:1",opening=True)],moves)

    def test_close_drawer_uses_reverse_taught_sequence(self):
        status=self.backend.execute_step(self.step("CLOSE_DRAWER"))
        self.assertTrue(status.success,status.message)
        moves=[c[1]["pos"] for c in self.transport.calls if c[0]=="move_line"]
        self.assertEqual([list(doosan_posx(p)) for p in self.teaching.drawer_poses("drawer:main:level:1",opening=False)],moves)

    def test_gripper_requires_feedback_and_force_confirmation_before_any_motion(self):
        for settings in (replace(self.settings,force_limit_confirmed=False),replace(self.settings,busy_index=None),
                         replace(self.settings,gripper_enabled=False),replace(self.settings,open_joint_rad=None)):
            with self.subTest(settings=settings):
                self.assertFalse(self.make(settings=settings).execute_step(self.step("OPEN_DRAWER")).success)
                self.assertEqual([],self.transport.calls)

    def test_existing_held_object_is_not_automatically_released(self):
        self.transport.grip=True
        status=self.backend.execute_step(self.step("OPEN_DRAWER"))
        self.assertFalse(status.success)
        self.assertEqual([],self.transport.mutations())

    def test_stale_gripper_feedback_blocks_before_any_command(self):
        self.transport.stale=True
        self.assertFalse(self.backend.execute_step(self.step("OPEN_DRAWER")).success)
        self.assertEqual([],self.transport.mutations())

    def test_gripper_service_ack_without_grip_detection_never_pulls_drawer(self):
        self.transport.grip_never_detected=True
        status=self.backend.execute_step(self.step("OPEN_DRAWER",timeout=.2))
        self.assertEqual(Code.TIMEOUT,status.code)
        self.assertEqual(2,self.transport.moves)
        self.assertEqual(["o","300"],[c[1]["command"] for c in self.transport.calls if c[0]=="gripper_command"])

    def test_grip_loss_during_pull_stops_without_automatic_release(self):
        self.transport.lose_grip_on_pull=True
        status=self.backend.execute_step(self.step("OPEN_DRAWER"))
        self.assertEqual(Code.STATE_UNKNOWN,status.code)
        self.assertEqual(3,self.transport.moves)
        self.assertEqual(["o","300"],[c[1]["command"] for c in self.transport.calls if c[0]=="gripper_command"])
        self.assertEqual("move_stop",self.transport.mutations()[-1][0])

    def test_lost_move_response_stops_latches_and_does_not_reissue(self):
        self.transport.raise_key="move_line"
        step=self.step();status=self.backend.execute_step(step)
        self.assertEqual(Code.TIMEOUT,status.code)
        before=list(self.transport.calls)
        self.assertEqual(status,self.backend.execute_step(step))
        self.assertFalse(self.backend.execute_step(self.step(step_id="new-step")).success)
        self.assertEqual(before,self.transport.calls)

    def test_successful_step_id_is_not_executed_twice(self):
        step=self.step();self.assertTrue(self.backend.execute_step(step).success)
        before=list(self.transport.calls)
        self.assertTrue(self.backend.execute_step(step).success)
        self.assertEqual(before,self.transport.calls)
        changed=replace(step,timeout_seconds=9.)
        self.assertEqual(Code.EVENT_CONFLICT,self.backend.execute_step(changed).code)

    def test_forged_pose_or_non_static_operation_is_rejected_before_services(self):
        step=self.step()
        self.assertFalse(self.backend.execute_step(replace(step,poses=(replace(step.poses[0],position=(.9,.9,.9)),))).success)
        self.assertFalse(self.backend.execute_step(replace(step,operation="STORE_ITEM")).success)
        self.assertEqual([],self.transport.calls)

    def test_configuration_rejects_bad_parameters_and_unsupported_gripper_commands(self):
        variants=[]
        for key,value in (("close_command","restart"),("close_command","-1"),("close_command","1101"),("busy_index",0),
                          ("grip_index",1),("force_limit_confirmed",1)):
            data=deepcopy(self.data);data["gripper"][key]=value;variants.append(data)
        data=deepcopy(self.data);data["motion"]["linear_speed_mm_s"]=0;variants.append(data)
        data=deepcopy(self.data);data["namespace"]="/123";variants.append(data)
        for data in variants:
            path=self.fixture.path.parent/"bad.json";path.write_text(json.dumps(data))
            with self.subTest(data=data),self.assertRaises(ValueError):load_driver_settings(path)

    def test_invalid_step_timeout_is_blocked_before_any_service(self):
        for timeout in (0.,float("nan"),float("inf"),True):
            with self.subTest(timeout=timeout):
                self.assertFalse(self.backend.execute_step(self.step(timeout=timeout)).success)
        self.assertEqual([],self.transport.calls)

    def test_offline_checker_defaults_do_not_create_clients_or_connect_hardware(self):
        result=subprocess.run([sys.executable,str(DEV_ROOT/"check_doosan_driver.py")],cwd=self.fixture.path.parent,
                              capture_output=True,text=True,timeout=15)
        self.assertEqual(1,result.returncode,result.stderr)
        output=json.loads(result.stdout)
        self.assertFalse(output["driver_settings_ready"])
        self.assertFalse(output["driver_enabled"])
        self.assertFalse(output["real_robot_connected"])
        self.assertEqual(0,output["service_clients_created"])
        self.assertFalse(output["robot_motion_executed"])

    def test_complete_fixture_checker_is_still_offline(self):
        policy={"schema_version":1,"execution_enabled":True,"workspace":{"frame_id":"fixture_base",
                "position_unit":"m","min_position":[0,0,0],"max_position":[1,1,1],"confirmed":True}}
        policy_path=self.fixture.path.parent/"policy.json";policy_path.write_text(json.dumps(policy))
        result=subprocess.run([sys.executable,str(DEV_ROOT/"check_doosan_driver.py"),"--teaching",str(self.fixture.path),
            "--connection",str(policy_path),"--driver",str(self.fixture.path.parent/"driver.json")],
            cwd=self.fixture.path.parent,capture_output=True,text=True,timeout=15)
        self.assertEqual(0,result.returncode,result.stderr)
        output=json.loads(result.stdout)
        self.assertTrue(output["driver_settings_ready"])
        self.assertFalse(output["real_robot_connected"])
        self.assertEqual(0,output["service_clients_created"])



class PoseConversionTests(unittest.TestCase):
    def test_known_axis_rotations_and_units(self):
        root=math.sqrt(.5)
        for quaternion,expected in (((0,0,0,1),(0,0,0)),((0,0,root,root),(90,0,0)),
                                    ((0,.5,0,math.sqrt(.75)),(0,60,0)),((0,1,0,0),(0,180,0))):
            pose=TaughtPose("fixture","base","tcp",(.1,-.2,.3),quaternion)
            result=doosan_posx(pose)
            self.assertEqual((100.,-200.,300.),result[:3])
            for actual,value in zip(result[3:],expected):self.assertAlmostEqual(value,actual,places=6)

    def test_general_and_singular_rotations_preserve_orientation_and_quaternion_sign(self):
        for q in ((.5,.5,.5,.5),(math.sqrt(.5),0,0,math.sqrt(.5)),(0,1,0,0),(.2,.3,.4,math.sqrt(.71))):
            pose=TaughtPose("fixture","base","tcp",(.1,.2,.3),q)
            converted=doosan_posx(pose)
            error=rotation_error_degrees(rotation_from_quaternion(q),rotation_from_zyz(converted[3:]))
            self.assertLess(error,1e-5)
            flipped=doosan_posx(replace(pose,orientation=tuple(-v for v in q)))
            for a,b in zip(converted,flipped):self.assertAlmostEqual(a,b,places=7)

    def test_invalid_quaternions_are_not_silently_repaired(self):
        for q in ((0,0,0,0),(0,0,0,2),(0,0,True,0)):
            with self.subTest(q=q),self.assertRaises(ValueError):
                doosan_posx(TaughtPose("fixture","base","tcp",(.1,.2,.3),q))
        with self.assertRaises(ValueError):
            doosan_posx(TaughtPose("fixture","base","tcp",(1e308,0,0),(0,0,0,1)))
