"""Client construction and wire format tested with FakeNode only; no rclpy.init."""

from dataclasses import replace
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import time
import unittest

import yaml

import test_doosan_driver as fixtures
from lockerbot_return_selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.exception_manager import load_policy
from lockerbot_return_selection.motion_monitor import load_motion_policy
from lockerbot_return_selection.safety_stop import MotionBlocked, StopSettings
from lockerbot_return_selection.ros_driver_transport import (
    DIGITAL_OUTPUT_SUFFIXES,
    SERVICE_SUFFIXES,
    TOOL_FORCE_SUFFIX,
    connect_doosan_backend,
    driver_service_types,
)


REQUEST_FIELDS={
    "get_current_tcp":(),"get_robot_state":(),"check_motion":(),"get_current_pose":("space_type",),
    "move_line":("pos","vel","acc","time","radius","ref","mode","blend_type","sync_type"),
    "move_stop":("stop_mode",),"get_tool_digital_input":("index",),"get_ctrl_box_digital_input":("index",),
    "gripper_command":("command",), "get_tool_force": ("ref",),
    "get_ctrl_box_digital_output":("index",),"set_ctrl_box_digital_output":("index","value"),
}


def fake_types():
    result={}
    for key,fields in REQUEST_FIELDS.items():
        def make_request(names):
            class Request:
                def __init__(self):
                    for name in names:setattr(self,name,None)
                def get_fields_and_field_types(self):return {name:"fixture" for name in names}
            return Request
        result[key]=SimpleNamespace(Request=make_request(fields))
    return result


class FakeFuture:
    def __init__(self,result,pending=False):self.value=result;self.pending=pending;self.cancelled=False
    def add_done_callback(self,callback):
        if not self.pending:callback(self)
    def result(self):return self.value
    def cancel(self):self.cancelled=True


class FakeNode:
    def __init__(self,driver,settings,*,native=False):
        self.driver,self.settings,self.native=driver,settings,native
        self.clients=[];self.requests=[];self.destroyed=[];self.subscription=None
        self.pending_key=None;self.unavailable_key=None;self.future=None
        self.force = [0.] * 6

    def create_client(self,service_type,name,**kwargs):
        node=self
        by_name = {
            self.settings.namespace + "/" + suffix: key
            for key, suffix in {
                **SERVICE_SUFFIXES,
                **DIGITAL_OUTPUT_SUFFIXES,
                "get_tool_force": TOOL_FORCE_SUFFIX,
            }.items()
        }
        by_name[self.settings.gripper_service]="gripper_command"
        key=by_name[name]
        class Client:
            def wait_for_service(inner,timeout_sec):return key!=node.unavailable_key
            def call_async(inner,request):
                if node.native:
                    from rclpy.serialization import serialize_message,deserialize_message
                    request=deserialize_message(serialize_message(request),type(request))
                node.requests.append((key,request))
                fields={field:getattr(request,field) for field in request.get_fields_and_field_types()}
                response = (SimpleNamespace(success=True, tool_force=node.force) if key == 'get_tool_force'
                            else node.driver.call(key, fields, 1.))
                if node.native:
                    typed=service_type.Response()
                    for field,value in vars(response).items():setattr(typed,field,value)
                    response=typed
                future=FakeFuture(response,key==node.pending_key)
                node.future=future
                return future
        client=Client();self.clients.append((name,client));return client

    def create_subscription(self,message_type,topic,callback,*args,**kwargs):
        self.subscription=(topic,callback);return self.subscription
    def destroy_subscription(self,subscription):self.destroyed.append(subscription)
    def destroy_client(self,client):self.destroyed.append(client)


class RosDriverTransportTests(unittest.TestCase):
    def setUp(self):
        helper=fixtures.DoosanDriverTests();helper.setUp();self.addCleanup(helper.doCleanups)
        self.helper=helper
        self.teaching,self.policy,self.settings=helper.teaching,helper.policy,helper.settings
        self.node=FakeNode(helper.transport,self.settings)

    def connect(self,**changes):
        args=dict(validate_path=self.helper.validator,allow_real_robot=True,service_types=fake_types(),
                  callback_group=object(),joint_type=SimpleNamespace)
        args.update(changes)
        backend=connect_doosan_backend(self.node,self.teaching,self.policy,self.settings,**args)
        self.addCleanup(backend.transport.close)
        return backend

    def test_factory_default_disallows_even_client_creation(self):
        with self.assertRaises(SelectionError):
            connect_doosan_backend(self.node,self.teaching,self.policy,self.settings,validate_path=self.helper.validator)
        self.assertEqual([],self.node.clients)
        self.assertIsNone(self.node.subscription)

    def test_disabled_settings_policy_or_missing_teaching_block_before_client_creation(self):
        for settings,policy,teaching in ((replace(self.settings,enabled=False),self.policy,self.teaching),
            (self.settings,replace(self.policy,execution_enabled=False),self.teaching),
            (self.settings,self.policy,replace(self.teaching,base_frame=None))):
            with self.subTest(settings=settings),self.assertRaises(SelectionError):
                connect_doosan_backend(self.node,teaching,policy,settings,allow_real_robot=True,
                    validate_path=self.helper.validator,service_types=fake_types(),callback_group=object())
        self.assertEqual([],self.node.clients)

    def test_missing_path_validator_or_service_type_never_partially_connects(self):
        with self.assertRaises(SelectionError):self.connect(validate_path=None)
        types=fake_types();del types["move_stop"]
        with self.assertRaises(ValueError):self.connect(service_types=types)
        self.assertEqual([],self.node.clients)

    def test_explicit_factory_only_builds_fake_clients_without_sending_commands(self):
        backend=self.connect()
        self.assertEqual(9,len(self.node.clients))
        self.assertEqual([],self.node.requests)
        self.assertEqual(self.settings.gripper_topic,self.node.subscription[0])
        backend.transport.close()
        self.assertEqual(10,len(self.node.destroyed))

    def test_request_fields_service_namespace_and_completion_forward_correctly(self):
        backend=self.connect()
        status=backend.execute_step(self.helper.step())
        self.assertTrue(status.success,status.message)
        self.assertEqual([self.settings.namespace+"/"+suffix for suffix in SERVICE_SUFFIXES.values()]+[self.settings.gripper_service],
                         [name for name,_ in self.node.clients])
        request=next(r for key,r in self.node.requests if key=="move_line")
        self.assertEqual(1,request.sync_type)
        self.assertEqual(0,request.ref)
        self.assertEqual([10.,10.],request.vel)

    def test_unavailable_service_does_not_send_that_request(self):
        backend=self.connect();self.node.unavailable_key="get_current_tcp"
        status=backend.validate_step(self.helper.step())
        self.assertFalse(status.success)
        self.assertEqual([],self.node.requests)

    def test_lost_future_ack_is_not_retried_and_stop_request_is_sent_to_fake(self):
        self.settings=replace(self.settings,service_timeout_seconds=.005)
        self.node.settings=self.settings
        self.node.pending_key="move_line"
        backend=self.connect()
        status=backend.execute_step(self.helper.step())
        self.assertEqual(Code.TIMEOUT,status.code)
        keys=[key for key,_ in self.node.requests]
        self.assertEqual(1,keys.count("move_line"))
        self.assertEqual(1,keys.count("move_stop"))
        before=len(keys);backend.execute_step(self.helper.step())
        self.assertEqual(before,len(self.node.requests))

    def test_unknown_fields_are_rejected_before_any_service_request(self):
        backend=self.connect()
        with self.assertRaises(ValueError):backend.transport.call("move_line",{"unknown":1},.01)
        self.assertEqual([],self.node.requests)

    def test_shared_safety_stop_blocks_new_move_and_gripper_requests(self):
        records = []
        self.settings = replace(self.settings, service_timeout_seconds=.01)
        self.node.settings = self.settings
        backend = self.connect(stop_settings=StopSettings(1, poll_interval_sec=.001),
                               record_stop=records.append)
        self.node.pending_key = "move_line"
        status = backend.execute_step(self.helper.step())
        self.assertEqual(Code.TIMEOUT, status.code)
        self.assertTrue(records[-1].stop_ack)
        self.assertFalse(records[-1].stop_confirmed)
        self.assertIn("전송된 명령의 실행 여부가 미확정입니다.", records[-1].errors)
        for key in ("move_line", "gripper_command"):
            with self.subTest(key=key), self.assertRaises(MotionBlocked):
                backend.transport.call(key, {}, .1)
        backend._request_stop()
        keys = [key for key, _ in self.node.requests]
        self.assertEqual(1, keys.count("move_line"))
        self.assertEqual(1, keys.count("move_stop"))
        self.assertNotIn("gripper_command", keys)

    def assert_force_limit_stops_motion(self, *, pending):
        config = Path(__file__).resolve().parents[1] / "config"
        self.node.force = [10., 0., 0., 0., 0., 0.]
        if pending:
            self.node.pending_key = "move_line"
        incidents = []
        backend = self.connect(
            stop_settings=StopSettings(1, poll_interval_sec=.001),
            motion_policy=load_motion_policy(config / "motion_monitor_test.yaml"),
            grip_policy=yaml.safe_load((config / "safety_policy.yaml").read_text(encoding="utf-8")),
            exception_policy=load_policy(config / "exception_policy.yaml"),
            read_grip=lambda timeout: self.fail("파지 중이 아닌 이동에서 RG2 읽기를 호출했습니다."),
            notify_admin=lambda incident: incidents.append(incident) or True,
        )
        status = backend.execute_step(self.helper.step())
        self.assertEqual(Code.STATE_UNKNOWN, status.code)
        self.assertIn("RB-06", status.message)
        self.assertEqual("RB-06", incidents[0].exception_id)
        self.assertEqual(not pending, backend.transport.safety_stop.snapshot().stop_confirmed)
        keys = [key for key, _ in self.node.requests]
        self.assertLess(keys.index("get_tool_force"), keys.index("move_stop"))
        self.assertEqual(1, keys.count("move_stop"))

    def test_executor_motion_monitor_stops_on_force_limit(self):
        self.assert_force_limit_stops_motion(pending=False)

    def test_executor_motion_monitor_stops_before_move_reply(self):
        self.assert_force_limit_stops_motion(pending=True)

    def test_startup_discovery_wait_sends_no_requests(self):
        backend = self.connect()
        backend.transport.wait_for_services(("get_current_tcp", "get_robot_state"), timeout=.1)
        self.assertEqual([], self.node.requests)

    def test_discovery_error_identifies_phase_and_full_service_path(self):
        backend = self.connect()
        self.node.unavailable_key = "get_current_tcp"
        with self.assertRaisesRegex(TimeoutError, "발견 대기.*get_current_tcp") as caught:
            backend.transport.wait_for_services(("get_current_tcp",), timeout=.1)
        self.assertIn(self.settings.namespace + "/tcp/get_current_tcp", str(caught.exception))
        self.assertIn("ROS_DOMAIN_ID=", str(caught.exception))
        self.assertEqual([], self.node.requests)

    def test_joint_feedback_requires_correct_joint_and_new_receipt(self):
        backend=self.connect();callback=self.node.subscription[1]
        callback(SimpleNamespace(name=["wrong"],position=[0.]))
        with self.assertRaises(TimeoutError):backend.transport.gripper_sample(time.monotonic(),.001)
        since=time.monotonic()
        callback(SimpleNamespace(name=[self.settings.joint_name],position=[-.5]))
        sample=backend.transport.gripper_sample(since,.01)
        self.assertEqual(-.5,sample.position)
        self.assertGreaterEqual(sample.received_at,since)
        with self.assertRaises(TimeoutError):backend.transport.gripper_sample(time.monotonic()+1,.001)

    def test_disabled_gripper_does_not_create_rg2_client_or_subscription(self):
        self.settings=replace(self.settings,gripper_enabled=False)
        backend=self.connect()
        self.assertEqual(8,len(self.node.clients))
        self.assertIsNone(self.node.subscription)
        self.assertNotIn("gripper_command",backend.transport.clients)


HAS_DRIVER_TYPES=importlib.util.find_spec("dsr_msgs2") is not None and importlib.util.find_spec("onrobot_rg_msgs") is not None


@unittest.skipUnless(HAS_DRIVER_TYPES,"원본 드라이버의 ROS 타입 미설치")
class NativeDriverWireTests(unittest.TestCase):
    setUp=RosDriverTransportTests.setUp

    def test_native_doosan_requests_and_responses_serialize_through_fake_node(self):
        self.node=FakeNode(self.helper.transport,self.settings,native=True)
        types=driver_service_types(gripper=True)
        backend=connect_doosan_backend(self.node,self.teaching,self.policy,self.settings,
            validate_path=self.helper.validator,allow_real_robot=True,service_types=types,
            callback_group=object(),joint_type=SimpleNamespace)
        self.addCleanup(backend.transport.close)
        status=backend.execute_step(self.helper.step())
        self.assertTrue(status.success,status.message)
        request=next(r for key,r in self.node.requests if key=="move_line")
        self.assertEqual([10.,10.],list(request.vel))
        self.assertEqual(1,request.sync_type)

    def test_native_rg2_command_fields_match_original_service(self):
        from rclpy.serialization import serialize_message,deserialize_message
        from onrobot_rg_msgs.srv import SetCommand
        message=SetCommand.Request();message.command=self.settings.close_command
        restored=deserialize_message(serialize_message(message),SetCommand.Request)
        self.assertEqual("300",restored.command)
