"""Explicit ROS2 service transport. No import-time node/client/network actions.

The caller must spin its node in a separate executor thread. Blocking callbacks
must not share a mutually-exclusive callback group with these service clients.
"""

import math
from numbers import Real
import threading
import time

from .doosan_driver import DoosanRG2Backend, GripperSample
from .exception_manager import ExceptionManager
from .motion_monitor import MotionMonitor
from .safety_stop import SafetyStop
from .selection import Code, SelectionError


SERVICE_SUFFIXES={
    "get_current_tcp":"tcp/get_current_tcp", "get_robot_state":"system/get_robot_state",
    "check_motion":"motion/check_motion", "get_current_pose":"system/get_current_pose",
    "move_line":"motion/move_line", "move_stop":"motion/move_stop",
    "get_tool_digital_input":"io/get_tool_digital_input", "get_ctrl_box_digital_input":"io/get_ctrl_box_digital_input",
}
TOOL_FORCE_SUFFIX = 'aux_control/get_tool_force'


def driver_service_types(*,gripper,motion_monitor=False):
    # Imported only AFTER all explicit connection gates have passed.
    from dsr_msgs2 import srv
    types={key:getattr(srv,name) for key,name in (
        ("get_current_tcp","GetCurrentTcp"),("get_robot_state","GetRobotState"),
        ("check_motion","CheckMotion"),("get_current_pose","GetCurrentPose"),
        ("move_line","MoveLine"),("move_stop","MoveStop"),
        ("get_tool_digital_input","GetToolDigitalInput"),("get_ctrl_box_digital_input","GetCtrlBoxDigitalInput"))}
    if gripper:
        from onrobot_rg_msgs.srv import SetCommand
        types["gripper_command"]=SetCommand
    if motion_monitor:
        types['get_tool_force'] = srv.GetToolForce
    return types


class _RosServiceTransport:
    def __init__(self,node,settings,types,callback_group,*,joint_type=None,clock=time.monotonic,
                 stop_settings=None,notify_admin=None,record_stop=None):
        self.node,self.settings,self.types,self.clock=node,settings,dict(types),clock
        self._command_lock = threading.Lock()
        self._pending_commands = 0
        self._unknown_command = False
        self.safety_stop = None if stop_settings is None else SafetyStop(
            self, stop_settings, notify_admin=notify_admin, record=record_stop, clock=clock)
        self.clients={};self.subscription=None
        self._condition=threading.Condition();self._sample=None
        try:
            for key,service_type in self.types.items():
                if key == 'gripper_command':
                    name = settings.gripper_service
                else:
                    suffix = TOOL_FORCE_SUFFIX if key == 'get_tool_force' else SERVICE_SUFFIXES[key]
                    name = settings.namespace + '/' + suffix
                self.clients[key]=node.create_client(service_type,name,callback_group=callback_group)
            if settings.gripper_enabled:
                if joint_type is None:
                    from sensor_msgs.msg import JointState
                    joint_type=JointState
                self.subscription=node.create_subscription(joint_type,settings.gripper_topic,self._joint_state,10,
                                                           callback_group=callback_group)
        except Exception:
            self.close();raise

    def close(self):
        if self.subscription is not None:
            self.node.destroy_subscription(self.subscription);self.subscription=None
        for client in self.clients.values():self.node.destroy_client(client)
        self.clients.clear()

    def _joint_state(self,message):
        try:
            if list(message.name).count(self.settings.joint_name) != 1:return
            position=message.position[list(message.name).index(self.settings.joint_name)]
            if isinstance(position,bool) or not isinstance(position,Real) or not math.isfinite(position):return
            sample=GripperSample(float(position),self.clock())
        except (AttributeError,IndexError,TypeError):return
        with self._condition:
            self._sample=sample;self._condition.notify_all()

    def gripper_sample(self,since,timeout):
        deadline=self.clock()+timeout
        with self._condition:
            while self._sample is None or self._sample.received_at < since:
                remaining=deadline-self.clock()
                if remaining <= 0:raise TimeoutError("새 RG2 관절 피드백 대기 시간 초과")
                self._condition.wait(remaining)
            return self._sample

    def stop_confirmation_available(self):
        with self._command_lock:
            return not self._pending_commands and not self._unknown_command

    def _submit_command(self, client, request):
        with self._command_lock:
            self._pending_commands += 1
        try:
            return client.call_async(request)
        except Exception:
            with self._command_lock:
                self._pending_commands -= 1
                self._unknown_command = True
            raise

    def call(self,key,fields,timeout,*,while_pending=None,poll_interval=None):
        if type(timeout) not in (int,float) or not math.isfinite(timeout) or timeout <= 0:
            raise TimeoutError("서비스 호출 제한 시간이 없습니다.")
        if key == 'move_stop' and self.safety_stop is not None:
            with self._command_lock:
                self._unknown_command |= self._pending_commands > 0
        deadline=self.clock()+timeout
        request=self.types[key].Request()
        known=request.get_fields_and_field_types()
        if not set(fields) <= set(known):raise ValueError("드라이버 요청에 알 수 없는 필드가 있습니다.")
        for name,value in fields.items():setattr(request,name,value)
        client=self.clients[key]
        if not client.wait_for_service(timeout_sec=max(0.,deadline-self.clock())):
            raise TimeoutError(f"서비스 대기 시간 초과: {key}")
        if self.clock() >= deadline:raise TimeoutError(f"요청 전 제한 시간 초과: {key}")
        guarded = self.safety_stop is not None and key in ('move_line', 'gripper_command')
        if guarded:
            # 서비스 대기와 응답 대기는 공통 명령 잠금 밖에서 수행한다.
            future = self.safety_stop.submit_command(self._submit_command, client, request)
        else:
            future = client.call_async(request)
        replied = False
        done = threading.Event()
        completed_at = None
        def mark_done(_):
            nonlocal completed_at
            completed_at = self.clock()
            done.set()

        try:
            future.add_done_callback(mark_done)
            if while_pending is not None:
                while not done.is_set() and self.clock() < deadline:
                    while_pending()
                    done.wait(max(0., min(poll_interval, deadline-self.clock())))
            if (not done.wait(max(0., deadline-self.clock())) or
                    while_pending is not None and completed_at > deadline):
                # 로컬 대기 종료 후에도 제어기의 명령 실행 여부는 미확정이다.
                raise TimeoutError(f"서비스 응답 대기 시간 초과: {key}")
            result=future.result()
            if result is None:raise RuntimeError(f"빈 서비스 응답: {key}")
            replied = True
            return result
        finally:
            if guarded:
                with self._command_lock:
                    self._pending_commands -= 1
                    self._unknown_command |= not replied
            if not replied and not done.is_set():
                future.cancel()


def connect_doosan_backend(node,teaching,policy,settings,*,validate_path=None,allow_real_robot=False,
                           service_types=None,callback_group=None,joint_type=None,
                           stop_settings=None,notify_admin=None,record_stop=None,
                           motion_policy=None,grip_policy=None,exception_policy=None,
                           read_grip=None,record_monitor=None):
    """Only explicit real enablement may create ROS clients/subscriptions.

    Unit tests pass a recording FakeNode and fake/native message classes only.
    This factory never initializes/spins a node or launches any driver.
    """
    if allow_real_robot is not True:
        raise SelectionError(Code.STATE_UNKNOWN,"실제 ROS 드라이버 연결은 기본 비활성 상태입니다.")
    settings.require_ready(teaching,policy,gripper=settings.gripper_enabled)
    poses=teaching.require(tuple(e.name for e in teaching.entries))
    policy.workspace.validate(teaching,poses)
    if not callable(validate_path):raise SelectionError(Code.STATE_UNKNOWN,"실제 TF·IK·경로·권한 검사 연결이 필요합니다.")
    if callback_group is None:
        from rclpy.callback_groups import ReentrantCallbackGroup
        callback_group=ReentrantCallbackGroup()
    monitor_enabled = motion_policy is not None
    if monitor_enabled and (service_types is None or motion_policy.get('real_robot_enabled') is not False
                            or stop_settings is None or grip_policy is None or exception_policy is None
                            or settings.gripper_enabled and not callable(read_grip)):
        raise ValueError('가상 이동 감시에는 명시적 서비스 타입, 안전 정책과 그리퍼 상태 제공자가 필요합니다.')
    types=driver_service_types(gripper=settings.gripper_enabled) if service_types is None else service_types
    required=tuple(SERVICE_SUFFIXES)+(("gripper_command",) if settings.gripper_enabled else ())
    if monitor_enabled:
        required += ('get_tool_force',)
    if not set(required) <= set(types):raise ValueError("필수 드라이버 서비스 타입이 누락되었습니다.")
    types={key:types[key] for key in required}
    transport=_RosServiceTransport(node,settings,types,callback_group,joint_type=joint_type,
                                   stop_settings=stop_settings,notify_admin=notify_admin,record_stop=record_stop)
    backend = DoosanRG2Backend(teaching,policy,settings,transport=transport,validate_path=validate_path)
    # 실제/가상 모든 경로에서 정책이 제공되면 실행 시점 안전예외 판정을 상시 사용한다.
    manager = None if exception_policy is None else ExceptionManager(exception_policy, clock=backend.clock)
    backend.exception_manager = manager
    if monitor_enabled:
        backend.motion_monitor = MotionMonitor(
            transport, motion_policy, grip_policy, manager or ExceptionManager(exception_policy),
            transport.safety_stop, read_grip=read_grip, record=record_monitor,
        )
    return backend
