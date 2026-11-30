"""Explicit ROS2 service transport. No import-time node/client/network actions.

The caller must spin its node in a separate executor thread. Blocking callbacks
must not share a mutually-exclusive callback group with these service clients.
"""

import math
import os
from numbers import Real
import threading
import time

from .doosan_driver import DoosanRG2Backend, GripperSample, OnRobotSample
from .selection import Code, SelectionError


SERVICE_SUFFIXES={
    "get_current_tcp":"tcp/get_current_tcp", "get_robot_state":"system/get_robot_state",
    "check_motion":"motion/check_motion", "get_current_pose":"system/get_current_pose",
    "move_line":"motion/move_line", "move_stop":"motion/move_stop",
    "get_tool_digital_input":"io/get_tool_digital_input", "get_ctrl_box_digital_input":"io/get_ctrl_box_digital_input",
}

DIGITAL_OUTPUT_SUFFIXES={
    "get_ctrl_box_digital_output":"io/get_ctrl_box_digital_output",
    "set_ctrl_box_digital_output":"io/set_ctrl_box_digital_output",
}


def driver_service_types(*,gripper,digital_output=False):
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
    if digital_output:
        types["get_ctrl_box_digital_output"]=srv.GetCtrlBoxDigitalOutput
        types["set_ctrl_box_digital_output"]=srv.SetCtrlBoxDigitalOutput
    return types


class _RosServiceTransport:
    def __init__(self,node,settings,types,callback_group,*,joint_type=None,status_type=None,clock=time.monotonic,use_ros_gripper=True):
        self.node,self.settings,self.types,self.clock=node,settings,dict(types),clock
        self.clients={};self.subscription=None
        self._condition=threading.Condition();self._sample=None;self._feedback_error=None
        try:
            for key,service_type in self.types.items():
                name=settings.gripper_service if key=="gripper_command" else settings.namespace+"/"+{
                    **SERVICE_SUFFIXES,**DIGITAL_OUTPUT_SUFFIXES}[key]
                self.clients[key]=node.create_client(service_type,name,callback_group=callback_group)
            if settings.gripper_enabled and use_ros_gripper:
                if settings.feedback_source=="onrobot":
                    if status_type is None:
                        from onrobot_rg_msgs.msg import OnRobotRGInput
                        status_type=OnRobotRGInput
                    self.subscription=node.create_subscription(status_type,settings.status_topic,self._onrobot_status,1,
                                                           callback_group=callback_group)
                else:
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

    def _onrobot_status(self,message):
        # Keep actual packed status/width. JointState effort cannot prove a grip.
        with self._condition:
            try:
                values=tuple(getattr(message,key) for key in ("gfof","ggwd","gsta","gwdf"))
                offset,raw_width,bits,width=values
                if (any(type(v) is not int for v in values) or not 0 <= offset <= 65535
                        or not 0 <= raw_width <= 1100 or not 0 <= width <= 1100
                        or not 0 <= bits <= 255 or bits & ~3):
                    raise RuntimeError("RG2 폭·안전 회로·상태 비트 오류")
                if offset >= 32768:offset-=65536
                self._sample=OnRobotSample(width/10,raw_width/10,offset/10,bits,self.clock())
            except Exception as exc:
                self._feedback_error=exc  # A safety/error sample stays latched for this transport.
            self._condition.notify_all()

    def gripper_status(self,since,timeout):
        deadline=self.clock()+timeout
        with self._condition:
            while True:
                if self._feedback_error is not None:raise RuntimeError("OnRobot 상태 피드백 오류") from self._feedback_error
                if self._sample is not None and self._sample.received_at >= since:return self._sample
                remaining=deadline-self.clock()
                if remaining <= 0:raise TimeoutError("새 OnRobot 폭·파지 상태 대기 시간 초과")
                self._condition.wait(remaining)

    def timeout_message(self, key, phase):
        suffix = {**SERVICE_SUFFIXES, **DIGITAL_OUTPUT_SUFFIXES}.get(key, key)
        name = getattr(self.clients[key], 'srv_name', self.settings.namespace+'/'+suffix)
        return (f'서비스 {phase} 시간 초과: {key}; 경로={name}; '
                f'ROS_DOMAIN_ID={os.getenv("ROS_DOMAIN_ID", "0")}; '
                f'RMW={os.getenv("RMW_IMPLEMENTATION", "기본값")}. '
                'sessions.sh diagnose로 드라이버·서비스 발견·응답 단계를 확인하세요.')

    def wait_for_services(self, keys, timeout=8.):
        """최초 조회 서비스 발견만 기다린다. 요청 전송·재실행은 하지 않는다."""
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('서비스 발견 대기 시간은 양수여야 합니다.')
        deadline = self.clock()+timeout
        for key in keys:
            if not self.clients[key].wait_for_service(timeout_sec=max(0., deadline-self.clock())):
                raise TimeoutError(self.timeout_message(key, '발견 대기'))

    def call(self,key,fields,timeout):
        if type(timeout) not in (int,float) or not math.isfinite(timeout) or timeout <= 0:
            raise TimeoutError("서비스 호출 제한 시간이 없습니다.")
        deadline=self.clock()+timeout
        request=self.types[key].Request()
        known=request.get_fields_and_field_types()
        if not set(fields) <= set(known):raise ValueError("드라이버 요청에 알 수 없는 필드가 있습니다.")
        for name,value in fields.items():setattr(request,name,value)
        client=self.clients[key]
        if not client.wait_for_service(timeout_sec=max(0.,deadline-self.clock())):
            raise TimeoutError(self.timeout_message(key, '발견 대기'))
        if self.clock() >= deadline:raise TimeoutError(f"요청 전 제한 시간 초과: {key}")
        future=client.call_async(request)
        done=threading.Event();future.add_done_callback(lambda _:done.set())
        if not done.wait(max(0.,deadline-self.clock())):
            # Cancels the local wait only, NOT a physical motion. The backend
            # requests MoveStop and latches uncertainty after a motion timeout.
            future.cancel()
            raise TimeoutError(self.timeout_message(key, '응답 대기'))
        result=future.result()
        if result is None:raise RuntimeError(f"빈 서비스 응답: {key}")
        return result


def connect_doosan_backend(node,teaching,policy,settings,*,validate_path=None,allow_real_robot=False,
                           service_types=None,callback_group=None,joint_type=None,status_type=None,gripper_controller=None):
    """Only explicit real enablement may create ROS clients/subscriptions.

    Unit tests pass a recording FakeNode and fake/native message classes only.
    This factory never initializes/spins a node or launches any driver.
    """
    if allow_real_robot is not True:
        raise SelectionError(Code.STATE_UNKNOWN,"실제 ROS 드라이버 연결은 기본 비활성 상태입니다.")
    use_ros_gripper=gripper_controller is None
    use_digital_output=settings.gripper_enabled and use_ros_gripper and settings.command_source=="control_box_do"
    settings.require_ready(teaching,policy,gripper=settings.gripper_enabled and use_ros_gripper)
    if gripper_controller is not None:
        if settings.command_source=="control_box_do":
            raise SelectionError(Code.STATE_UNKNOWN,"DO 명령과 별도 그리퍼 제어기를 동시에 연결하지 않습니다.")
        if settings.gripper_enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN,"그리퍼 실행이 비활성 상태입니다.")
        gripper_controller.require_ready()
    poses=teaching.require(tuple(e.name for e in teaching.entries))
    policy.workspace.validate(teaching,poses)
    if not callable(validate_path):raise SelectionError(Code.STATE_UNKNOWN,"실제 TF·IK·경로·권한 검사 연결이 필요합니다.")
    if callback_group is None:
        from rclpy.callback_groups import ReentrantCallbackGroup
        callback_group=ReentrantCallbackGroup()
    types=driver_service_types(gripper=settings.gripper_enabled and use_ros_gripper and not use_digital_output,
                               digital_output=use_digital_output) if service_types is None else service_types
    required=tuple(SERVICE_SUFFIXES)+(("gripper_command",) if settings.gripper_enabled and use_ros_gripper and not use_digital_output else ())
    if use_digital_output:required+=tuple(DIGITAL_OUTPUT_SUFFIXES)
    if settings.feedback_source=="onrobot" and use_ros_gripper:
        required=tuple(key for key in required if key not in ("get_tool_digital_input","get_ctrl_box_digital_input"))
    if not set(required) <= set(types):raise ValueError("필수 드라이버 서비스 타입이 누락되었습니다.")
    types={key:types[key] for key in required}
    transport=_RosServiceTransport(node,settings,types,callback_group,joint_type=joint_type,status_type=status_type,
                                   use_ros_gripper=use_ros_gripper)
    return DoosanRG2Backend(teaching,policy,settings,transport=transport,validate_path=validate_path,
                            gripper_controller=gripper_controller)
