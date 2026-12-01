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

DIGITAL_OUTPUT_SUFFIXES={
    "get_ctrl_box_digital_output":"io/get_ctrl_box_digital_output",
    "set_ctrl_box_digital_output":"io/set_ctrl_box_digital_output",
}


def driver_service_types(*, gripper, motion_monitor=False, digital_output=False):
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
        types["get_tool_force"] = srv.GetToolForce
    if digital_output:
        types["get_ctrl_box_digital_output"] = srv.GetCtrlBoxDigitalOutput
        types["set_ctrl_box_digital_output"] = srv.SetCtrlBoxDigitalOutput
    return types


class _RosServiceTransport:
    def __init__(
        self, node, settings, types, callback_group, *,
        joint_type=None, status_type=None, clock=time.monotonic,
        use_ros_gripper=True, stop_settings=None, notify_admin=None,
        record_stop=None,
    ):
        self.node,self.settings,self.types,self.clock=node,settings,dict(types),clock
        self._command_lock = threading.Lock()
        self._pending_commands = 0
        self._unknown_command = False
        self.safety_stop = None if stop_settings is None else SafetyStop(
            self, stop_settings, notify_admin=notify_admin, record=record_stop, clock=clock)
        self.clients={};self.subscription=None
        self._condition=threading.Condition();self._sample=None;self._feedback_error=None
        try:
            for key,service_type in self.types.items():
                if key == "gripper_command":
                    name = settings.gripper_service
                else:
                    suffix = {
                        **SERVICE_SUFFIXES,
                        **DIGITAL_OUTPUT_SUFFIXES,
                        "get_tool_force": TOOL_FORCE_SUFFIX,
                    }[key]
                    name = settings.namespace + "/" + suffix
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

    def _onrobot_status(self, message):
        with self._condition:
            try:
                values = tuple(getattr(message, key) for key in ("gfof", "ggwd", "gsta", "gwdf"))
                offset, raw_width, bits, width = values
                if (any(type(value) is not int for value in values)
                        or not 0 <= offset <= 65535
                        or not 0 <= raw_width <= 1100
                        or not 0 <= width <= 1100
                        or not 0 <= bits <= 255 or bits & ~3):
                    raise RuntimeError("RG2 폭·안전 회로·상태 비트 오류")
                if offset >= 32768:
                    offset -= 65536
                self._sample = OnRobotSample(
                    width / 10, raw_width / 10, offset / 10, bits, self.clock()
                )
            except Exception as exc:
                self._feedback_error = exc
            self._condition.notify_all()

    def gripper_status(self, since, timeout):
        deadline = self.clock() + timeout
        with self._condition:
            while True:
                if self._feedback_error is not None:
                    raise RuntimeError("OnRobot 상태 피드백 오류") from self._feedback_error
                if self._sample is not None and self._sample.received_at >= since:
                    return self._sample
                remaining = deadline - self.clock()
                if remaining <= 0:
                    raise TimeoutError("새 OnRobot 폭·파지 상태 대기 시간 초과")
                self._condition.wait(remaining)

    def timeout_message(self, key, phase):
        if key == "gripper_command":
            fallback = self.settings.gripper_service
        else:
            suffix = {
                **SERVICE_SUFFIXES,
                **DIGITAL_OUTPUT_SUFFIXES,
                "get_tool_force": TOOL_FORCE_SUFFIX,
            }.get(key, key)
            fallback = self.settings.namespace + "/" + suffix
        name = getattr(self.clients[key], "srv_name", fallback)
        return (f"서비스 {phase} 시간 초과: {key}; 경로={name}; "
                f'ROS_DOMAIN_ID={os.getenv("ROS_DOMAIN_ID", "0")}; '
                f'RMW={os.getenv("RMW_IMPLEMENTATION", "기본값")}. '
                "sessions.sh diagnose로 드라이버·서비스 발견·응답 단계를 확인하세요.")

    def wait_for_services(self, keys, timeout=8.):
        """최초 조회 서비스 발견만 기다린다. 요청 전송·재실행은 하지 않는다."""
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("서비스 발견 대기 시간은 양수여야 합니다.")
        deadline = self.clock() + timeout
        for key in keys:
            if not self.clients[key].wait_for_service(timeout_sec=max(0., deadline - self.clock())):
                raise TimeoutError(self.timeout_message(key, "발견 대기"))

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

    def call(self, key, fields, timeout, *, while_pending=None, poll_interval=None):
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise TimeoutError("서비스 호출 제한 시간이 없습니다.")
        if while_pending is not None and (
            type(poll_interval) not in (int, float)
            or not math.isfinite(poll_interval)
            or poll_interval <= 0
        ):
            raise ValueError("감시 폴링 간격은 양수여야 합니다.")
        if key == "move_stop" and self.safety_stop is not None:
            with self._command_lock:
                self._unknown_command |= self._pending_commands > 0

        deadline = self.clock() + timeout
        request = self.types[key].Request()
        known = request.get_fields_and_field_types()
        if not set(fields) <= set(known):
            raise ValueError("드라이버 요청에 알 수 없는 필드가 있습니다.")
        for name, value in fields.items():
            setattr(request, name, value)

        client = self.clients[key]
        if not client.wait_for_service(timeout_sec=max(0., deadline - self.clock())):
            raise TimeoutError(self.timeout_message(key, "발견 대기"))
        if self.clock() >= deadline:
            raise TimeoutError(self.timeout_message(key, "요청 전"))

        guarded = self.safety_stop is not None and (
            key in ("move_line", "gripper_command")
            or (key == "set_ctrl_box_digital_output" and fields.get("value") == 1)
        )
        if guarded:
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
                    done.wait(max(0., min(poll_interval, deadline - self.clock())))
            if (not done.wait(max(0., deadline - self.clock()))
                    or (while_pending is not None and completed_at > deadline)):
                raise TimeoutError(self.timeout_message(key, "응답 대기"))
            result = future.result()
            if result is None:
                raise RuntimeError(f"빈 서비스 응답: {key}")
            replied = True
            return result
        finally:
            if guarded:
                with self._command_lock:
                    self._pending_commands -= 1
                    self._unknown_command |= not replied
            if not replied and not done.is_set():
                future.cancel()


def connect_doosan_backend(
    node, teaching, policy, settings, *,
    validate_path=None, allow_real_robot=False, service_types=None,
    callback_group=None, joint_type=None, status_type=None, gripper_controller=None,
    stop_settings=None, notify_admin=None, record_stop=None,
    motion_policy=None, grip_policy=None, exception_policy=None,
    read_grip=None, record_monitor=None,
):
    """Only explicit real enablement may create ROS clients/subscriptions.

    Unit tests pass a recording FakeNode and fake/native message classes only.
    This factory never initializes/spins a node or launches any driver.
    """
    if allow_real_robot is not True:
        raise SelectionError(Code.STATE_UNKNOWN, "실제 ROS 드라이버 연결은 기본 비활성 상태입니다.")

    use_ros_gripper = gripper_controller is None
    use_digital_output = (
        settings.gripper_enabled and use_ros_gripper
        and settings.command_source == "control_box_do"
    )
    use_gripper_service = settings.gripper_enabled and use_ros_gripper and not use_digital_output
    settings.require_ready(teaching, policy, gripper=settings.gripper_enabled and use_ros_gripper)
    if gripper_controller is not None:
        if settings.command_source == "control_box_do":
            raise SelectionError(Code.STATE_UNKNOWN, "DO 명령과 별도 그리퍼 제어기를 동시에 연결하지 않습니다.")
        if settings.gripper_enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN, "그리퍼 실행이 비활성 상태입니다.")
        gripper_controller.require_ready()

    poses = teaching.require(tuple(entry.name for entry in teaching.entries))
    policy.workspace.validate(teaching, poses)
    if not callable(validate_path):
        raise SelectionError(Code.STATE_UNKNOWN, "실제 TF·IK·경로·권한 검사 연결이 필요합니다.")
    if callback_group is None:
        from rclpy.callback_groups import ReentrantCallbackGroup
        callback_group = ReentrantCallbackGroup()

    monitor_enabled = motion_policy is not None
    if monitor_enabled and (
        service_types is None or motion_policy.get("real_robot_enabled") is not False
        or stop_settings is None or grip_policy is None or exception_policy is None
        or (settings.gripper_enabled and not callable(read_grip))
    ):
        raise ValueError("가상 이동 감시에는 명시적 서비스 타입, 안전 정책과 그리퍼 상태 제공자가 필요합니다.")

    types = service_types
    if types is None:
        types = driver_service_types(gripper=use_gripper_service, digital_output=use_digital_output)

    required = tuple(SERVICE_SUFFIXES)
    if use_gripper_service:
        required += ("gripper_command",)
    if use_digital_output:
        required += tuple(DIGITAL_OUTPUT_SUFFIXES)
    if monitor_enabled:
        required += ("get_tool_force",)
    if settings.feedback_source == "onrobot" and use_ros_gripper:
        required = tuple(key for key in required
                         if key not in ("get_tool_digital_input", "get_ctrl_box_digital_input"))
    if not set(required) <= set(types):
        raise ValueError("필수 드라이버 서비스 타입이 누락되었습니다.")

    transport = _RosServiceTransport(
        node, settings, {key: types[key] for key in required}, callback_group,
        joint_type=joint_type, status_type=status_type, use_ros_gripper=use_ros_gripper,
        stop_settings=stop_settings, notify_admin=notify_admin, record_stop=record_stop,
    )
    backend = DoosanRG2Backend(
        teaching, policy, settings, transport=transport, validate_path=validate_path,
        gripper_controller=gripper_controller,
    )
    if exception_policy is not None:
        backend.exception_manager = ExceptionManager(exception_policy, clock=backend.clock)
    if monitor_enabled:
        backend.motion_monitor = MotionMonitor(
            transport, motion_policy, grip_policy, backend.exception_manager,
            transport.safety_stop, read_grip=read_grip, record=record_monitor,
        )
    return backend
