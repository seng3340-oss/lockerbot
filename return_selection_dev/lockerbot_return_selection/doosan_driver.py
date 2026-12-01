"""M0609/RG2 service backend. Import/construction never connects to hardware.

Wire it through GuardedRobotConnection. Production transport is an explicit,
separately gated factory; tests use recording fakes. All paths require an external
TF/IK/collision/authorization validator. No controller configuration is changed.
"""

from dataclasses import dataclass
import json
import math
from numbers import Real
from pathlib import Path
import threading
import time

from .demo_config import _object, _unique_pairs, _invalid_number
from .exception_manager import Context
from .selection import Code, OperationStatus, SelectionError, require_text
from .teaching import _coordinates


@dataclass(frozen=True)
class DriverSettings:
    enabled: bool
    namespace: str
    base_frame: str | None
    tcp_frame: str | None
    tcp_name: str | None
    base_is_dr_base: bool
    velocity: tuple
    acceleration: tuple
    position_tolerance_m: float | None
    orientation_tolerance_deg: float | None
    poll_seconds: float
    service_timeout_seconds: float
    gripper_enabled: bool
    gripper_service: str
    gripper_topic: str
    joint_name: str | None
    open_joint_rad: float | None
    joint_tolerance_rad: float | None
    close_command: str | None
    force_limit_confirmed: bool
    feedback_source: str
    busy_index: int | None
    grip_index: int | None
    busy_active_value: int
    grip_active_value: int
    feedback_max_age_seconds: float

    def require_ready(self,teaching,policy,*,gripper=False):
        if self.enabled is not True or policy.execution_enabled is not True:
            raise SelectionError(Code.STATE_UNKNOWN,"드라이버/연결 실행이 비활성 상태입니다.")
        teaching.require(tuple(e.name for e in teaching.entries))
        if (self.base_is_dr_base is not True or not self.tcp_name or self.base_frame != teaching.base_frame
                or self.tcp_frame != teaching.tcp_frame):
            raise SelectionError(Code.POSE_INVALID,"실제 DR_BASE·TCP 프레임·컨트롤러 TCP 이름 확인이 필요합니다.")
        if len(self.velocity) != 2 or len(self.acceleration) != 2:
            raise SelectionError(Code.INVALID_REQUEST,"이동 속도·가속도는 선형/회전 2개 값이어야 합니다.")
        for value in (*self.velocity,*self.acceleration,self.position_tolerance_m,self.orientation_tolerance_deg):
            if type(value) not in (int,float) or not math.isfinite(value) or value <= 0:
                raise SelectionError(Code.STATE_UNKNOWN,"실측 이동 속도·가속도·도달 허용 오차가 필요합니다.")
        if gripper and (not self.gripper_enabled or not self.force_limit_confirmed or not self.joint_name
                or self.open_joint_rad is None or self.joint_tolerance_rad is None
                or self.close_command is None or self.busy_index is None or self.grip_index is None):
            raise SelectionError(Code.STATE_UNKNOWN,"RG2 파지력 확인·개방 자세·완료 피드백 설정이 필요합니다.")


def _number(value,field,*,positive=False,nullable=False):
    if value is None and nullable:return None
    try:valid=type(value) in (int,float) and math.isfinite(value) and (not positive or value > 0)
    except OverflowError:valid=False
    if not valid:
        raise ValueError(f"{field}: {'양수인 ' if positive else ''}유한한 숫자가 필요합니다.")
    return float(value)


def load_driver_settings(path):
    data=json.loads(Path(path).read_text(),object_pairs_hook=_unique_pairs,parse_constant=_invalid_number)
    keys=("schema_version","enabled","namespace","frames","motion","gripper")
    _object(data,"driver",keys,keys)
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:raise ValueError("driver.schema_version은 1이어야 합니다.")
    if type(data["enabled"]) is not bool:raise ValueError("driver.enabled는 bool이어야 합니다.")
    namespace=data["namespace"];require_text(namespace,"namespace")
    import re
    if not re.fullmatch(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*",namespace):raise ValueError("절대 ROS namespace가 필요합니다.")
    frames=data["frames"]
    frame_keys=("base_frame","tcp_frame","controller_tcp_name","base_is_dr_base")
    _object(frames,"frames",frame_keys,frame_keys)
    for key in frame_keys[:3]:
        if frames[key] is not None:require_text(frames[key],key)
    if type(frames["base_is_dr_base"]) is not bool:raise ValueError("base_is_dr_base는 bool이어야 합니다.")
    motion=data["motion"]
    motion_keys=("linear_speed_mm_s","angular_speed_deg_s","linear_acc_mm_s2","angular_acc_deg_s2",
                 "position_tolerance_m","orientation_tolerance_deg","poll_seconds","service_timeout_seconds")
    _object(motion,"motion",motion_keys,motion_keys)
    values=[_number(motion[k],k,positive=True,nullable=True) for k in motion_keys[:6]]
    poll=_number(motion["poll_seconds"],"poll_seconds",positive=True)
    if poll > 1:raise ValueError("poll_seconds는 1초 이하여야 합니다.")
    service_timeout=_number(motion["service_timeout_seconds"],"service_timeout_seconds",positive=True)
    grip=data["gripper"]
    grip_keys=("enabled","service","joint_state_topic","joint_name","open_joint_rad","joint_tolerance_rad",
               "close_command","force_limit_confirmed","feedback_source","busy_index","grip_index",
               "busy_active_value","grip_active_value","feedback_max_age_seconds")
    _object(grip,"gripper",grip_keys,grip_keys)
    for key in ("enabled","force_limit_confirmed"):
        if type(grip[key]) is not bool:raise ValueError(f"gripper.{key}는 bool이어야 합니다.")
    for key in ("service","joint_state_topic"):
        require_text(grip[key],key)
        if not grip[key].startswith("/"):raise ValueError(f"{key}: 절대 ROS 이름이 필요합니다.")
    if grip["joint_name"] is not None:require_text(grip["joint_name"],"joint_name")
    if grip["feedback_source"] not in ("tool","control_box"):raise ValueError("feedback_source는 tool/control_box여야 합니다.")
    limit=6 if grip["feedback_source"]=="tool" else 16
    for key in ("busy_index","grip_index"):
        if grip[key] is not None and (type(grip[key]) is not int or not 1 <= grip[key] <= limit):raise ValueError(f"{key}: 올바른 디지털 입력 핀이 필요합니다.")
    if grip["busy_index"] is not None and grip["busy_index"]==grip["grip_index"]:raise ValueError("busy/grip 입력은 구분해야 합니다.")
    for key in ("busy_active_value","grip_active_value"):
        if type(grip[key]) is not int or grip[key] not in (0,1):raise ValueError(f"{key}: 0 또는 1이 필요합니다.")
    command=grip["close_command"]
    if command is not None and (not isinstance(command,str) or not (command=="c" or
            (command.isdecimal() and 0 <= int(command) <= 1100 and str(int(command))==command))):
        raise ValueError("close_command는 c 또는 0~1100의 정수 폭 문자열(0.1mm)이어야 합니다.")
    return DriverSettings(data["enabled"],namespace,frames["base_frame"],frames["tcp_frame"],frames["controller_tcp_name"],
        frames["base_is_dr_base"],tuple(values[:2]),tuple(values[2:4]),values[4],values[5],poll,service_timeout,
        grip["enabled"],grip["service"],grip["joint_state_topic"],grip["joint_name"],
        _number(grip["open_joint_rad"],"open_joint_rad",nullable=True),
        _number(grip["joint_tolerance_rad"],"joint_tolerance_rad",positive=True,nullable=True),command,
        grip["force_limit_confirmed"],grip["feedback_source"],grip["busy_index"],grip["grip_index"],
        grip["busy_active_value"],grip["grip_active_value"],
        _number(grip["feedback_max_age_seconds"],"feedback_max_age_seconds",positive=True))


def rotation_from_quaternion(quaternion):
    x,y,z,w=_coordinates(list(quaternion),4,"quaternion")
    norm=math.sqrt(x*x+y*y+z*z+w*w);x,y,z,w=(n/norm for n in (x,y,z,w))
    return ((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
            (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)),
            (2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)))


def rotation_from_zyz(degrees):
    a,b,c=(math.radians(v) for v in _coordinates(list(degrees),3,"ZYZ degrees"))
    ca,sa,cb,sb,cc,sc=math.cos(a),math.sin(a),math.cos(b),math.sin(b),math.cos(c),math.sin(c)
    return ((ca*cb*cc-sa*sc,-ca*cb*sc-sa*cc,ca*sb),
            (sa*cb*cc+ca*sc,-sa*cb*sc+ca*cc,sa*sb),(-sb*cc,sb*sc,cb))


def rotation_error_degrees(first,second):
    trace=sum(first[i][j]*second[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.,min(1.,(trace-1)/2))))


def doosan_posx(pose):
    """ROS metres/quaternion -> Doosan millimetres/ZYZ degrees (B in [0,180])."""
    position=_coordinates(list(pose.position),3,"position")
    r=rotation_from_quaternion(pose.orientation)
    b=math.acos(max(-1.,min(1.,r[2][2])))
    if abs(math.sin(b)) > 1e-8:
        a,c=math.atan2(r[1][2],r[0][2]),math.atan2(r[2][1],-r[2][0])
    elif r[2][2] >= 0:a,c=math.atan2(r[1][0],r[0][0]),0.
    else:a,c=math.atan2(-r[1][0],-r[0][0]),0.
    result=tuple(v*1000 for v in position)+(math.degrees(a),math.degrees(b),math.degrees(c))
    if not all(math.isfinite(v) for v in result):raise ValueError("두산 단위 변환 후 좌표가 유한해야 합니다.")
    return result


@dataclass(frozen=True)
class DriverCommand:
    kind: str
    pose: object = None
    requires_grip: bool = False


@dataclass(frozen=True)
class GripperSample:
    position: float
    received_at: float


class DoosanRG2Backend:
    def __init__(self,teaching,policy,settings,*,transport=None,validate_path=None,clock=time.monotonic,sleep=time.sleep):
        self.teaching,self.policy,self.settings=teaching,policy,settings
        self.base_frame,self.tcp_frame=settings.base_frame,settings.tcp_frame
        self.transport,self.validate_path,self.clock,self.sleep=transport,validate_path,clock,sleep
        self._faulted=False;self._completed={};self._lock=threading.Lock()
        self._command_attempted=False
        self.motion_monitor = None
        # 실행 시점 안전예외 판정(STEP 6-3). 정책이 연결된 경우 item_transfer가 사용한다.
        self.exception_manager = None

    def commands(self,step):
        for field in ("session_id","task_id","step_id"):require_text(getattr(step,field,None),field)
        if (type(step.timeout_seconds) not in (int,float) or not math.isfinite(step.timeout_seconds)
                or step.timeout_seconds <= 0):raise SelectionError(Code.INVALID_REQUEST,"유한한 양수 timeout이 필요합니다.")
        if step.operation in ("OPEN_DRAWER","CLOSE_DRAWER"):require_text(step.user_id,"user_id")
        self.settings.require_ready(self.teaching,self.policy,gripper=step.operation in ("OPEN_DRAWER","CLOSE_DRAWER"))
        if step.operation=="MOVE_NAMED_POSE":
            expected=self.teaching.require((step.named_pose,))
            commands=(DriverCommand("MOVE_LINE",expected[0]),)
        elif step.operation in ("OPEN_DRAWER","CLOSE_DRAWER"):
            expected=self.teaching.drawer_poses(step.target_location,opening=step.operation=="OPEN_DRAWER")
            start,grasp,end,retreat=expected
            distance=math.dist(grasp.position,end.position)
            rotation=rotation_error_degrees(rotation_from_quaternion(grasp.orientation),rotation_from_quaternion(end.orientation))
            if distance <= self.settings.position_tolerance_m or rotation > self.settings.orientation_tolerance_deg:
                raise SelectionError(Code.POSE_INVALID,"서랍 파지 구간에는 이동 거리와 일정한 파지 방향이 필요합니다.")
            commands=(DriverCommand("GRIPPER_OPEN"),DriverCommand("MOVE_LINE",start),DriverCommand("MOVE_LINE",grasp),
                      DriverCommand("GRIPPER_CLOSE"),DriverCommand("MOVE_LINE",end,True),
                      DriverCommand("GRIPPER_OPEN"),DriverCommand("MOVE_LINE",retreat))
        else:raise SelectionError(Code.INVALID_REQUEST,"실물 물품 이송은 이 고정 단계 드라이버가 지원하지 않습니다.")
        if step.poses != expected:raise SelectionError(Code.POSE_INVALID,"요청 자세가 티칭 원본과 다릅니다.")
        self.policy.workspace.validate(self.teaching,expected)
        for pose in expected:doosan_posx(pose)
        return commands

    def _remaining(self,deadline):
        value=deadline-self.clock()
        if value <= 0:raise TimeoutError("로봇 단계 완료 제한 시간 초과")
        return value

    def _call(self,key,fields,deadline,**options):
        if self.transport is None:raise SelectionError(Code.STATE_UNKNOWN,"실제 드라이버 통신부가 연결되지 않았습니다.")
        response=self.transport.call(key,fields,min(self._remaining(deadline),self.settings.service_timeout_seconds),
                                     **options)
        if getattr(response,"success",None) is not True:raise RuntimeError(f"드라이버 응답 실패: {key}")
        return response

    def _ready(self,deadline):
        safety_stop = getattr(self.transport, 'safety_stop', None)
        if safety_stop is not None and safety_stop.blocked:
            raise SelectionError(Code.STATE_UNKNOWN, '공통 안전 잠금으로 신규 동작을 차단했습니다.')
        tcp=self._call("get_current_tcp",{},deadline)
        if tcp.info != self.settings.tcp_name:raise SelectionError(Code.POSE_INVALID,"컨트롤러의 실제 활성 TCP가 설정과 다릅니다.")
        state=self._call("get_robot_state",{},deadline)
        motion=self._call("check_motion",{},deadline)
        if state.robot_state != 1 or motion.status != 0:raise SelectionError(Code.BUSY,"로봇이 STANDBY/IDLE 상태가 아닙니다.")

    def _digital(self,index,deadline):
        key="get_tool_digital_input" if self.settings.feedback_source=="tool" else "get_ctrl_box_digital_input"
        value=self._call(key,{"index":index},deadline).value
        if type(value) is not int or value not in (0,1):raise RuntimeError("디지털 입력 피드백 오류")
        return value

    def _grip(self,deadline):
        s=self.settings
        busy=self._digital(s.busy_index,deadline)==s.busy_active_value
        grip=self._digital(s.grip_index,deadline)==s.grip_active_value
        busy=busy or self._digital(s.busy_index,deadline)==s.busy_active_value
        return busy,grip

    def validate_step(self,step,*,deadline=None):
        try:
            if self._faulted:raise SelectionError(Code.STATE_UNKNOWN,"이전 드라이버 실행 결과를 실물에서 확인해야 합니다.")
            commands=self.commands(step)
            if not callable(self.validate_path):raise SelectionError(Code.STATE_UNKNOWN,"실제 TF·IK·경로·권한 검사 연결이 필요합니다.")
            if step.operation in ("OPEN_DRAWER","CLOSE_DRAWER") and not callable(getattr(self.transport,"gripper_sample",None)):
                raise SelectionError(Code.STATE_UNKNOWN,"실제 RG2 관절 피드백 연결이 필요합니다.")
            result=self.validate_path(step,commands)
            if not isinstance(result,OperationStatus) or not result.success:
                return result if isinstance(result,OperationStatus) else OperationStatus(Code.STATE_UNKNOWN,"경로 검사 응답 오류")
            deadline=self.clock()+step.timeout_seconds if deadline is None else deadline
            self._ready(deadline)
            if step.operation in ("OPEN_DRAWER","CLOSE_DRAWER"):
                busy,grip=self._grip(deadline)
                if busy or grip:raise SelectionError(Code.STATE_UNKNOWN,"그리퍼가 동작 중이거나 물체를 잡고 있어 새 서랍 동작을 시작할 수 없습니다.")
                self._sample(self.clock(),deadline)
            return OperationStatus(Code.OK,"실제 드라이버 상태·TCP·경로 사전 검사 완료")
        except SelectionError as exc:return OperationStatus(exc.code,str(exc))
        except Exception as exc:return OperationStatus(Code.STATE_UNKNOWN,f"드라이버 사전 검사 실패: {exc}")

    def _action(self,key,fields,deadline,**options):
        self._command_attempted=True
        return self._call(key,fields,deadline,**options)

    def _request_stop(self):
        safety_stop = getattr(self.transport, 'safety_stop', None)
        if safety_stop is not None:
            result = safety_stop.trip('SY-09')
            return '; 제어기 IDLE 확인' if result.stop_confirmed else '; 제어기 정지 상태 미확인'
        stopped = self.transport.call('move_stop', {'stop_mode': 1}, self.settings.service_timeout_seconds)
        return '; 정지 요청 응답 확인' if getattr(stopped, 'success', None) is True else '; 정지 응답 미확인'

    def _move(self,command,deadline,*,monitor_context=None,profile='normal_motion',object_class=None):
        monitor = self.motion_monitor
        if monitor is not None and (monitor_context is None or
                command.requires_grip and object_class not in monitor.grip_policy['objects']):
            raise SelectionError(Code.STATE_UNKNOWN, '이동 감시 문맥 또는 파지 물품 설정을 확인할 수 없습니다.')
        self._ready(deadline)
        if command.requires_grip and self._grip(deadline) != (False,True):raise RuntimeError("물체 파지가 확인되지 않습니다.")
        s=self.settings;pose=command.pose
        def observe_motion():
            result = monitor.poll(monitor_context, profile, object_class=object_class,
                                  holding=command.requires_grip)
            if not result.ok:
                raise SelectionError(Code.STATE_UNKNOWN, f'{result.exception_id}: {result.reason}')
            return result.observation

        poll_interval = s.poll_seconds
        options = {}
        if monitor is not None:
            poll_interval = min(poll_interval, monitor.policy['poll_interval_sec'])
            options = {'while_pending': observe_motion, 'poll_interval': poll_interval}
        self._action("move_line",{"pos":list(doosan_posx(pose)),"vel":list(s.velocity),"acc":list(s.acceleration),
            "time":0.,"radius":0.,"ref":0,"mode":0,"blend_type":0,"sync_type":1},deadline,**options)
        while True:
            self._remaining(deadline)
            if monitor is None:
                motion_status = self._call('check_motion', {}, deadline).status
                robot_state = self._call('get_robot_state', {}, deadline).robot_state
            else:
                observation = observe_motion()
                motion_status = observation.motion_status
                robot_state = observation.robot_state
            if robot_state not in (1,2):raise RuntimeError("이동 중 로봇이 정상 상태를 벗어났습니다.")
            if command.requires_grip and self._grip(deadline) != (False,True):raise RuntimeError("이동 중 물체 파지 피드백이 유실됐습니다.")
            if motion_status not in (0,1,2):raise RuntimeError("알 수 없는 이동 상태")
            if motion_status==0:
                actual=self._call("get_current_pose",{"space_type":1},deadline).pos
                # Generated fixed float64 ROS arrays can contain numpy scalars;
                # normalize actual numeric feedback, never strings or booleans.
                if len(actual) != 6 or any(isinstance(v,bool) or not isinstance(v,Real) for v in actual):
                    raise RuntimeError("컨트롤러 위치 피드백 형식 오류")
                actual=tuple(float(v) for v in actual)
                actual=_coordinates(list(actual[:3]),3,"actual position")+_coordinates(list(actual[3:]),3,"actual angles")
                distance=math.dist(tuple(v/1000 for v in actual[:3]),pose.position)
                angle=rotation_error_degrees(rotation_from_zyz(actual[3:]),rotation_from_quaternion(pose.orientation))
                if distance <= s.position_tolerance_m and angle <= s.orientation_tolerance_deg:
                    if robot_state==1:return
            self.sleep(min(poll_interval, self._remaining(deadline)))

    def _sample(self,since,deadline):
        sample=self.transport.gripper_sample(since,min(self._remaining(deadline),self.settings.service_timeout_seconds))
        now=self.clock()
        if (not isinstance(sample,GripperSample) or type(sample.position) not in (int,float)
                or not math.isfinite(sample.position) or type(sample.received_at) not in (int,float)
                or not since <= sample.received_at <= now
                or now-sample.received_at > self.settings.feedback_max_age_seconds):
            raise RuntimeError("새로운 RG2 관절 피드백이 필요합니다.")
        return sample

    def _gripper(self,close,deadline,*,close_command=None):
        busy,_=self._grip(deadline)
        if busy:raise RuntimeError("RG2가 이미 동작 중입니다.")
        since=self.clock()
        self._action("gripper_command",{"command":(self.settings.close_command if close_command is None else close_command) if close else "o"},deadline)
        while True:
            self._remaining(deadline)
            state=self._call("get_robot_state",{},deadline)
            if state.robot_state != 1:raise RuntimeError("그리퍼 대기 중 로봇이 STANDBY 상태를 벗어났습니다.")
            busy,grip=self._grip(deadline)
            if close:
                if not busy and grip:return
            else:
                sample=self._sample(since,deadline)
                if not busy and not grip and abs(sample.position-self.settings.open_joint_rad) <= self.settings.joint_tolerance_rad:return
            self.sleep(min(self.settings.poll_seconds,self._remaining(deadline)))

    def execute_step(self,step):
        if not self._lock.acquire(blocking=False):return OperationStatus(Code.BUSY,"드라이버 단계가 실행 중입니다.")
        try:
            key=(step.session_id,step.task_id,step.step_id)
            if key in self._completed:
                previous,status=self._completed[key]
                return status if previous==step else OperationStatus(Code.EVENT_CONFLICT,"같은 단계 ID의 내용이 다릅니다.")
            deadline=self.clock()+step.timeout_seconds
            checked=self.validate_step(step,deadline=deadline)
            if not checked.success:return checked
            self._command_attempted=False
            try:
                monitor_context = Context(step.task_id, step.step_id, step.operation, deadline)
                drawer_profile = {'OPEN_DRAWER': 'drawer_open', 'CLOSE_DRAWER': 'drawer_close'}.get(step.operation)
                for command in self.commands(step):
                    if command.kind == 'MOVE_LINE':
                        self._move(command, deadline, monitor_context=monitor_context,
                                   profile=drawer_profile if command.requires_grip else 'normal_motion',
                                   object_class='drawer_handle' if command.requires_grip else None)
                    else:self._gripper(command.kind=="GRIPPER_CLOSE",deadline)
                status=OperationStatus(Code.OK,"드라이버의 실제 도달·파지/개방 완료를 확인했습니다.")
            except Exception as exc:
                self._faulted=True
                stop_note=""
                if self._command_attempted:
                    try:
                        stop_note=self._request_stop()
                    except Exception:stop_note="; 정지 요청 결과 미확인"
                status=OperationStatus(Code.TIMEOUT if isinstance(exc,TimeoutError) else Code.STATE_UNKNOWN,
                    f"드라이버 완료 확인 실패: {exc}{stop_note}. 자동 재실행·그리퍼 해제하지 않습니다.")
            self._completed[key]=(step,status)
            return status
        finally:self._lock.release()
