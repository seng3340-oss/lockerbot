"""Guarded static-step bridge for ExecuteRobotStep. No ROS client or SDK is started.

A real backend must validate TF/IK/path/current state and await final completion.
Only named poses and drawer open/close are supported; object transfers stay blocked.
"""

from dataclasses import dataclass
import json
from pathlib import Path
import time
import threading
from typing import Protocol

from .demo_config import _object, _unique_pairs, _invalid_number
from .selection import Code, OperationStatus, SelectionError, require_text
from .teaching import RobotTeaching, TaughtPose, _coordinates


@dataclass(frozen=True)
class Workspace:
    frame_id: str | None
    minimum: tuple | None
    maximum: tuple | None
    confirmed: bool = False

    def validate(self, teaching, poses):
        if (self.confirmed is not True or self.minimum is None or self.maximum is None or not self.frame_id):
            raise SelectionError(Code.STATE_UNKNOWN,"실제 작업 범위를 확인·입력해야 합니다.")
        if self.frame_id != teaching.base_frame:
            raise SelectionError(Code.POSE_INVALID,"작업 범위와 티칭의 기준 좌표계가 다릅니다.")
        lower=_coordinates(list(self.minimum),3,"workspace.minimum")
        upper=_coordinates(list(self.maximum),3,"workspace.maximum")
        if any(lo >= hi for lo,hi in zip(lower,upper)):
            raise SelectionError(Code.INVALID_REQUEST,"작업 범위의 최솟값은 최댓값보다 작아야 합니다.")
        for pose in poses:
            if any(not lo <= value <= hi for value,lo,hi in zip(pose.position,lower,upper)):
                raise SelectionError(Code.POSE_INVALID,f"작업 범위 밖 티칭 좌표: {pose.name}")


@dataclass(frozen=True)
class ConnectionPolicy:
    execution_enabled: bool
    workspace: Workspace


def load_connection_policy(path):
    data=json.loads(Path(path).read_text(),object_pairs_hook=_unique_pairs,parse_constant=_invalid_number)
    _object(data,"connection",("schema_version","execution_enabled","workspace"),
            ("schema_version","execution_enabled","workspace"))
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("connection.schema_version은 1이어야 합니다.")
    if type(data["execution_enabled"]) is not bool:raise ValueError("execution_enabled는 bool이어야 합니다.")
    workspace=data["workspace"]
    fields=("frame_id","position_unit","min_position","max_position","confirmed")
    _object(workspace,"workspace",fields,fields)
    if workspace["position_unit"] != "m":raise ValueError("작업 범위 단위는 m이어야 합니다.")
    frame=workspace["frame_id"]
    if frame is not None:require_text(frame,"workspace.frame_id")
    if type(workspace["confirmed"]) is not bool:raise ValueError("workspace.confirmed는 bool이어야 합니다.")
    lower=_coordinates(workspace["min_position"],3,"workspace.min_position")
    upper=_coordinates(workspace["max_position"],3,"workspace.max_position")
    if lower is not None and upper is not None and any(lo >= hi for lo,hi in zip(lower,upper)):
        raise ValueError("작업 범위 최솟값은 최댓값보다 작아야 합니다.")
    return ConnectionPolicy(data["execution_enabled"],Workspace(frame,lower,upper,workspace["confirmed"]))


@dataclass(frozen=True)
class StaticRobotStep:
    session_id: str
    task_id: str
    step_id: str
    operation: str
    named_pose: str
    user_id: str
    target_location: str
    timeout_seconds: float
    poses: tuple[TaughtPose, ...]


class StaticRobotBackend(Protocol):
    base_frame: str
    tcp_frame: str

    def validate_step(self, step: StaticRobotStep) -> OperationStatus:
        """Read-only validation: authorization, current state, TF, IK and path."""
        ...

    def execute_step(self, step: StaticRobotStep) -> OperationStatus:
        """Execute and await final completion within step.timeout_seconds.

        OPEN/CLOSE need gripper control and linear motion between grasp poses.
        Failure/timeout must not be automatically retried by this backend.
        """
        ...


@dataclass(frozen=True)
class StepOutcome:
    step_id: str
    status: OperationStatus
    replayed: bool = False


@dataclass(frozen=True)
class ConnectionReport:
    status: OperationStatus
    started: bool
    blocked: bool
    steps: tuple[StepOutcome, ...] = ()


class GuardedRobotConnection:
    def __init__(self, teaching: RobotTeaching, policy: ConnectionPolicy, *, backend=None, clock=time.monotonic):
        self.teaching,self.policy,self.backend,self.clock=teaching,policy,backend,clock
        self._completed={}
        self._faulted=False
        self._lock=threading.Lock()

    def prepare(self, goal):
        for field in ("session_id","task_id","step_id","operation"):
            require_text(getattr(goal,field,None),field)
        timeout=getattr(goal,"timeout",None)
        sec,nanosec=getattr(timeout,"sec",None),getattr(timeout,"nanosec",None)
        if (type(sec) is not int or type(nanosec) is not int or sec < 0
                or not 0 <= nanosec < 1_000_000_000 or sec+nanosec == 0):
            raise SelectionError(Code.INVALID_REQUEST,"양수 ROS timeout이 필요합니다.")
        self.teaching.require(tuple(entry.name for entry in self.teaching.entries))
        if goal.operation == "MOVE_NAMED_POSE":
            name=getattr(goal,"named_pose",None);require_text(name,"named_pose")
            poses=self.teaching.require((name,))
            location=""
        elif goal.operation in ("OPEN_DRAWER","CLOSE_DRAWER"):
            require_text(getattr(goal,"user_id",None),"user_id")
            location=getattr(goal,"target_location",None);require_text(location,"target_location")
            poses=self.teaching.drawer_poses(location,opening=goal.operation=="OPEN_DRAWER")
            name=""
        else:
            raise SelectionError(Code.INVALID_REQUEST,"현재 연결부는 MOVE_NAMED_POSE·OPEN_DRAWER·CLOSE_DRAWER만 지원합니다.")
        self.policy.workspace.validate(self.teaching,poses)
        return StaticRobotStep(goal.session_id,goal.task_id,goal.step_id,goal.operation,name,
                               getattr(goal,"user_id",""),location,sec+nanosec/1_000_000_000,poses)

    def execute(self, goals):
        if not self._lock.acquire(blocking=False):
            return ConnectionReport(OperationStatus(Code.BUSY,"다른 로봇 단계가 실행 중입니다."),False,True)
        try:
            return self._execute(goals)
        finally:
            self._lock.release()

    def execute_goal(self, goal):
        """Adapter entry for an existing ExecuteRobotStep server's one-goal result."""
        return result_message(self.execute((goal,)))

    def _execute(self, goals):
        """Resolve and validate the ENTIRE batch before the FIRST driver call.

        Step-ID deduplication and the fault latch apply to this instance only.
        Restart must reconcile physical state in the actual executor/backend.
        """
        started=False;outcomes=[]
        try:
            prepared=tuple(self.prepare(goal) for goal in goals)
            keys=[(s.session_id,s.task_id,s.step_id) for s in prepared]
            if not prepared or len(set(keys)) != len(keys):
                raise SelectionError(Code.INVALID_REQUEST,"중복 없는 실행 단계가 필요합니다.")
            for key,step in zip(keys,prepared):
                if key in self._completed and self._completed[key][0] != step:
                    raise SelectionError(Code.EVENT_CONFLICT,"이미 사용한 단계 ID의 내용을 바꿀 수 없습니다.")
            if all(key in self._completed for key in keys):
                outcomes=[StepOutcome(step.step_id,self._completed[key][1],True) for key,step in zip(keys,prepared)]
                status=next((o.status for o in outcomes if not o.status.success),OperationStatus(Code.OK,"기존 단계 결과 확인"))
                return ConnectionReport(status,False,False,tuple(outcomes))
            if self._faulted:
                raise SelectionError(Code.STATE_UNKNOWN,"이전 실행 실패 상태입니다. 실물 상태 확인 전 새 동작을 차단합니다.")
            if self.policy.execution_enabled is not True or self.backend is None:
                raise SelectionError(Code.STATE_UNKNOWN,"로봇 실행이 비활성 상태이거나 실행부가 연결되지 않았습니다.")
            if (getattr(self.backend,"base_frame",None) != self.teaching.base_frame
                    or getattr(self.backend,"tcp_frame",None) != self.teaching.tcp_frame):
                raise SelectionError(Code.POSE_INVALID,"실행부의 기준 좌표계·TCP가 티칭과 일치하지 않습니다.")
            validate=getattr(self.backend,"validate_step",None)
            run=getattr(self.backend,"execute_step",None)
            if not callable(validate) or not callable(run):
                raise SelectionError(Code.STATE_UNKNOWN,"실행부의 경로 검사와 완료 대기 연결이 필요합니다.")
            for key,step in zip(keys,prepared):
                if key in self._completed:continue
                checked=validate(step)
                if not isinstance(checked,OperationStatus) or not checked.success:
                    code=checked.code if isinstance(checked,OperationStatus) else Code.STATE_UNKNOWN
                    raise SelectionError(code,"실행부의 TF·경로·현재 상태 검사 실패로 전체 동작을 차단합니다.")
            for key,step in zip(keys,prepared):
                if key in self._completed:
                    outcomes.append(StepOutcome(step.step_id,self._completed[key][1],True));continue
                started=True;begin=self.clock()
                try:
                    status=run(step)
                    if not isinstance(status,OperationStatus):
                        status=OperationStatus(Code.STATE_UNKNOWN,"실행 완료 응답을 확인하지 못했습니다.")
                    if self.clock()-begin > step.timeout_seconds:
                        status=OperationStatus(Code.TIMEOUT,"실행 완료 대기가 제한 시간을 초과했습니다. 자동 재실행하지 않습니다.")
                except Exception as exc:
                    status=OperationStatus(Code.STATE_UNKNOWN,f"실행 중 예외: {exc}. 자동 재실행하지 않습니다.")
                self._completed[key]=(step,status)
                outcomes.append(StepOutcome(step.step_id,status))
                if not status.success:
                    self._faulted=True
                    return ConnectionReport(status,True,False,tuple(outcomes))
            return ConnectionReport(OperationStatus(Code.OK,"실행부의 단계 완료 응답을 확인했습니다."),started,False,tuple(outcomes))
        except (SelectionError,ValueError,AttributeError,TypeError,OverflowError) as exc:
            code=exc.code if isinstance(exc,SelectionError) else Code.INVALID_REQUEST
            return ConnectionReport(OperationStatus(code,str(exc)),started,True,tuple(outcomes))
        except Exception as exc:
            return ConnectionReport(OperationStatus(Code.STATE_UNKNOWN,f"실행 전 검사 연결 오류: {exc}"),started,True,tuple(outcomes))


def result_message(report):
    """Existing ROS result for a static step only; no ItemResult is fabricated."""
    from lockerbot_interfaces.action import ExecuteRobotStep
    from .ros_adapter import _set_status
    result=ExecuteRobotStep.Result()
    _set_status(result.status,report.status)
    result.reached_pose_valid=False
    result.has_item_result=False
    return result
