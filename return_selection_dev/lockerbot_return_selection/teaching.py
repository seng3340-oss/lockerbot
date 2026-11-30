"""Fixed teaching poses and a fail-closed boundary; no robot client is created.

All poses describe the configured TCP in the configured robot base frame.
Teaching data never replaces current object observations or a motion planner.
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re

from .demo_config import _object, _text, _unique_pairs, _invalid_number
from .locations import drawer_details
from .selection import Code, OperationStatus, SelectionError


HANDLE_ROLES = ("closed_approach", "closed_grasp", "open_grasp", "open_approach")
STATION_ROLES = ("approach", "place", "retreat")


def camera_name(location, angle):
    details = drawer_details(location)
    if details["drawer_level"] is None or type(angle) is not int or angle not in (0,45,60):
        raise SelectionError(Code.INVALID_REQUEST,"명시적 서랍 층과 관측 자세 0·45·60이 필요합니다.")
    return f"camera_{details['drawer_id']}_level_{details['drawer_level']}_view_{angle}"


def handle_name(location, role):
    details = drawer_details(location)
    if details["drawer_level"] is None or role not in HANDLE_ROLES:
        raise SelectionError(Code.INVALID_REQUEST,"알 수 없는 서랍 손잡이 자세입니다.")
    return f"handle_{details['drawer_id']}_level_{details['drawer_level']}_{role}"


def station_name(location, role):
    if not isinstance(location,str) or not re.fullmatch(r"(?:tray|buffer|badge-slot):[A-Za-z0-9_-]+",location) or role not in STATION_ROLES:
        raise SelectionError(Code.INVALID_REQUEST,"알 수 없는 트레이·임시 적치·카드 홀더 자세입니다.")
    return f"{location.replace(':','_')}_{role}"


@dataclass(frozen=True)
class TeachingEntry:
    name: str
    config_field: str
    position: tuple | None
    orientation: tuple | None
    taught: bool

    @property
    def ready(self):
        return self.taught and self.position is not None and self.orientation is not None


@dataclass(frozen=True)
class TaughtPose:
    name: str
    frame_id: str
    tcp_frame: str
    position: tuple
    orientation: tuple


@dataclass(frozen=True)
class RobotTeaching:
    path: Path
    base_frame: str | None
    tcp_frame: str | None
    entries: tuple[TeachingEntry, ...]
    drawer_locations: tuple[str, ...]
    station_locations: tuple[str, ...]

    def missing(self, names=None):
        selected = tuple(e.name for e in self.entries) if names is None else tuple(dict.fromkeys(names))
        by_name = {e.name:e for e in self.entries}
        unknown = set(selected)-set(by_name)
        if unknown:
            raise SelectionError(Code.INVALID_REQUEST,"설정에 없는 티칭 자세: "+", ".join(sorted(unknown)))
        issues = []
        if self.base_frame is None:issues.append({"field":"base_frame","message":"실제 로봇 기준 좌표계가 필요합니다."})
        if self.tcp_frame is None:issues.append({"field":"tcp_frame","message":"실제 툴 기준점(TCP) 좌표계가 필요합니다."})
        for name in selected:
            entry = by_name[name]
            if not entry.ready:
                issues.append({"field":entry.config_field,"name":name,
                               "message":"티칭한 position·orientation과 taught=true 확인이 필요합니다."})
        return tuple(issues)

    def require(self, names):
        selected = tuple(dict.fromkeys(names))
        missing = self.missing(selected)
        if missing:
            raise SelectionError(Code.STATE_UNKNOWN,"티칭 미완료로 로봇 요청을 차단했습니다: "+
                                 ", ".join(issue["field"] for issue in missing))
        by_name = {e.name:e for e in self.entries}
        return tuple(TaughtPose(name,self.base_frame,self.tcp_frame,by_name[name].position,by_name[name].orientation)
                     for name in selected)

    def camera_pose(self, location, angle):
        return self.require((camera_name(location,angle),))[0]

    def drawer_poses(self, location, *, opening):
        if type(opening) is not bool:
            raise SelectionError(Code.INVALID_REQUEST,"opening은 bool이어야 합니다.")
        roles = HANDLE_ROLES if opening else tuple(reversed(HANDLE_ROLES))
        return self.require(tuple(handle_name(location,role) for role in roles))

    def station_poses(self, location):
        return self.require(tuple(station_name(location,role) for role in STATION_ROLES))

    def require_return_workflow(self, locations, *, tray, temporary, angles=(45,60)):
        """Preflight every static pose before the FIRST step of a drawer task."""
        names = []
        for location in dict.fromkeys(locations):
            names.extend(handle_name(location,role) for role in HANDLE_ROLES)
            names.extend(camera_name(location,angle) for angle in dict.fromkeys((0,*angles)))
        for location in (tray,temporary):
            names.extend(station_name(location,role) for role in STATION_ROLES)
        return self.require(names)

    def dispatch(self, names, move_to_pose, *, validate_pose=None):
        """Optional integration hook; preflight the WHOLE batch before callbacks.

        Caller supplies the actual driver later. Tests only supply recording fakes.
        No callback is called when any required teaching datum is absent.
        """
        # Motion activation is stricter than individual read-only pose lookup:
        # a partially taught installation must never reach a driver callback.
        self.require(tuple(entry.name for entry in self.entries))
        poses = self.require(names)
        if not callable(validate_pose):
            raise SelectionError(Code.STATE_UNKNOWN,"로봇 실행부의 작업 범위·TF·경로 검사 연결이 필요합니다.")
        if not callable(move_to_pose):
            raise SelectionError(Code.INVALID_REQUEST,"로봇 이동 연결이 필요합니다.")
        for pose in poses:
            checked = validate_pose(pose)
            if not isinstance(checked,OperationStatus) or not checked.success:
                code = checked.code if isinstance(checked,OperationStatus) else Code.STATE_UNKNOWN
                raise SelectionError(code,"로봇 실행 전 자세 검사에 실패했습니다.")
        results = []
        for pose in poses:
            result = move_to_pose(pose)
            if not isinstance(result,OperationStatus):
                raise SelectionError(Code.STATE_UNKNOWN,"이동 완료 응답이 OperationStatus가 아닙니다.")
            results.append(result)
            if not result.success:break
        return tuple(results)


def _coordinates(value, size, field):
    if value is None:return None
    try:
        valid = isinstance(value,list) and len(value) == size and all(
            type(n) in (int,float) and math.isfinite(n) for n in value)
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError(f"{field}: 유한한 숫자 {size}개 배열이 필요합니다.")
    if size == 4 and not math.isclose(sum(n*n for n in value),1.0,abs_tol=1e-5):
        raise ValueError(f"{field}: 단위 쿼터니언(x,y,z,w)이 필요합니다. 각도를 직접 넣지 마세요.")
    return tuple(float(n) for n in value)


def load_teaching(path):
    path = Path(path).expanduser().resolve()
    data = json.loads(path.read_text(),object_pairs_hook=_unique_pairs,parse_constant=_invalid_number)
    fields = ("schema_version","units","base_frame","tcp_frame","drawers","stations")
    _object(data,"teaching",fields,fields)
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("schema_version은 1이어야 합니다.")
    if data["units"] != {"position":"m","orientation":"quaternion_xyzw"}:
        raise ValueError("좌표 단위는 m, 자세는 quaternion_xyzw로 명시해야 합니다.")
    for field in ("base_frame","tcp_frame"):
        value = data[field]
        if value is not None:
            _text(value,field)
            if (value != value.strip() or value.startswith("/") or any(
                    part.startswith(("mock_","sim_","synthetic_")) for part in value.split("/"))):
                raise ValueError(f"{field}: 임시 좌표계가 아닌 실제 로봇 좌표계가 필요합니다.")
    if data["base_frame"] is not None and data["base_frame"] == data["tcp_frame"]:
        raise ValueError("로봇 기준 좌표계와 TCP 좌표계는 구분해야 합니다.")
    if not isinstance(data["drawers"],dict) or not data["drawers"]:
        raise ValueError("drawers에는 1층·2층 서랍 설정이 필요합니다.")
    entries,levels,drawer_ids = [],set(),set()

    def add(name,field,value):
        if value is None:
            entries.append(TeachingEntry(name,field,None,None,False));return
        _object(value,field,("position","orientation","taught"),("position","orientation","taught"))
        if type(value["taught"]) is not bool:raise ValueError(f"{field}.taught는 bool이어야 합니다.")
        entries.append(TeachingEntry(name,field,_coordinates(value["position"],3,field+".position"),
                                     _coordinates(value["orientation"],4,field+".orientation"),value["taught"]))

    for location,drawer in data["drawers"].items():
        details = drawer_details(location)
        if details["drawer_level"] is None:raise ValueError("서랍 위치에 1·2층을 명시하세요.")
        levels.add(details["drawer_level"]);drawer_ids.add(details["drawer_id"])
        _object(drawer,location,("handle","observation"),("handle","observation"))
        _object(drawer["handle"],location+".handle",HANDLE_ROLES,HANDLE_ROLES)
        _object(drawer["observation"],location+".observation",("0","45","60"),("0","45","60"))
        for role,value in drawer["handle"].items():
            add(handle_name(location,role),f"drawers.{location}.handle.{role}",value)
        for angle,value in drawer["observation"].items():
            add(camera_name(location,int(angle)),f"drawers.{location}.observation.{angle}",value)
    if levels != {1,2} or len(drawer_ids) != 1 or len(data["drawers"]) != 2:
        raise ValueError("한 서랍장의 1층·2층을 각각 설정하세요.")
    if not isinstance(data["stations"],dict) or not data["stations"]:
        raise ValueError("트레이와 임시 적치 위치가 필요합니다.")
    kinds=set()
    for location,station in data["stations"].items():
        station_name(location,"place")  # Validate the identifier before parsing.
        kinds.add(location.split(":")[0])
        _object(station,location,STATION_ROLES,STATION_ROLES)
        for role,value in station.items():add(station_name(location,role),f"stations.{location}.{role}",value)
    if not {"tray","buffer"} <= kinds or not kinds <= {"tray","buffer","badge-slot"}:
        raise ValueError("트레이와 임시 적치 위치를 설정하고 카드 홀더는 badge-slot:<ID>로 지정하세요.")
    return RobotTeaching(path,data["base_frame"],data["tcp_frame"],tuple(entries),tuple(data["drawers"]),tuple(data["stations"]))


class TaughtCameraInput:
    """Future camera bridge: no guessed/default pose may reach the move callback."""

    def __init__(self, teaching, perception_input, move_to_pose, *, validate_pose=None):
        self.teaching,self.perception_input,self.move_to_pose = teaching,perception_input,move_to_pose
        self.validate_pose = validate_pose

    def select_view(self, location_id, angle_degrees, *, now):
        try:
            results = self.teaching.dispatch((camera_name(location_id,angle_degrees),),self.move_to_pose,
                                            validate_pose=self.validate_pose)
            return results[0]
        except SelectionError as exc:
            return OperationStatus(exc.code,str(exc))

    def scan(self, *args, **kwargs):
        return self.perception_input.scan(*args,**kwargs)
