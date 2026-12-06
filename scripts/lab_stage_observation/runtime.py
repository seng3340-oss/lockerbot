"""기존 HandoverRobot/LabVision을 빌리는 능동 관측 runtime.

장비 생성/종료, 파지, 그리퍼, 서랍, DB 호출은 없다. IK/FK 성공은 경로 안전이 아니다.
native 모드는 원본 카메라 이동의 IK/FK/관절 범위·출발/도착/정지 처리를 재사용한다.
swept/exit/tool을 검사했다고 표시하지 않는다. 설정을 생략한 기존 certified 모드는
현장 경로 증거와 SDK 노출-자세 대응 요구를 유지한다.
"""
import builtins
import math
import selectors
import sys
import time
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from .entry import ActiveEntryRuntime
from .geometry import camera_pose, different, pose_matrix, rigid, tcp_for_camera
from .types import Current, Feasibility, Intrinsics, Policy, BudgetExceeded


CHECK_SOURCES = {
    "ik": "HandoverRobot.camera_target_joints; 현재 arm/손목 해 재계산 및 후보 해 일치",
    "fk": "HandoverRobot.validate_view_target; grip TCP 목표와 controller FK 2 mm/1 deg 일치",
    "joint_limits": "기존 M0609_JOINT_MAX_DEG; start/via/target/exit 관절 전부 검사",
    "continuity": "실제 현재 관절부터 명시된 max_segment_joint_change_deg 이내; 각도 wrap으로 우회하지 않음",
    "wrist": "기존 WRIST_MARGIN_DEG; 모든 구간 J5의 180 deg 배수 접근/교차 배제",
    "swept_path": "같은 controller MoveJ 경로에 대한 현장 certificate + start/target/via/TCP/보정/개방 일치",
    "exit_path": "certificate의 target→exit 경로 증거 및 관절/손목/연속성 확인; 자동 복귀하지 않음",
    "tool_clearance": "같은 장착 camera/bracket/RG2/cable certificate; IK/FK로 대신하지 않음",
}


def _joints(value):
    if isinstance(value, (list, tuple)) and any(isinstance(v, (bool, np.bool_)) for v in value):
        raise ValueError("관절값에 참/거짓을 사용할 수 없습니다.")
    array = np.asarray(value, dtype=float)
    if array.shape != (6,) or not np.isfinite(array).all():
        raise ValueError("실제 관절 6개(deg)가 필요합니다.")
    return array


def _pose(matrix):
    matrix = rigid(matrix)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        return [*matrix[:3, 3], *Rotation.from_matrix(matrix[:3, :3]).as_euler("ZYZ", degrees=True)]


def _request_global_time(config):
    sync = config.get("sensor_sync", {})
    if not isinstance(sync, dict) or type(sync.get("request_global_time", True)) is not bool:
        raise ValueError("sensor_sync.request_global_time은 명시적인 true/false여야 합니다.")
    return sync.get("request_global_time", True)


def _modes(config):
    settings = config.get("runtime", {})
    if not isinstance(settings, dict):
        raise ValueError("runtime은 설정 object여야 합니다.")
    validation = settings.get("validation_mode", "certified")
    frames = settings.get("frame_metadata_mode", "sdk_exposure_pose_bracket")
    if validation not in ("native", "certified"):
        raise ValueError("runtime.validation_mode은 native/certified여야 합니다.")
    if frames not in ("native_stationary", "sdk_exposure_pose_bracket"):
        raise ValueError("runtime.frame_metadata_mode은 native_stationary/sdk_exposure_pose_bracket이어야 합니다.")
    return validation, frames


def requirements(config):
    """장비를 열지 않고 미설정 증거를 설명한다. 현장 검증 완료라는 뜻이 아니다."""
    settings = config.get("runtime", {})
    validation, _ = _modes(config)
    if validation == "native":
        return ()
    missing = []
    try:
        steps = _joints(settings.get("max_segment_joint_change_deg"))
        if np.any(steps <= 0):
            raise ValueError
    except (TypeError, ValueError):
        missing.append("runtime.max_segment_joint_change_deg: 현장 관측 구간별 허용 관절 변화 6개(deg)")
    if not settings.get("route_certificates"):
        missing.append("runtime.route_certificates: swept/exit/tool clearance의 현장 경로 검증 자료")
    return tuple(missing)


def validate_config(config):
    """현장 증거의 형식만 검사한다. 실제 경로·센서 검증과 구분한다."""
    missing = requirements(config)
    validation, frames = _modes(config)
    if frames == "sdk_exposure_pose_bracket":
        _request_global_time(config)
    if missing:
        raise ValueError("실물 관측 runtime 미설정: " + "; ".join(missing))
    if validation == "native":
        return config
    certificates = config["runtime"]["route_certificates"]
    if not isinstance(certificates, list):
        raise ValueError("runtime.route_certificates는 현장 경로 증거 목록이어야 합니다.")
    for evidence in certificates:
        try:
            if (evidence["verified"] is not True or not isinstance(evidence["source"], str)
                    or not evidence["source"].strip() or evidence["tcp_name"] != "grip"
                    or evidence["controller_path"] != "HandoverRobot.move_camera_view/MoveJ"
                    or not isinstance(evidence["candidate_id"], str)):
                raise ValueError
            for key in ("start_joints_deg", "target_joints_deg"):
                _joints(evidence[key])
            for key in ("via_joints_deg", "exit_joints_deg"):
                if not isinstance(evidence[key], list):
                    raise ValueError
                for vector in evidence[key]:
                    _joints(vector)
            if not evidence["exit_joints_deg"]:
                raise ValueError
            rigid(evidence["calibration_mm"])
            rigid(evidence["flange_tcp_mm"])
            if (not math.isfinite(float(evidence["opening_mm"])) or evidence["opening_mm"] < 0):
                raise ValueError
            for key in ("swept_path", "exit_path", "tool_clearance"):
                proof = evidence["checks"][key]
                if proof["verified"] is not True or not isinstance(proof["source"], str) or not proof["source"].strip():
                    raise ValueError
        except (KeyError, TypeError, ValueError):
            raise ValueError("runtime.route_certificates: 일치시킬 수 있는 경로/장착/검사별 현장 증거가 필요합니다.") from None
    return config


class ExistingRuntime:
    """생명주기를 소유하지 않는 콜백 묶음. config는 승인된 실물 좌표를 새로 만들지 않는다."""
    def __init__(self, config, *, clock=time.monotonic):
        self.config = config
        self.settings = config.get("runtime", {})
        self.clock = clock
        self.validation_mode, self.frame_metadata_mode = _modes(config)
        self.native = self.validation_mode == "native"
        self.request_global_time = (False if self.frame_metadata_mode == "native_stationary"
                                    else _request_global_time(config))

    def sensor_observer(self, context):
        if self.frame_metadata_mode == "native_stationary":
            return None
        # 옵션 지원/도메인/원본 metadata는 observer가 실제로 확인하고 scope 종료 시 복원한다.
        from .camera_metadata import SensorFrameObserver
        return SensorFrameObserver(context["vision"]._source, request_global_time=self.request_global_time)

    def phase(self, context):
        owner = context["motion"]
        if getattr(owner, "tray_in_hand", False) is True:
            return "grasping"
        if getattr(owner, "tray_execution_error", None) is not None:
            return "stopped"
        if not self.native:
            context["robot"].require_standby()
        return "observing"

    def scene_change(self, context):
        # 외부 재배치 이벤트가 있으면 보존한다. 이벤트 부재가 모든 사람 이동의 부재를 보증하지는 않는다.
        reason = getattr(context["motion"], "tray_scene_change_reason", "")
        if not isinstance(reason, str):
            raise ValueError("tray_scene_change_reason은 장면 변경 이유 문자열이어야 합니다.")
        return reason

    def intrinsics(self, context):
        source = context["vision"]._source
        intr = source.intr
        latest = getattr(source, "latest", None)
        if latest is not None and len(latest.shape) >= 2:
            height, width = latest.shape[:2]
        else:
            # 이미 열린 동일 pipeline의 profile만 읽는다. 프레임/카메라를 추가 생성하지 않는다.
            raw = getattr(source, "_source", source)
            profile = raw.pipe.get_active_profile().get_stream(raw.rs.stream.color).as_video_stream_profile()
            info = profile.get_intrinsics()
            width, height = info.width, info.height
            if not np.allclose([intr.fx, intr.fy, intr.cx, intr.cy],
                               [info.fx, info.fy, info.ppx, info.ppy], atol=1e-6):
                raise ValueError("현재 RGB profile과 기존 aligned-depth intrinsics가 다릅니다.")
        return Intrinsics(int(width), int(height), float(intr.fx), float(intr.fy), float(intr.cx), float(intr.cy))

    def flange_tcp(self, context):
        from lab_entry_vision import STATIONARY_MM, STATIONARY_DEG
        cache_key = "_stage_native_flange_tcp_mm"
        if self.native and cache_key in context:
            return rigid(context[cache_key]).copy()
        robot = context["robot"]
        robot.require_standby()
        if robot.request("tcp_name").info != "grip":
            raise ValueError("기존 실행기에서 grip TCP를 선택해야 합니다. runtime이 TCP를 변경하지 않습니다.")
        before = pose_matrix(robot.flange())
        tcp, _ = robot.tcp()
        after = pose_matrix(robot.flange())
        robot.require_standby()
        if different(before, after, STATIONARY_MM, STATIONARY_DEG):
            raise ValueError("TCP 측정 중 flange가 움직였습니다.")
        transform = rigid(np.linalg.inv(after) @ pose_matrix(tcp))
        if self.native:
            # 선택한 grip TCP는 해당 Session에서 고정이다. 전역/다음 Session에 재사용하지 않는다.
            context[cache_key] = transform.copy()
        return transform

    def _current(self, context):
        robot = context["robot"]
        robot.require_standby()
        flange = robot.flange()
        measured = self.clock()
        joints = tuple(_joints(robot.request("joints").pos))
        return Current(camera_pose(flange, context["calibration"]), joints, measured, self.phase(context))

    def _path_checks(self, route):
        from track_card_v2 import M0609_JOINT_MAX_DEG
        from track_card_v5 import WRIST_MARGIN_DEG
        vectors = [_joints(value) for value in route]
        checks = {"joint_limits": all(np.all(np.abs(q) <= M0609_JOINT_MAX_DEG) for q in vectors),
                  "continuity": False, "wrist": True}
        limits = self.settings.get("max_segment_joint_change_deg")
        try:
            limits = _joints(limits)
            checks["continuity"] = bool(np.all(limits > 0) and all(
                np.all(np.abs(b-a) <= limits) for a, b in zip(vectors, vectors[1:])))
        except (TypeError, ValueError):
            pass
        for a, b in zip(vectors, vectors[1:]):
            before, after = math.remainder(float(a[4]), 180.), math.remainder(float(b[4]), 180.)
            if (min(abs(before), abs(after)) < WRIST_MARGIN_DEG
                    or math.floor(a[4] / 180.) != math.floor(b[4] / 180.)):
                checks["wrist"] = False
        return checks

    def _certificate(self, candidate, current, transform, context):
        """현장 증거와 실제 경로의 동일성을 확인한다. 형상 안전을 새로 계산한 것은 아니다."""
        opening = self.config.get("gripper_occlusion", {}).get("opening_mm")
        for evidence in self.settings.get("route_certificates", ()):
            try:
                checks = evidence["checks"]
                if (evidence["candidate_id"] != candidate.candidate_id or evidence["verified"] is not True
                        or evidence["tcp_name"] != "grip" or not isinstance(evidence["source"], str)
                        or not evidence["source"].strip()
                        or evidence.get("controller_path") != "HandoverRobot.move_camera_view/MoveJ"
                        or not math.isclose(float(evidence["opening_mm"]), float(opening), abs_tol=1e-9)
                        or not np.allclose(rigid(evidence["calibration_mm"]), rigid(context["calibration"]), atol=1e-6)
                        or not np.allclose(rigid(evidence["flange_tcp_mm"]), transform, atol=1e-6)
                        or not np.allclose(_joints(evidence["start_joints_deg"]), current.joints, atol=1e-3)
                        or not np.allclose(_joints(evidence["target_joints_deg"]), candidate.target_joints, atol=1e-3)
                        or not np.array_equal(np.asarray(evidence["via_joints_deg"]), np.asarray(candidate.via_joints))):
                    continue
                for key in ("swept_path", "exit_path", "tool_clearance"):
                    if checks[key]["verified"] is not True or not isinstance(checks[key]["source"], str) or not checks[key]["source"].strip():
                        raise ValueError("검사별 현장 증거가 없습니다.")
                exit_route = [_joints(candidate.target_joints), *[_joints(q) for q in evidence["exit_joints_deg"]]]
                if len(exit_route) < 2 or not all(self._path_checks(exit_route).values()):
                    continue
                return evidence
            except (KeyError, TypeError, ValueError, IndexError):
                continue
        return None

    def evaluate_route(self, candidate, current, now, *, context):
        if self.native:
            return self._evaluate_native(candidate, current, context)
        from .borrowed import check_existing_kinematics
        checks = {key: False for key in CHECK_SOURCES}
        reasons = []
        transform = self.flange_tcp(context)
        try:
            checks.update(check_existing_kinematics(context["robot"], candidate, current,
                                                     context["calibration"], transform))
            route = [current.joints, *candidate.via_joints, candidate.target_joints]
            checks.update(self._path_checks(route))
            # 경유점 FK도 controller에서 계산하지만 기하 안전 증거로 사용하지 않는다.
            for joints in candidate.via_joints:
                pose_matrix(context["robot"].request("view_fk", pos=_joints(joints).tolist(), ref=0).conv_posx)
        except (ValueError, RuntimeError) as error:
            checks["fk"] = False
            reasons.append(str(error))
        evidence = self._certificate(candidate, current, transform, context)
        if evidence is None:
            reasons.append("MoveJ swept/exit/tool 경로의 일치하는 현장 검증 자료가 없습니다.")
        else:
            for key in ("swept_path", "exit_path", "tool_clearance"):
                checks[key] = True
        fresh = self._current(context)
        if (fresh.phase != "observing" or not np.allclose(fresh.joints, current.joints, atol=1e-3)
                or different(fresh.camera_pose, current.camera_pose, .5, .25)):
            checks["continuity"] = False
            reasons.append("검사 중 실제 시작 자세/상태가 바뀌었습니다.")
        source = "기존 IK/FK/관절 검사; geometry: " + ("unverified" if evidence is None else evidence["source"])
        return Feasibility(tuple(current.joints), self.clock(), checks, source, "; ".join(reasons),
                           candidate_id=candidate.candidate_id, start_camera_pose=current.camera_pose,
                           target_camera_pose=candidate.camera_pose, target_joints=candidate.target_joints,
                           via_joints=candidate.via_joints)

    def _native_destination(self, candidate, context):
        return _pose(tcp_for_camera(candidate.camera_pose, context["calibration"], self.flange_tcp(context)))

    def _evaluate_native(self, candidate, current, context):
        """선택 후 준비한 IK 해를 native FK로 확인한다. IK를 다시 풀지 않는다."""
        from track_card_v2 import PathRejected
        from track_card_v5 import view_joint_angles
        checks = dict.fromkeys(CHECK_SOURCES, False)
        reason = ""
        try:
            if self.phase(context) != "observing":
                raise ValueError("파지/정지 상태에서는 관측 이동을 평가하지 않습니다.")
            joints = view_joint_angles(candidate.target_joints)
            destination = self._native_destination(candidate, context)
            context["robot"].validate_view_target(joints, destination)
            checks.update(ik=True, fk=True, joint_limits=True)
        except (ValueError, PathRejected) as error:
            reason = str(error)
        return Feasibility(tuple(current.joints), self.clock(), checks,
            "native controller: upstream camera_target_joints + validate_view_target + view_joint_angles; "
            "swept/exit/tool clearance unverified", reason,
            candidate_id=candidate.candidate_id, start_camera_pose=current.camera_pose,
            target_camera_pose=candidate.camera_pose, target_joints=candidate.target_joints,
            via_joints=candidate.via_joints, validation_scope="native_controller")

    def move_checked(self, candidate, evidence, deadline, *, context):
        """승인된 경로만 기존 MoveJ로 실행한다. 실패 시 자동 복귀·해제는 없다."""
        if self.native:
            return self._move_native(candidate, evidence, deadline, context)
        from track_card_v5 import VIEW_JOINT_SPEED_DEG_S
        from track_card_v4 import ARRIVAL_CHECK_SECONDS
        policy = Policy(**self.config.get("policy", {}))
        if self.phase(context) != "observing":
            raise RuntimeError("관측 상태에서만 이동할 수 있습니다.")
        current = self._current(context)
        if (evidence.candidate_id != candidate.candidate_id
                or not np.allclose(current.joints, evidence.start_joints, atol=1e-3)
                or different(current.camera_pose, evidence.start_camera_pose, .5, .25)):
            raise RuntimeError("검사 이후 시작 자세/후보가 달라졌습니다.")
        renewed = self.evaluate_route(candidate, current, self.clock(), context=context)
        if not renewed.complete(current, self.clock(), policy.max_pose_skew_s, candidate):
            raise RuntimeError("관측 이동의 전체 경로 검증을 통과하지 못했습니다: " + renewed.reason)
        robot = context["robot"]
        route = [*candidate.via_joints, candidate.target_joints]
        previous = _joints(current.joints)
        budget = 0.
        for joints in route:
            target = _joints(joints)
            budget += max(15., float(np.max(np.abs(target-previous))) / VIEW_JOINT_SPEED_DEG_S + 10.) + ARRIVAL_CHECK_SECONDS
            previous = target
        if self.clock() + budget > deadline:
            raise TimeoutError("기존 동기 MoveJ/도착 확인 시간보다 남은 관측 시간이 짧습니다.")
        for joints in route:
            if self.phase(context) != "observing" or self.clock() >= deadline:
                raise RuntimeError("관측 상태/이동 기한이 바뀌었습니다. 자동 복귀하지 않습니다.")
            destination = list(robot.request("view_fk", pos=_joints(joints).tolist(), ref=0).conv_posx)
            start, _ = robot.tcp()
            key = tuple(destination)
            saved = robot.view_joints.get(key)
            robot.view_joints[key] = _joints(joints).tolist()
            try:
                # 속도/가속도/IK/FK/상태·도착 확인은 원본 HandoverRobot 구현을 사용한다.
                robot.move_camera_view(start, destination)
            finally:
                if saved is None:
                    robot.view_joints.pop(key, None)
                else:
                    robot.view_joints[key] = saved
            robot.require_standby()

    def _move_native(self, candidate, evidence, deadline, context):
        """최종 상태/출발/FK/이동/도착/정지는 원본 move_camera_view 한 경로에 맡긴다."""
        from track_card_v5 import view_joint_angles
        if (evidence.validation_scope != "native_controller"
                or evidence.candidate_id != candidate.candidate_id):
            raise RuntimeError("선택한 native 후보와 이동 증거가 다릅니다.")
        robot = context["robot"]
        target = view_joint_angles(candidate.target_joints)
        destination = self._native_destination(candidate, context)
        route = [(view_joint_angles(q), None) for q in candidate.via_joints] + [(target, destination)]
        for joints, pose in route:
            if self.phase(context) != "observing":
                raise RuntimeError("파지/정지 상태에서 관측 이동을 시작하지 않습니다.")
            if self.clock() >= deadline:
                raise BudgetExceeded("전체 관측 기한 뒤 새 이동을 시작하지 않습니다.")
            if pose is None:
                pose = list(robot.request("view_fk", pos=joints.tolist(), ref=0).conv_posx)
            start, _ = robot.tcp()
            if self.clock() >= deadline:
                raise BudgetExceeded("현재 자세 조회 중 전체 관측 기한에 도달했습니다.")
            key = tuple(pose)
            saved = robot.view_joints.get(key)
            robot.view_joints[key] = joints.tolist()
            try:
                robot.move_camera_view(start, pose)
            finally:
                if saved is None:
                    robot.view_joints.pop(key, None)
                else:
                    robot.view_joints[key] = saved

    def frame_metadata(self, frame, *, context):
        if self.frame_metadata_mode == "native_stationary":
            source = "native_stationary_before_after_flange"
            if (frame.stationary is not True or frame.timestamp_source != source
                    or frame.scan_settings.get("native_stationary_verified") is not True
                    or frame.sensor_metadata.get("verification") != source):
                raise ValueError("원본 scan_items의 전후 flange 정지 관측 자료가 필요합니다.")
            return frame  # SDK exposure_sync_verified를 True로 바꾸지 않는다.
        metadata = getattr(frame, "sensor_metadata", None)
        if (frame.exposure_sync_verified is not True or not frame.timestamp_source
                or frame.timestamp_source == "host_read_interval_or_unspecified"
                or not isinstance(metadata, dict)
                or metadata.get("verification") != "sdk_exposure_pose_bracket"
                or metadata.get("time_domain") != "global_time"
                or not {"color", "depth"} <= metadata.get("streams", {}).keys()):
            raise ValueError("동일 SDK RGB-D 노출 시각과 정지 flange 대응이 검증되지 않았습니다.")
        return frame

    def live_preflight(self, context):
        """초기 이동 전에 열린 자원을 검사한다. SDK clock 옵션 요청은 scope 안에서만 한다."""
        if self.native and self.phase(context) != "observing":
            raise RuntimeError("파지/정지 상태에서는 관측 준비를 시작하지 않습니다.")
        if not self.native:
            self.phase(context)
        transform = self.flange_tcp(context)
        intrinsics = self.intrinsics(context)
        if self.frame_metadata_mode == "native_stationary" and self.native:
            return {"flange_tcp_mm": transform, "intrinsics": intrinsics,
                    "sensor": {"source": "native scan_items before/after flange checks at capture",
                               "sdk_exposure_sync_verified": False, "native_stationary_check_pending": True},
                    "validation_mode": "native", "physical_path_validated": False,
                    "source": "existing open robot/vision native setup; no SDK probe/motion/gripper/drawer/DB"}
        opening = self.config.get("gripper_occlusion", {}).get("opening_mm")
        for evidence in self.settings.get("route_certificates", ()):
            if (not np.allclose(rigid(evidence["flange_tcp_mm"]), transform, atol=1e-6)
                    or not np.allclose(rigid(evidence["calibration_mm"]), rigid(context["calibration"]), atol=1e-6)
                    or not math.isclose(float(evidence["opening_mm"]), float(opening), abs_tol=1e-9)):
                raise ValueError("현장 경로 증거의 TCP/hand-eye/관측 개방 폭이 실제 호출부와 다릅니다.")
        if self.frame_metadata_mode == "native_stationary":
            return {"flange_tcp_mm": transform, "intrinsics": intrinsics,
                    "sensor": {"source": "native scan_items stationary checks; SDK exposure unverified"},
                    "source": "existing open robot/vision; native stationary frame mode; no SDK probe"}
        observer = self.sensor_observer(context)
        policy = Policy(**self.config.get("policy", {}))
        report = observer.probe(context["robot"], timeout_s=min(2., policy.capture_timeout_s),
                                max_pose_skew_s=policy.max_pose_skew_s)
        return {"flange_tcp_mm": transform, "intrinsics": intrinsics,
                "sensor": report, "source": "existing open robot/vision; scoped SDK clock option; no motion/gripper/drawer/DB"}

    def wait_rearrangement(self, reason, *, timeout, dialog):
        """기존 대화 객체로 안내하되 무제한 input fallback은 호출하지 않는다."""
        if not math.isfinite(timeout) or timeout <= 0:
            return "timeout"
        deadline = self.clock() + timeout
        dialog.say(f"{reason} 물품을 다시 배치한 뒤 네 또는 취소를 입력해 주세요.")
        if getattr(dialog, "typed", False) is not True or getattr(dialog, "input_fn", None) is not builtins.input:
            return "input_error"  # native hear는 microphone 실패 시 무제한 input으로 전환한다.
        try:
            with selectors.DefaultSelector() as selector:
                selector.register(sys.stdin, selectors.EVENT_READ)
                remaining = deadline - self.clock()
                if remaining <= 0 or not selector.select(remaining):
                    return "timeout"
                text = sys.stdin.readline().strip().lower()
        except (OSError, ValueError):
            return "input_error"
        if text in ("네", "예", "응", "yes", "y", "확인", "완료"):
            return "confirmed"
        return "cancelled" if text in ("취소", "중단", "아니요", "no", "n", "cancel", "q") else "input_error"


def build(config):
    """MODULE:FACTORY entry. import/build는 장비·센서·DB와 연결하지 않는다."""
    validate_config(config)
    runtime = ExistingRuntime(config)
    from .eventlog import build_event_writer_factory
    writer_factory = build_event_writer_factory(config)
    settings = config.get("runtime", {})
    return ActiveEntryRuntime(config, runtime.phase, runtime.scene_change, runtime.evaluate_route,
        runtime.move_checked, runtime.frame_metadata, runtime.intrinsics, runtime.flange_tcp,
        runtime.wait_rearrangement, settings.get("calibration_source", "caller calibration loaded by main"),
        teaching_source=settings.get("teaching_source", "main caller teaching"),
        writer_factory=writer_factory, sensor_observer_factory=runtime.sensor_observer, live_preflight=runtime.live_preflight)
