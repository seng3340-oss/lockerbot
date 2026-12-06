"""이미 열린 관측 객체용 어댑터. 객체 생성/종료·그리퍼·서랍·DB 접근 없음."""
import time
import numpy as np
from .geometry import camera_pose, tcp_for_camera
from .types import Current, Feasibility
from .perception import capture_shared


class BorrowedBackend:
    """향후 관측 전용 현장 실행의 주입 경계. 기본 이동 검사는 미검증으로 반환한다.

    evaluate_route(candidate, current, now)는 모든 구간/탈출/장착물 근거를 포함한
    Feasibility를 반환해야 한다. move_checked(candidate, evidence, deadline)는 승인된
    관측 경로만 실행하며 정지/도착/예외 처리는 원래 소유자와 연결해야 한다.
    이 어댑터는 이전에 비활성화된 파지 간섭 검사를 연결하지 않는다.
    """
    offline = False

    def __init__(self, vision, robot, calibration, policy, *, phase, scene_change,
                 evaluate_route=None, move_checked=None, gripper_mask=None, gripper_source="", frame_metadata=None,
                 teaching=None,opening_mm=None,gripper_projection=None,sensor_observer=None):
        self.vision, self.robot, self.calibration, self.policy = vision, robot, calibration, policy
        self.phase, self.scene_change = phase, scene_change
        self.evaluate_route, self.move_checked = evaluate_route, move_checked
        self.gripper_mask, self.gripper_source = gripper_mask, gripper_source
        self.frame_metadata = frame_metadata
        self.scan_errors = []
        self.last_capture = None
        self.last_capture_diagnostics = {}
        self.teaching,self.opening_mm=teaching,opening_mm
        self.gripper_projection=gripper_projection
        self.sensor_observer=sensor_observer

    def current(self):
        # 측정 중 움직이는 상태를 '관측 중'으로 보고해서는 안 된다. phase는 소유자 상태 함수.
        self.robot.require_standby()
        flange = self.robot.flange()
        pose_at = time.monotonic()
        joints = tuple(self.robot.request("joints").pos)
        # 후속 관절 조회 때문에 오래된 flange 시각이 최신 시각으로 바뀌지 않게 한다.
        return Current(camera_pose(flange, self.calibration), joints, pose_at, self.phase())

    def evaluate(self, candidate, current, now):
        if self.evaluate_route is None:
            return Feasibility(current.joints, now, {}, "unverified borrowed backend",
                               "중간 경로/탈출/장착물 검사 콜백 미설정")
        return self.evaluate_route(candidate, current, now)

    def move(self, candidate, evidence, deadline):
        if self.phase() != "observing" or self.move_checked is None:
            raise RuntimeError("관측 전용 이동 콜백/상태 미설정")
        self.move_checked(candidate, evidence, deadline)
        if not getattr(self,"geometric_ranking",False):
            self.robot.require_standby()  # native 원본 MoveJ는 이미 도착/정지 확인을 수행한다.

    def capture(self, candidate, timeout):
        return self._capture(candidate,timeout,"grasp")

    def capture_overview(self,candidate,timeout):
        return self._capture(candidate,timeout,"overview")

    def _capture(self,candidate,timeout,purpose):
        from dataclasses import replace
        policy = replace(self.policy, capture_timeout_s=min(timeout, self.policy.capture_timeout_s))
        record = {}
        self.last_capture = None
        self.last_capture_diagnostics = {}
        self.robot.require_standby()
        try:
            frames, scan_error = capture_shared(self.vision, self.robot, self.calibration, policy,
                                               gripper_mask=self.gripper_mask, gripper_source=self.gripper_source, scan_record=record,
                                               teaching=self.teaching,purpose=purpose,opening_mm=self.opening_mm,
                                               gripper_projection=self.gripper_projection,sensor_observer=self.sensor_observer)
        finally:
            # 8프레임 미달/추론 시간 초과도 현재 시도의 진단을 보존한다.
            self.last_capture_diagnostics = record.get("diagnostics",{})
        if self.frame_metadata is not None:
            from copy import deepcopy
            original_sensor_metadata = tuple(deepcopy(frame.sensor_metadata) for frame in frames)
            updated = tuple(self.frame_metadata(frame) for frame in frames)
            for before, after, raw_metadata in zip(frames,updated,original_sensor_metadata):
                if (after.depth_mm is not before.depth_mm or after.rgb is not before.rgb or
                        after.detections is not before.detections or after.flange_pose != before.flange_pose or
                        after.frame_id != before.frame_id or after.intrinsics != before.intrinsics or
                        after.stationary != before.stationary or after.gripper_mask is not before.gripper_mask or
                        after.interpolated_mask is not before.interpolated_mask or
                        after.gripper_source != before.gripper_source):
                    raise ValueError("노출 시각 메타데이터 콜백이 원 RGB-D/검출/자세를 바꿨습니다.")
                if (after.raw_detections is not before.raw_detections or after.detection_decisions!=before.detection_decisions
                        or after.scan_settings!=before.scan_settings):
                    raise ValueError("노출 시각 콜백이 원본 검출/제외 사유/스캔 설정을 바꿨습니다.")
                native_stationary = (after.timestamp_source == "native_stationary_before_after_flange"
                                     and after.scan_settings.get("native_stationary_verified") is True
                                     and after.sensor_metadata.get("verification") == after.timestamp_source)
                if not after.timestamp_source or not (after.exposure_sync_verified or native_stationary):
                    raise ValueError("원본 정지 관측 또는 검증된 노출 시각 대응의 출처가 필요합니다.")
                if raw_metadata and (after.sensor_metadata != raw_metadata
                        or after.captured_at != before.captured_at or after.pose_at != before.pose_at
                        or after.capture_interval != before.capture_interval
                        or after.timestamp_source != before.timestamp_source):
                    raise ValueError("노출 시각 콜백이 실제 SDK 원자료/촬영 시각을 바꿨습니다.")
            frames = updated
            record["frames"] = frames
        from .handoff import SingleViewCapture
        self.last_capture = SingleViewCapture(**record)
        if scan_error:
            self.scan_errors.append({"candidate": candidate.candidate_id, "scan_error": scan_error})
        return frames

    def changed(self):
        return self.scene_change()


def check_existing_kinematics(robot, candidate, current, calibration, flange_tcp):
    """기존 v5의 IK/FK/관절 범위를 재사용하는 읽기 전용 부분 검사.

    이 반환값만으로 Feasibility를 통과시키지 못한다. 중간 경로/연속성/손목/케이블/
    다음 이동/복귀는 별도 근거가 필요하다. TCP 변환에는 실측 flange_tcp 전체를 받는다.
    """
    import warnings
    from scipy.spatial.transform import Rotation
    target = tcp_for_camera(candidate.camera_pose, calibration, flange_tcp)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        pose = [*target[:3, 3], *Rotation.from_matrix(target[:3, :3]).as_euler("ZYZ", degrees=True)]
    _, solution = robot.tcp()
    joints = np.asarray(robot.camera_target_joints(pose, np.asarray(current.joints), solution), float)
    if candidate.target_joints is None or not np.allclose(joints, candidate.target_joints, atol=1e-3):
        raise ValueError("후보 관절과 현재 자세에서 다시 구한 IK/FK 해가 다릅니다.")
    return {"ik": True, "fk": True, "joint_limits": True}
