"""카드를 보면 RG2를 닫기 시작하고 한 번 접근한 뒤, 1.5초 후 복귀한다."""

import argparse
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .track_card import (
    MAX_FRAME_AGE,
    Robot,
    angular_error,
    depth_status,
    load_calibration,
    matching_cards,
    rotation_angles,
    rotation_target,
    transform_points,
    upper_grasp_point,
)

# grip은 티칭펜던트에서 닫힌 RG2의 손끝으로 설정해 둔 TCP다.
GRIP_TCP_NAME = "grip"
TIP_GAP_MM = 30.0
MAX_TRAVEL_MM = 300.0
# MoveL은 직선 속도(mm/s)와 회전 속도(deg/s)를 따로 받는다.
APPROACH_SPEED = 85.0
RETURN_SPEED = 105.0
ROTATION_SPEED = 20.0
ACCELERATION = (70.0, 20.0)
HOLD_SECONDS = 1.5
STABILITY_MM = 8.0
NEXT_TARGET_SHIFT_MM = 30.0
# M0609 모델이 허용하는 최대 회전 범위. 현장 안전 설정은 더 좁을 수 있다.
M0609_JOINT_MAX_DEG = np.array([360.0, 360.0, 150.0, 360.0, 360.0, 360.0])


def approach_pose(home, target):
    """시작 위치에서 카드 쪽을 향하고, 간격과 최대 이동량을 지키는 자세를 만든다."""
    target = np.asarray(target, dtype=float)
    direction = target - home[:3]
    distance = np.linalg.norm(direction)
    travel = min(distance - TIP_GAP_MM, MAX_TRAVEL_MM)
    if not np.isfinite(travel) or travel < 5:
        return None

    aimed = rotation_target(home, target)
    if aimed is None:
        return None

    xyz = np.asarray(home[:3]) + (direction / distance) * travel
    return [*xyz, *aimed[3:]]


class PathRejected(RuntimeError):
    """현재 카드 위치로 갈 수 없지만 새 위치에서는 다시 시도할 수 있다."""


class UnexpectedStartPose(RuntimeError):
    """경로 검사에서 시작할 자세와 실제 TCP 자세가 일치하지 않는다."""


# 그리퍼가 busy로 거절하면 이 간격으로 이 시간까지 다시 보낸다.
GRIPPER_BUSY_REASON = "Gripper busy"
GRIPPER_BUSY_RETRY_INTERVAL = 0.1  # s
GRIPPER_BUSY_RETRY_SECONDS = 3.0  # s

class ApproachRobot(Robot):
    def __init__(self, prefix):
        from dsr_msgs2.srv import GetCurrentTcp, GetRobotState, SetCurrentTcp, SetRobotMode
        from onrobot_rg_msgs.srv import SetCommand

        super().__init__(prefix, allow_motion=True)
        services = {
            "state": (GetRobotState, f"{prefix}/system/get_robot_state"),
            "manual": (SetRobotMode, f"{prefix}/system/set_robot_mode"),
            "tcp_name": (GetCurrentTcp, f"{prefix}/tcp/get_current_tcp"),
            "set_tcp": (SetCurrentTcp, f"{prefix}/tcp/set_current_tcp"),
            "gripper": (SetCommand, "/onrobot/sendCommand"),
        }
        try:
            for key, (service, path) in services.items():
                client = self.node.create_client(service, path)
                if not client.wait_for_service(timeout_sec=3):
                    raise RuntimeError(f"서비스에 연결하지 못했어. {path}")
                self.client[key] = client, service
        except BaseException:
            self.close()
            raise

    def require_standby(self):
        # 직접교시로 팔을 손으로 움직이는 중에는 자동 명령을 시작하지 않는다.
        if self.request("state").robot_state != 1:
            raise RuntimeError("로봇이 대기 상태가 아니야. 움직임이 멈춘 상태에서 다시 시작해.")

    def select_grip_tcp(self):
        if self.request("tcp_name").info != GRIP_TCP_NAME:
            self.request("set_tcp", name=GRIP_TCP_NAME)
            if self.request("tcp_name").info != GRIP_TCP_NAME:
                raise RuntimeError("티칭펜던트의 grip TCP를 활성화할 수 없어.")
        print("[TCP] 손끝 기준 grip 사용.", flush=True)

    def gripper(self, command):
        # o는 열기, c는 닫기다. 서비스 응답은 명령 전달을 뜻한다.
        # 드라이버는 직전 명령을 처리하는 동안(busy) 새 명령을 거절한다. busy 거절만 잠시 뒤 다시 보내고,
        # safety 등 다른 거절은 그대로 멈춘다.
        deadline = time.monotonic() + GRIPPER_BUSY_RETRY_SECONDS
        retries = 0
        while True:
            try:
                response = self.request("gripper", timeout=2, command=command)
                break
            except RuntimeError as error:
                if GRIPPER_BUSY_REASON in str(error) and time.monotonic() < deadline:
                    retries += 1
                    time.sleep(GRIPPER_BUSY_RETRY_INTERVAL)
                    continue
                print(f"[그리퍼] 명령 {command!r} 실패" + (f"(busy 재시도 {retries}회 후)" if retries else "")
                      + f": {error}", flush=True)
                raise
        print(f"[그리퍼] 명령 {command!r} 수락" + (f"(busy 재시도 {retries}회)" if retries else "")
              + f": {response.message or '-'}", flush=True)
        return response

    def check_path(self, expected_start, destination, deadline):
        return self.check_segments(expected_start, (destination,), deadline)

    def require_path_start(self, expected_start):
        self.require_standby()
        current, solution = self.tcp()
        offset_mm = math.dist(current[:3], expected_start[:3])
        angle_deg = angular_error(current, expected_start)
        if offset_mm > 2.0 or angle_deg > 1.0:
            expected_xyz = ", ".join(f"{point:.2f}" for point in expected_start[:3])
            actual_xyz = ", ".join(f"{point:.2f}" for point in current[:3])
            raise UnexpectedStartPose(
                f"실제 grip TCP가 경로의 출발 자세와 달라. "
                f"위치 차이 {offset_mm:.2f} mm (허용 2 mm), "
                f"회전 차이 {angle_deg:.2f}° (허용 1°). "
                f"예상 XYZ ({expected_xyz}), 실제 XYZ ({actual_xyz}) mm."
            )
        return current, solution

    def check_segments(
        self, expected_start, destinations, deadline, *,
        j6_ccw_segments=0, joint_step_limit_deg=12.0, wrist_margin_deg=None,
    ):
        """같은 관절 구성으로 직선 이동 경로들을 차례대로 검사한다."""
        current, solution = self.require_path_start(expected_start)
        previous = np.asarray(self.request("joints").pos, dtype=float)
        if previous.shape != (6,) or not np.isfinite(previous).all():
            raise RuntimeError("실제 관절각을 읽지 못했어.")

        starting_j6 = previous[5]
        for segment, destination in enumerate(destinations, start=1):
            # 약 20 mm 또는 2°마다 역기구학을 검사한다. 이 점들은 이동 명령으로 보내지 않는다.
            travel = math.dist(current[:3], destination[:3])
            turn = angular_error(current, destination)
            count = max(1, math.ceil(travel / 20), math.ceil(turn / 2))
            start, end = Rotation.from_euler("ZYZ", [current[3:], destination[3:]], degrees=True)
            rotation_delta = (start.inv() * end).as_rotvec()
            xyz_start = np.asarray(current[:3])
            xyz_delta = np.asarray(destination[:3]) - xyz_start
            for index in range(1, count + 1):
                if time.monotonic() > deadline:
                    return False
                fraction = index / count
                rotation = start * Rotation.from_rotvec(rotation_delta * fraction)
                point = [*(xyz_start + xyz_delta * fraction), *rotation_angles(rotation)]
                if index == count:
                    point = destination
                step_label = f"구간 {segment}, 경로 {index}/{count}"
                response = self.request("ik", pos=point, sol_space=solution, ref=0)
                if response is None:
                    raise PathRejected(f"{step_label}: 유효한 IK 해가 없어.")
                joints = np.asarray(response.conv_posj, dtype=float)
                if joints.shape != (6,) or not np.isfinite(joints).all():
                    raise PathRejected(f"{step_label}: IK 응답의 각도 값이 유효하지 않아.")

                # 드라이버가 성공 응답에 비정상적인 계산값을 담아 보낼 수 있다.
                # 실제 관절 이동량을 계산하기 전에 모델 범위 밖의 해를 제외한다.
                exceeded = np.flatnonzero(np.abs(joints) > M0609_JOINT_MAX_DEG)
                if exceeded.size:
                    axis = int(exceeded[0])
                    raise PathRejected(
                        f"{step_label}: 유효한 IK 해가 없어 "
                        f"(J{axis + 1} 계산값 {joints[axis]:.1f}°가 모델 범위 밖)."
                    )

                # J4·J6의 IK 값은 ±180°에서 부호가 바뀔 수 있다.
                # 직전 값과 이어지는 각도로 바꾸고 모델의 실제 범위를 확인한다.
                for axis in (3, 5):
                    reported = joints[axis]
                    if -180.0 <= reported <= 180.0:
                        step = math.remainder(reported - previous[axis], 360.0)
                        joints[axis] = previous[axis] + step
                    limit = M0609_JOINT_MAX_DEG[axis]
                    if abs(joints[axis]) > limit:
                        raise PathRejected(
                            f"{step_label}: J{axis + 1} 연속 각도 {joints[axis]:.1f}°가 "
                            f"±{limit:.0f}° 범위를 벗어나."
                        )

                # 버전 4의 잡으러 가는 구간에서는 시작값보다 시계 방향으로 감지 않는다.
                # 2도 여유는 역기구학 값과 현재 관절각의 작은 차이를 허용한다.
                if segment <= j6_ccw_segments and joints[5] > starting_j6 + 2.0:
                    raise PathRejected(
                        f"{step_label}: J6가 시작각보다 시계 방향으로 돌아가 "
                        f"({starting_j6:.1f}° → {joints[5]:.1f}°)."
                    )

                if wrist_margin_deg is not None:
                    before = math.remainder(previous[4], 180.0)
                    after = math.remainder(joints[4], 180.0)
                    if (min(abs(before), abs(after)) < wrist_margin_deg
                            or math.floor(previous[4] / 180.0) != math.floor(joints[4] / 180.0)):
                        raise PathRejected(
                            f"{step_label}: J5 {previous[4]:.1f}° → {joints[4]:.1f}°. "
                            "손목 특이점에 가까워 직선 이동을 보류했어."
                        )
                if joint_step_limit_deg is not None:
                    changes = np.abs(joints - previous)
                    largest = int(np.argmax(changes))
                    if changes[largest] > joint_step_limit_deg:
                        raise PathRejected(
                            f"구간 {segment}, 경로 {index}/{count}: J{largest + 1} 예상 변화 "
                            f"{changes[largest]:.3f}° (검사 기준 {joint_step_limit_deg:g}°, "
                            f"{previous[largest]:.1f}° → {joints[largest]:.1f}°, "
                            f"J5 {previous[4]:.1f}° → {joints[4]:.1f}°)."
                        )
                previous = joints
            current = destination
        return time.monotonic() <= deadline

    def move(self, destination, *, speed_mm_s, timeout=15):
        started = time.monotonic()
        print(f"[MoveL] 속도 지령 {speed_mm_s:.0f} mm/s. 이동 시작.", flush=True)
        self.request(
            "move",
            timeout=timeout,
            pos=destination,
            vel=[speed_mm_s, ROTATION_SPEED],
            acc=list(ACCELERATION),
            radius=0.0,
            ref=0,
            mode=0,
            blend_type=0,
            sync_type=0,
        )
        elapsed = time.monotonic() - started
        print(f"[MoveL] 이동 완료. {elapsed:.2f}초.", flush=True)


class CardCycle:
    """시작 자세 → 접근 완료 → 시작 자세 복귀 순서로 관리한다."""

    def __init__(self, robot):
        self.robot = robot
        print("[로봇] 대기 상태 확인 및 수동 모드 전환 중...", flush=True)
        robot.require_standby()
        robot.request("manual", robot_mode=0)
        robot.require_standby()
        robot.select_grip_tcp()
        self.home, _ = robot.tcp()
        print("[RG2] 시작 자세 저장. 그리퍼 열기 명령 전송 중...", flush=True)
        robot.gripper("o")
        self.reached = None
        self.previous_target = None
        self.rejected_target = None
        self.valid_frames = 0
        self.return_at = None
        self.last_approached_target = None
        self.clear_frames = 0
        print(f"수동 모드 설정. 시작 TCP 자세 = {self.home}", flush=True)

    def return_if_due(self, now):
        # 출발 시각이 아니라 동기 MoveL이 완료된 시각부터 1.5초를 센다.
        if now < self.return_at:
            return False
        self.robot.check_path(self.reached, self.home, deadline=float("inf"))
        self.robot.move(self.home, speed_mm_s=RETURN_SPEED)
        self.robot.gripper("o")
        self.reached = None
        self.return_at = None
        self.clear_frames = 0
        print(
            "시작 자세 복귀 및 RG2 열기 완료. 다음 집기점은 3cm 이상 옮겨 보여 줘.",
            flush=True,
        )
        return True

    def observe(self, target, card_seen, captured):
        if target is None:
            self.previous_target = None
            self.rejected_target = None
            self.valid_frames = 0
            self.clear_frames = 0 if card_seen else self.clear_frames + 1
            # 잠깐 검출이 끊긴 것만으로는 같은 위치에 다시 접근하지 않는다.
            if self.clear_frames >= 3:
                self.last_approached_target = None
            return "WAITING FOR VALID DEPTH" if card_seen else "WAITING FOR CARD"

        self.clear_frames = 0
        if (
            self.last_approached_target is not None
            and math.dist(target, self.last_approached_target) < NEXT_TARGET_SHIFT_MM
        ):
            # 카드가 그대로면 기다리고, 같은 카드여도 새 좌표에는 접근할 수 있다.
            self.previous_target = None
            self.valid_frames = 0
            return "MOVE CARD 3 CM TO REPEAT"

        # 잠깐 잡힌 오검출을 따라가지 않도록 비슷한 위치가 세 번 연속 나와야 한다.
        if self.previous_target is None or math.dist(target, self.previous_target) > STABILITY_MM:
            self.valid_frames = 1
        else:
            self.valid_frames += 1
        self.previous_target = target
        if self.valid_frames < 3:
            return f"CHECKING CARD {self.valid_frames}/3"

        distance = math.dist(self.home[:3], target)
        if distance < TIP_GAP_MM + 5:
            return f"CARD TOO CLOSE: {distance:.0f} mm (need {TIP_GAP_MM + 5:.0f})"

        destination = approach_pose(self.home, target)
        if destination is None:
            return "NO VALID TARGET POSE"
        if self.rejected_target is not None and math.dist(target, self.rejected_target) <= STABILITY_MM:
            return "PATH BLOCKED: MOVE CARD SIDEWAYS"

        deadline = captured + MAX_FRAME_AGE
        try:
            path_ok = self.robot.check_path(self.home, destination, deadline)
        except PathRejected as error:
            # 그리퍼를 닫기 전에 보류한다. 카드 위치가 달라지면 새 경로를 확인한다.
            self.rejected_target = target
            print(f"[접근 보류] {error} 카드 위치를 옆으로 바꿔 다시 보여 줘.", flush=True)
            return "PATH BLOCKED: MOVE CARD SIDEWAYS"
        if not path_ok:
            return "WAITING FOR FRESH FRAME"
        self.rejected_target = None

        # RG2에 닫기 명령을 먼저 전달하고 바로 동기 MoveL을 보낸다.
        # RG2가 물리적으로 닫힐 때까지 따로 기다리지는 않는다.
        self.robot.gripper("c")
        if time.monotonic() > deadline:
            self.robot.gripper("o")
            return "WAITING FOR FRESH FRAME"

        self.robot.move(destination, speed_mm_s=APPROACH_SPEED)
        self.return_at = time.monotonic() + HOLD_SECONDS
        self.reached = destination
        self.last_approached_target = tuple(target)
        self.previous_target = None
        self.valid_frames = 0
        gap = math.dist(destination[:3], target)
        print(f"접근 완료. 계산한 손끝 간격 {gap:.0f} mm. 1.5초 후 복귀.", flush=True)
        return "AT APPROACH"


def run(args):
    print("[버전 2] 카드 검출기 준비 중...", flush=True)
    sys.path.insert(0, str(args.bundle))
    import card_vision as vision
    import model_detectors as models

    refs = vision.load_refs(args.colors)
    params = vision.DetectParams()
    finder = models.CardFinder(models.OpenCVColorDetector(refs, params), refs, params)
    matrix = None if args.preview else load_calibration(args.calibration)
    robot = source = None
    window = "Card approach v2"

    try:
        if not args.preview:
            print("[ROS] sodreal의 로봇·RG2 서비스 연결 중...", flush=True)
            robot = ApproachRobot(args.robot_prefix.rstrip("/"))

        print("[카메라] D435i 연결 및 자동노출 안정화 중...", flush=True)
        try:
            source = vision.RealSenseSource()
        except RuntimeError as error:
            raise RuntimeError(f"D435i 영상 시작 실패: {error}") from error
        print("[카메라] D435i 연결 완료.", flush=True)

        cycle = CardCycle(robot) if robot else None
        # 시작 전에 화면을 열어 두면 첫 프레임부터 Q로 나갈 수 있다.
        cv2.namedWindow(window)
        status = "WAITING FOR CARD" if cycle else "PREVIEW"
        first_frame = True
        selected_colors = {"red", "green"} if args.color == "auto" else {args.color}
        while True:
            if cycle and cycle.reached is not None:
                # 가까이 간 뒤에는 카메라 프레임을 기다리지 않고 복귀 시간을 확인한다.
                if cv2.waitKey(20) & 0xFF in (ord("q"), 27):
                    break
                if cycle.return_if_due(time.monotonic()):
                    status = "BACK AT START"
                    # 이동 중 쌓인 영상은 복귀 후 카드 인식에 쓰지 않는다.
                    for _ in range(2):
                        source.read()
                continue

            flange = robot.flange() if robot else None
            image, depth = source.read()
            captured = time.monotonic()
            if image is None:
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue

            detections = finder.find(image)
            cards = matching_cards(detections, args.color)
            card_seen = any(det["class"] in selected_colors for det in detections)
            target = None
            detail = ""
            overlay = image.copy()
            if len(cards) > 1:
                detail = "Show one card"
            elif not cards and card_seen:
                detail = "Show all four corners inside the frame"

            if len(cards) == 1:
                card = cards[0]
                geometry = vision.card_3d(card, depth, source.intr)
                overlay = vision.draw_detections(image, [dict(card, long_px=0)], [geometry])
                depth_problem = depth_status(geometry)
                if depth_problem:
                    detail = depth_problem
                else:
                    point = upper_grasp_point(geometry, source.intr.project)
                    if point is not None:
                        pixel = tuple(round(value) for value in source.intr.project(point))
                        cv2.drawMarker(overlay, pixel, (0, 255, 255), cv2.MARKER_CROSS, 24, 3)
                        if robot:
                            after = robot.flange()
                            if (
                                math.dist(flange[:3], after[:3]) <= 0.5
                                and angular_error(flange, after) <= 0.25
                            ):
                                target = transform_points(point, flange, matrix)
                            else:
                                detail = "Wait for the robot to stop"
                    else:
                        detail = "Upper grasp point unavailable"

            label = f"{status} | {detail}" if detail else status
            cv2.putText(
                overlay, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (0, 255, 255), 2,
            )
            cv2.imshow(window, vision.fit_window(overlay))
            if first_frame:
                print(f"[카메라] 영상 표시 시작. 창 이름은 '{window}'입니다.", flush=True)
                first_frame = False
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break

            if cycle:
                status = cycle.observe(target, card_seen, captured)
    finally:
        if source is not None:
            source.release()
        cv2.destroyAllWindows()
        if robot is not None:
            robot.close()


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, default=Path("hand_eye.json"))
    parser.add_argument("--colors", type=Path, default=Path("colors.json"))
    parser.add_argument("--color", choices=("auto", "red", "green"), default="auto")
    parser.add_argument("--robot-prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--preview", action="store_true", help="카메라만 사용")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        run(arguments())
    except KeyboardInterrupt:
        pass
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))
