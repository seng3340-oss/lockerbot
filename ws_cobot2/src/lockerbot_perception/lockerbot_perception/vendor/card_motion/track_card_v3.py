"""시작 자세에서 500 mm 안의 카드를 집고 복귀해서 RG2를 여는 시험."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import tempfile
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .track_card import (
    angular_error,
    depth_status,
    load_calibration,
    matching_cards,
    rotation_angles,
    transform_points,
    upper_grasp_point,
)
from .track_card_v2 import ApproachRobot, PathRejected, UnexpectedStartPose

MAX_PICK_DISTANCE_MM = 500.0
PRE_GRASP_MM = 60.0
BITE_MM = 8.0
LIFT_MM = 40.0
POSITION_TOLERANCE_MM = 5.0
ANGLE_TOLERANCE_DEG = 5.0
PATH_TIMEOUT_SECONDS = 8.0
RECHECK_MAX_FRAMES = 6
GRIPPER_SETTLE_SECONDS = 2.0
PRE_GRASP_SPEED = 50.0
INSERT_SPEED = 12.0
LIFT_SPEED = 18.0
RETURN_SPEED = 50.0


@dataclass(frozen=True)
class CardPose:
    edge: np.ndarray  # 로봇 기준으로 선택한 카드 끝의 가운데 (mm)
    inward: np.ndarray  # 집기점에서 카드 안쪽으로 향하는 단위 벡터
    normal: np.ndarray  # 카드 면에 수직인 단위 벡터
    camera_depth_mm: float | None = None  # 손목 카메라가 본 집기점의 깊이
    label: str | None = None


@dataclass(frozen=True)
class GraspPlan:
    pre_grasp: list[float]
    grasp: list[float]
    lift: list[float]
    alignment: list[float] | None = None  # 버전 4에서 사용할 수 있는 손목 정렬 자세


def grasp_round_trip(home, plan):
    pre = plan.pre_grasp
    wrist = (plan.alignment,) if plan.alignment is not None else ()
    return (*wrist, pre, plan.grasp, plan.lift, pre, *wrist, home)


def to_card_pose(geometry, edge, flange, calibration, *, label=None):
    """카메라의 카드 좌표와 방향을 로봇 베이스 좌표로 바꾼다."""
    center = np.asarray(geometry["center_mm"], dtype=float)
    long_axis = np.asarray(geometry["long_axis"], dtype=float)
    normal = np.asarray(geometry["normal"], dtype=float)
    if not all(v.shape == (3,) and np.isfinite(v).all() for v in (center, long_axis, normal)):
        return None

    # 팀원 코드의 긴 축은 카드를 위에서 아래로 향할 수도, 그 반대일 수도 있다.
    # 선택한 집기점에서 카드 가운데로 향하는 쪽으로 부호를 맞춘다.
    if np.dot(long_axis, center - edge) < 0:
        long_axis = -long_axis
    length = np.linalg.norm(long_axis)
    if length < 1e-6:
        return None
    long_axis = long_axis / length

    # 평면 추정 오차 때문에 두 축이 정확히 직각이 아니면 법선을 직각으로 다듬는다.
    normal = normal - np.dot(normal, long_axis) * long_axis
    length = np.linalg.norm(normal)
    if length < 1e-6:
        return None
    normal = normal / length

    # 점은 카메라 위치까지 반영한다. 방향 벡터에는 회전만 적용한다.
    wrist_rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
    camera_rotation = wrist_rotation * Rotation.from_matrix(calibration[:3, :3])
    return CardPose(
        edge=transform_points(edge, flange, calibration),
        inward=camera_rotation.apply(long_axis),
        normal=camera_rotation.apply(normal),
        camera_depth_mm=float(edge[2]),
        label=label,
    )


def card_matches(first, second):
    """연속 관측에서 같은 위치에 같은 방향으로 선 카드인지 확인한다."""
    alignment = math.cos(math.radians(ANGLE_TOLERANCE_DEG))
    return (
        math.dist(first.edge, second.edge) <= POSITION_TOLERANCE_MM
        and np.dot(first.inward, second.inward) >= alignment
        and abs(np.dot(first.normal, second.normal)) >= alignment
    )


def make_grasp_plan(home, card, *, require_downward=True):
    """RG2의 +Z를 카드 긴 축에, 닫히는 X축을 카드 면의 법선에 맞춘다."""
    if math.dist(home[:3], card.edge) > MAX_PICK_DISTANCE_MM:
        return None

    # 첫 집기 시험은 위에서 접근해 위로 빼는 자세를 대상으로 한다.
    # 화면 윗변이 실제로 아래를 향하거나 카드가 평평하게 누워 있으면 기다린다.
    if require_downward and card.inward[2] > -0.35:
        return None

    z_axis = card.inward
    x_axis = card.normal
    y_axis = np.cross(z_axis, x_axis)
    current_rotation = Rotation.from_euler("ZYZ", home[3:], degrees=True)

    # 앞·뒤 손가락을 서로 바꾸어도 집을 수 있다. 현재 손목에서 덜 돌리는 쪽을 택한다.
    if np.dot(current_rotation.apply([1, 0, 0]), x_axis) + np.dot(
        current_rotation.apply([0, 1, 0]), y_axis,
    ) < 0:
        x_axis = -x_axis
        y_axis = -y_axis
    rotation = Rotation.from_matrix(np.column_stack((x_axis, y_axis, z_axis)))
    angles = rotation_angles(rotation)

    # 윗변 앞에서 방향을 맞추고, 같은 +Z 방향으로 윗변을 조금 지나도록 접근한다.
    pre_grasp = card.edge - PRE_GRASP_MM * z_axis
    grasp = card.edge + BITE_MM * z_axis
    lift = grasp - LIFT_MM * z_axis
    return GraspPlan([*pre_grasp, *angles], [*grasp, *angles], [*lift, *angles])


def opposite_grasp_roll(plan):
    """접근 방향과 손끝 위치를 유지한 채 카드 앞뒤에 닿는 손가락을 바꾼다."""
    current = Rotation.from_euler("ZYZ", plan.grasp[3:], degrees=True)
    flipped = current * Rotation.from_euler("z", 180, degrees=True)
    angles = rotation_angles(flipped)
    return GraspPlan(
        [*plan.pre_grasp[:3], *angles],
        [*plan.grasp[:3], *angles],
        [*plan.lift[:3], *angles],
    )


def verify_pose(robot, expected):
    """각 단계가 실제로 끝났는지 확인한다. 특히 닫기 전에 손끝 위치를 확인한다."""
    robot.require_standby()
    current, _ = robot.tcp()
    if math.dist(current[:3], expected[:3]) > 2.0 or angular_error(current, expected) > 1.5:
        raise RuntimeError("실제 TCP가 계획된 자세와 달라서 집기 시험을 중단했어.")


def initialize_robot(robot, *, wait_for_enter=True):
    robot.require_standby()
    robot.request("manual", robot_mode=0)
    return capture_start_pose(robot, wait_for_enter=wait_for_enter)


def capture_start_pose(robot, *, wait_for_enter=True):
    if wait_for_enter:
        print("[직접교시] 원하는 시작 자세로 팔을 움직여 줘.", flush=True)
        while True:
            try:
                input("[직접교시] 교시 버튼을 놓고 손을 뺀 뒤 터미널에서 Enter: ")
            except EOFError as error:
                raise RuntimeError("Enter를 입력할 수 있는 터미널에서 실행해 줘.") from error

            state = robot.request("state").robot_state
            if state == 1:
                break
            if state != 4:
                raise RuntimeError(f"로봇이 대기 상태가 아니야 (상태 {state}).")
            print("[직접교시] 교시가 아직 켜져 있어. 버튼을 놓고 다시 Enter를 눌러 줘.",
                  flush=True)
    else:
        robot.require_standby()

    # Enter 뒤에만 grip을 선택하고 그때의 자세를 이번 실행의 시작점으로 읽는다.
    robot.select_grip_tcp()
    home, _ = robot.tcp()
    flange = robot.flange()
    if angular_error(flange, home) > 2.0:
        raise RuntimeError("grip의 회전축이 플랜지와 달라. grip 방향이 0°, 0°, 0° 설정인지 확인해.")
    return home


def checked_joints(values):
    joints = np.asarray(values, dtype=float)
    if joints.shape != (6,) or not np.isfinite(joints).all() or np.any(np.abs(joints) > 360.0):
        raise ValueError("시작 자세의 관절각은 ±360° 이내의 숫자 6개여야 해.")
    return joints


def save_home(path, robot, tcp_pose):
    """필요한 값을 모두 읽은 뒤 한 번에 파일을 바꾼다. 팔은 그대로 둔다."""
    joints = checked_joints(robot.request("joints").pos)
    verify_pose(robot, tcp_pose)
    record = {"tcp": "grip", "tcp_pose": tcp_pose, "joints_deg": joints.tolist()}
    with tempfile.NamedTemporaryFile(
        "w", dir=path.parent, prefix=f".{path.name}.", delete=False,
    ) as temporary:
        temp_path = Path(temporary.name)
        try:
            json.dump(record, temporary, indent=2)
            temporary.write("\n")
            temporary.flush()
            temp_path.replace(path)
        finally:
            temp_path.unlink(missing_ok=True)
    print(f"[시작 자세] 저장 완료. {path.resolve()}", flush=True)


def recheck_card(home, target, fresh_observations):
    """한 장만 놓쳤을 때는 다음 프레임을 본다. 계획과 맞는 새 관측값이 필요하다."""
    reason = "새 카메라 영상이 없어."
    for latest, camera_status in fresh_observations:
        if latest is None:
            reason = f"집기점을 다시 확인하지 못했어 ({camera_status})."
            continue
        if math.dist(home[:3], latest.edge) > MAX_PICK_DISTANCE_MM:
            reason = "새 집기점이 50cm 범위 밖이야."
            continue
        if card_matches(target, latest):
            return None

        # 앞뒤 방향은 서로 뒤집혀 표시될 수 있어 법선의 부호는 무시한다.
        distance = math.dist(target.edge, latest.edge)
        axis_alignment = np.dot(target.inward, latest.inward)
        face_alignment = abs(np.dot(target.normal, latest.normal))
        alignment = float(np.clip(min(axis_alignment, face_alignment), -1.0, 1.0))
        turn = math.degrees(math.acos(alignment))
        reason = (
            f"계획한 집기점과 {distance:.1f} mm, 카드 방향이 {turn:.1f}° 달라 "
            "(허용 5 mm / 5°)."
        )
    return f"출발 직전 재확인 보류. {reason}"


def execute_grasp(
    robot, home, plan, *, move_step=None, return_home=None, release_at_end=True,
    pre_grasp_speed=PRE_GRASP_SPEED,
):
    pre_grasp, grasp, lift = plan.pre_grasp, plan.grasp, plan.lift

    if move_step is None:
        def move_step(destination, speed, _retreat):
            robot.move(destination, speed_mm_s=speed)
            verify_pose(robot, destination)

    verify_pose(robot, home)
    wrist = plan.alignment
    retreat_to_home = (wrist, home) if wrist is not None else (home,)
    retreat_from_card = (pre_grasp, *retreat_to_home)
    if wrist is not None:
        move_step(wrist, PRE_GRASP_SPEED, (home,))
    move_step(pre_grasp, pre_grasp_speed, retreat_to_home)
    move_step(grasp, INSERT_SPEED, retreat_from_card)
    robot.gripper("c")
    time.sleep(GRIPPER_SETTLE_SECONDS)
    move_step(lift, LIFT_SPEED, retreat_from_card)
    # 인출한 방향으로 집기 전 지점까지 더 나오고, 원래 접근 경로를 되짚는다.
    move_step(pre_grasp, LIFT_SPEED, retreat_from_card)
    if wrist is not None:
        move_step(wrist, RETURN_SPEED, retreat_to_home)
    move_step(home, RETURN_SPEED, (home,))
    if return_home is not None:
        move_step(return_home, RETURN_SPEED, (return_home,))
    if release_at_end:
        robot.gripper("o")
        print("[집기] 시작 자세로 복귀해 RG2를 열었어.", flush=True)


def log_grasp_target(home, target):
    # 수직으로 세운 카드가 0°다. 접근 검사에서 막히는 카드의 기울기를 기록한다.
    tilt_deg = math.degrees(math.acos(float(np.clip(-target.inward[2], -1.0, 1.0))))
    camera_depth = (
        f"카메라 깊이 {target.camera_depth_mm:.0f} mm | "
        if target.camera_depth_mm is not None else ""
    )
    tcp_distance = math.dist(home[:3], target.edge)
    edge_xyz = ", ".join(f"{coordinate:.0f}" for coordinate in target.edge)
    print(
        f"[집기점] {camera_depth}TCP 거리 {tcp_distance:.0f} mm | "
        f"수직에서 {tilt_deg:.0f}° 기울어짐 | 로봇 기준 XYZ ({edge_xyz}) mm.",
        flush=True,
    )


def attempt_grasp(
    robot, home, plan, target, read_fresh_observations, *, execute=None, select_route=None,
):
    """왕복 경로를 검사하고, 새 영상으로 확인한 뒤 시작 자세까지 한 번 왕복한다."""
    def check_round_trip(candidate):
        # 카드를 잡기 전에 돌아올 경로까지 같은 손목 방향으로 검사한다.
        return robot.check_segments(
            home, grasp_round_trip(home, candidate),
            deadline=time.monotonic() + PATH_TIMEOUT_SECONDS,
        )

    log_grasp_target(home, target)
    print("[집기] 접근·인출·복귀 경로 검사 중...", flush=True)
    if select_route is None:
        try:
            path_ok = check_round_trip(plan)
        except PathRejected as first_error:
            print(f"[집기] 기본 손목 방향 보류. 반대 손가락 방향 검사. {first_error}",
                  flush=True)
            plan = opposite_grasp_roll(plan)
            try:
                path_ok = check_round_trip(plan)
            except PathRejected as second_error:
                raise PathRejected(f"두 손목 방향 모두 보류. {second_error}") from second_error
        if not path_ok:
            return "PATH CHECK TIMED OUT"
    else:
        plan = select_route(robot, home, plan)
        if plan is None:
            return "PATH CHECK TIMED OUT"

    # 손목이 카드 긴 축과 나란해지면 카메라에서 카드가 옆면으로 보일 수 있다.
    # 회전하기 전 새 영상에서 목표가 계획과 같은지 확인한다.
    problem = recheck_card(home, target, read_fresh_observations())
    if problem:
        return problem

    (execute or execute_grasp)(robot, home, plan)
    return None

def read_card(
    source, finder, vision, color, robot, calibration, *,
    require_lower_half=True, min_depth_mm=300, camera_pose_in_preview=False,
    select_grasp_point=None,
):
    flange = robot.flange() if robot else None
    image, depth = source.read()
    if image is None:
        return None, None, "NO FRAME"

    detections = finder.find(image)
    cards = matching_cards(detections, color)
    if len(cards) != 1:
        overlay = vision.draw_detections(image, detections[:4])
        return overlay, None, "SHOW ONE COMPLETE CARD"

    card = cards[0]
    geometry = vision.card_3d(card, depth, source.intr)
    # 깊이 기준은 아래 상태 메시지에서 현재 카메라 설정에 맞춰 표시한다.
    overlay = vision.draw_detections(
        image, [dict(card, long_px=0)], [geometry], min_depth_mm=0,
    )
    problem = depth_status(geometry, min_depth_mm=min_depth_mm)
    if problem:
        return overlay, None, problem
    if select_grasp_point is None:
        edge = upper_grasp_point(geometry, source.intr.project)
    else:
        edge = select_grasp_point(geometry, flange, calibration)
    if edge is None:
        return overlay, None, "GRASP POINT UNAVAILABLE"

    pixel_x, pixel_y = source.intr.project(edge)
    pixel = (round(pixel_x), round(pixel_y))
    cv2.drawMarker(overlay, pixel, (0, 255, 255), cv2.MARKER_CROSS, 24, 3)
    # 버전 3에서는 집기점이 화면 중앙선 위에 있으면 기다린다.
    if require_lower_half and pixel_y < image.shape[0] / 2:
        return overlay, None, "GRASP POINT ABOVE CENTER"
    if robot is None:
        if not camera_pose_in_preview:
            return overlay, None, "GRASP POINT PREVIEW"
        target = to_card_pose(geometry, edge, [0.0] * 6, np.eye(4), label=card["class"])
        return overlay, target, "CAMERA CARD POSE" if target else "INVALID CARD AXES"

    after = robot.flange()
    if math.dist(flange[:3], after[:3]) > 0.5 or angular_error(flange, after) > 0.25:
        return overlay, None, "WAIT FOR ROBOT TO STOP"
    target = to_card_pose(geometry, edge, flange, calibration, label=card["class"])
    return overlay, target, "CARD POSE" if target else "INVALID CARD AXES"


def run(
    args, *, robot_factory=ApproachRobot, make_plan=make_grasp_plan,
    attempt=attempt_grasp, window="Card grasp test v3", require_lower_half=True,
    camera_size=(1280, 720), min_depth_mm=300, recapture_on_pose_change=False,
):
    sys.path.insert(0, str(args.bundle))
    import card_vision as vision
    import model_detectors as models

    refs = vision.load_refs(args.colors)
    params = vision.DetectParams()
    finder = models.CardFinder(models.OpenCVColorDetector(refs, params), refs, params)
    calibration = None if args.preview or args.save_home else load_calibration(args.calibration)
    robot = source = None

    try:
        if not args.preview:
            print("[ROS] 로봇과 RG2 연결 중...", flush=True)
            robot = robot_factory(args.robot_prefix.rstrip("/"))
            home = initialize_robot(robot, wait_for_enter=not args.save_home)
            if args.save_home:
                save_home(args.home_pose, robot, home)
                return
            print(f"[시작 자세] grip TCP: {home} | 집기점 거리 최대 500 mm", flush=True)

        width, height = camera_size
        print(
            f"[카메라] D435i {width}×{height} 준비 중. "
            f"카드 중앙 깊이 최소 {min_depth_mm} mm.",
            flush=True,
        )
        source = vision.RealSenseSource(width=width, height=height)
        if robot:
            verify_pose(robot, home)
            robot.gripper("o")
            time.sleep(GRIPPER_SETTLE_SECONDS)

        reference = rejected = None
        stable_frames = 0
        def read_observation():
            # 처음 찾을 때와 출발 직전에 같은 화면 위치 조건을 사용한다.
            return read_card(
                source, finder, vision, args.color, robot, calibration,
                require_lower_half=require_lower_half, min_depth_mm=min_depth_mm,
            )

        cv2.namedWindow(window)
        while True:
            overlay, target, status = read_observation()
            plan = None
            if target is None:
                reference = rejected = None
                stable_frames = 0
            else:
                distance = math.dist(home[:3], target.edge)
                if distance > MAX_PICK_DISTANCE_MM:
                    reference = rejected = None
                    stable_frames = 0
                    status = f"OUT OF RANGE: {distance:.0f} mm (max 500)"
                else:
                    plan = make_plan(home, target)
                    if plan is None:
                        reference = rejected = None
                        stable_frames = 0
                        status = "SHOW CARD UPRIGHT WITH TOP EDGE CLEAR"
                    elif rejected is not None and card_matches(rejected, target):
                        stable_frames = 0
                        status = "PATH BLOCKED: CHANGE CARD POSITION"
                    else:
                        if reference is None or not card_matches(reference, target):
                            reference = target
                            stable_frames = 1
                        else:
                            stable_frames += 1
                        status = f"{distance:.0f} mm | CHECKING CARD {min(stable_frames, 3)}/3"

            if overlay is not None:
                if require_lower_half:
                    height, width = overlay.shape[:2]
                    cv2.line(overlay, (0, height // 2), (width - 1, height // 2), (255, 255, 0), 1)
                cv2.putText(overlay, status, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                            0.65, (0, 255, 255), 2)
                cv2.imshow(window, vision.fit_window(overlay))
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
            if plan is None or stable_frames < 3:
                continue

            def read_fresh_observations():
                # 경로 검사 중 밀린 프레임은 처음 두 장만 버린다.
                for _ in range(2):
                    source.read()
                for _ in range(RECHECK_MAX_FRAMES):
                    _, latest, camera_status = read_observation()
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        raise KeyboardInterrupt
                    yield latest, camera_status

            try:
                retry_status = attempt(robot, home, plan, target, read_fresh_observations)
            except UnexpectedStartPose as error:
                if not recapture_on_pose_change:
                    raise
                print(f"[자세 확인 대기] {error}", flush=True)
                print("[자세 확인 대기] 자동 이동을 멈췄어. Enter로 시작 자세를 다시 기록해.", flush=True)
                home = capture_start_pose(robot)
                rejected = None
                print(f"[시작 자세] grip TCP 다시 기록: {home}", flush=True)
            except PathRejected as error:
                rejected = target
                print(f"[집기 보류] {error}", flush=True)
            else:
                if retry_status is None:
                    break
                print(f"[집기 보류] {retry_status}", flush=True)
            finally:
                reference = None
                stable_frames = 0
    finally:
        if source is not None:
            source.release()
        cv2.destroyAllWindows()
        if robot is not None:
            robot.close()


def arguments(description=__doc__):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, default=Path("hand_eye.json"))
    parser.add_argument("--colors", type=Path, default=Path("colors.json"))
    parser.add_argument("--color", choices=("auto", "red", "green"), default="auto")
    parser.add_argument("--robot-prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--home-pose", type=Path, default=Path("home_v3.json"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="영상과 집기점만 표시")
    mode.add_argument("--save-home", action="store_true", help="현재 관절과 TCP 자세만 저장")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        run(arguments())
    except KeyboardInterrupt:
        pass
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))
