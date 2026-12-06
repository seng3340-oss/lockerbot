"""자막과 두 번의 3초 대기로 카드 인식부터 집기까지 시험한다."""

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from track_card import (
    angular_error, load_calibration, matching_cards, short_edge_midpoints, transform_points,
)
from track_card_v2 import M0609_JOINT_MAX_DEG, PathRejected, UnexpectedStartPose
from track_card_v3 import (
    GRIPPER_SETTLE_SECONDS,
    MAX_PICK_DISTANCE_MM,
    PATH_TIMEOUT_SECONDS,
    capture_start_pose,
    initialize_robot,
    log_grasp_target,
    read_card,
)
from track_card_v4 import (
    CLOSE_CAMERA_SIZE,
    MIN_CARD_DEPTH_MM,
    GraspRobotV4,
    move_with_recovery,
    make_plan,
    stop_if_needed,
    verify_move_arrival,
)

WINDOW = "Card handover v5 | Q: quit"
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
VIEW_JOINT_SPEED_DEG_S = 27.0
VIEW_JOINT_ACCEL_DEG_S2 = 25.0
STRAIGHT_GRASP_SPEED_MM_S = 48.0
# 최종 직선 진입은 J5가 손목 특이점에서 이만큼 벗어난 경로만 사용한다.
WRIST_MARGIN_DEG = 8.0
COUNTDOWN_SECONDS = 3
VIEW_KEYS = ("waiting", "greeting", "card_view")
LABELS = {"red": "빨간 카드", "green": "초록 카드"}


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--poses", type=Path, default=Path("poses_v5.json"))
    parser.add_argument("--calibration", type=Path, default=Path("hand_eye.json"))
    parser.add_argument("--colors", type=Path, default=Path("colors.json"))
    parser.add_argument("--robot-prefix", default="/dsr01/dsr_controller2")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--teach", action="store_true", help="직접교시로 대기·인사·카드 자세 저장")
    mode.add_argument("--execute", action="store_true", help="저장한 자세로 실기 집기 실행")
    mode.add_argument("--preview", action="store_true", help="카메라와 자막만 실행 (기본값)")
    return parser.parse_args()


def view_joint_angles(values):
    joints = np.asarray(values, dtype=float)
    if (joints.shape != (6,) or not np.isfinite(joints).all()
            or np.any(np.abs(joints) > M0609_JOINT_MAX_DEG)):
        raise PathRejected("카메라 자세의 관절값이 유효 범위를 벗어났어.")
    return joints


class HandoverRobot(GraspRobotV4):
    def __init__(self, prefix):
        from dsr_msgs2.srv import Fkin, MoveJoint

        super().__init__(prefix)
        self.view_joints = {}
        try:
            for key, service, suffix in (
                ("view_fk", Fkin, "fkin"),
                ("view_movej", MoveJoint, "move_joint"),
            ):
                path = f"{prefix}/motion/{suffix}"
                client = self.node.create_client(service, path)
                if not client.wait_for_service(timeout_sec=3):
                    raise RuntimeError(f"서비스에 연결하지 못했어. {path}")
                self.client[key] = client, service
        except BaseException:
            self.close()
            raise

    def check_segments(
        self, expected_start, destinations, deadline, *, j6_ccw_segments=0, wrist_margin_deg=WRIST_MARGIN_DEG,
    ):
        # 역기구학과 실제 관절 범위를 확인하되, 샘플 사이의 12° 기준은 적용하지 않는다.
        return super().check_segments(
            expected_start, destinations, deadline,
            j6_ccw_segments=j6_ccw_segments, joint_step_limit_deg=None,
            wrist_margin_deg=wrist_margin_deg,
        )

    def validate_view_target(self, joints, expected):
        # 컨트롤러의 순기구학으로 관절 목표가 grip TCP 자세와 일치하는지 본다.
        pose = np.asarray(self.request("view_fk", pos=joints.tolist(), ref=0).conv_posx)
        if (pose.shape != (6,) or not np.isfinite(pose).all()
                or math.dist(pose[:3], expected[:3]) > 2.0
                or angular_error(pose, expected) > 1.0):
            raise PathRejected(
                "카메라 자세의 관절 목표와 저장한 손끝 자세가 달라. "
                "run_v5.sh --teach로 관절각을 함께 저장해 줘."
            )

    def camera_target_joints(self, destination, current, solution):
        saved = self.view_joints.get(tuple(destination))
        if saved is not None:
            angles = view_joint_angles(saved)
            self.validate_view_target(angles, destination)
            return angles

        # 관절각이 없는 교시 파일에서 팔꿈치·어깨 구성은 유지한다.
        # 같은 팔 구성에서 가능한 두 손목 방향만 비교한다.
        candidates = list(self.camera_ik_options(destination, current, (solution, solution ^ 1)))

        if not candidates:
            raise PathRejected(
                "저장한 손끝 자세와 맞는 관절 목표를 확인하지 못했어. "
                "run_v5.sh --teach로 관절각을 함께 저장해 줘."
            )
        return min(candidates, key=lambda candidate: candidate[0])[2]

    def camera_ik_options(self, destination, current, solutions):
        """Query the controller for FK-verified joint goals without commanding motion."""
        for solution in solutions:
            answer = self.request("ik", pos=destination, sol_space=solution, ref=0)
            if answer is None:
                continue
            try:
                angles = view_joint_angles(answer.conv_posj).copy()
                for axis in (3, 5):
                    nearest = current[axis] + math.remainder(angles[axis] - current[axis], 360.0)
                    if abs(nearest) <= M0609_JOINT_MAX_DEG[axis]:
                        angles[axis] = nearest
                self.validate_view_target(angles, destination)
            except PathRejected:
                continue

            changes = np.abs(angles - current)
            cost = (float(np.max(changes)), float(np.linalg.norm(changes)))
            yield cost, solution, angles

    def move_camera_view(self, start, destination, *, speed_deg_s=None, accel_deg_s2=None):
        _, solution = self.require_path_start(start)
        current = view_joint_angles(self.request("joints").pos)
        self.validate_view_target(current, start)
        self.view_joints.setdefault(tuple(start), current.tolist())
        target = self.camera_target_joints(destination, current, solution)
        biggest_turn = float(np.max(np.abs(target - current)))
        vel = VIEW_JOINT_SPEED_DEG_S if speed_deg_s is None else float(speed_deg_s)
        acc = VIEW_JOINT_ACCEL_DEG_S2 if accel_deg_s2 is None else float(accel_deg_s2)

        print(f"[MoveJ] 카메라 자세 이동. 최대 관절 회전 {biggest_turn:.1f}° (속도 {vel:g}°/s).", flush=True)
        try:
            self.request(
                "view_movej", timeout=max(15.0, biggest_turn / vel + 10.0),
                pos=target.tolist(), vel=vel, acc=acc,
                time=0.0, radius=0.0, mode=0, blend_type=0, sync_type=0,
            )
            verify_move_arrival(self, destination)
        except (RuntimeError, KeyboardInterrupt):
            # 관절 이동의 실제 중간 경로에 직선 복귀를 적용하지 않는다.
            stop_if_needed(self)
            raise
        self.view_joints[tuple(destination)] = target.tolist()


def teach_views(robot, path):
    instructions = (
        "고개를 들기 전 대기 자세를 잡아 줘.",
        "사람 얼굴과 카드가 함께 보이는 인사 자세를 잡아 줘.",
        "기울여 내민 카드가 위에서 잘 보이는 자세를 잡아 줘.",
    )
    poses, joints = {}, {}
    for index, (key, instruction) in enumerate(zip(VIEW_KEYS, instructions), start=1):
        print(f"[교시 {index}/3] {instruction}", flush=True)
        poses[key] = initialize_robot(robot) if index == 1 else capture_start_pose(robot)
        joints[key] = view_joint_angles(robot.request("joints").pos).tolist()
    poses["joint_positions"] = joints
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(poses, indent=2) + "\n")
    temporary.replace(path)
    print(f"[교시] 세 자세와 관절각 저장 완료. {path.resolve()}", flush=True)


def load_views(path):
    if not path.is_file():
        raise RuntimeError("저장한 자세가 없어. run_v5.sh --teach로 세 자세를 먼저 저장해 줘.")
    poses = json.loads(path.read_text())
    for key in VIEW_KEYS:
        pose = np.asarray(poses[key], dtype=float)
        if pose.shape != (6,) or not np.isfinite(pose).all():
            raise ValueError(f"{key} 자세에는 유한한 TCP 값 6개가 필요해.")
        poses[key] = pose.tolist()
    return poses


def show(overlay, text, font):
    if overlay is not None:
        # OpenCV 기본 글꼴 대신 한글 글꼴로 화면 맨 위에 자막을 그린다.
        image = Image.fromarray(cv2.cvtColor(overlay, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(image)
        bounds = draw.multiline_textbbox((12, 7), text, font=font, spacing=5)
        draw.rectangle((0, 0, image.width, bounds[3] + 9), fill=(18, 22, 30))
        draw.multiline_text((12, 7), text, font=font, fill=(255, 255, 255), spacing=5)
        cv2.imshow(WINDOW, cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR))
    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
        raise KeyboardInterrupt


def countdown(source, render, subtitle):
    end = time.monotonic() + COUNTDOWN_SECONDS
    while time.monotonic() < end:
        frame, _ = source.read()
        remaining = max(1, int(np.ceil(end - time.monotonic())))
        render(frame, f"{subtitle}  ({remaining}초)")


def move_view(robot, start, destination):
    robot.move_camera_view(start, destination)


def restore_waiting_view(robot, poses):
    """저장 위치에서는 교시한 순서를 되짚고, 그 외에는 현재 위치에서 대기로 간다."""
    for index, key in enumerate(VIEW_KEYS):
        try:
            robot.require_path_start(poses[key])
        except UnexpectedStartPose:
            continue
        break
    else:
        current, _ = robot.tcp()
        print("[시작 준비] 현재 자세에서 저장한 첫 자세로 이동해.", flush=True)
        # MoveJ를 보내기 전에 실제 시작 자세와 목표 관절각을 다시 검증한다.
        move_view(robot, current, poses["waiting"])
        index = 0

    if index:
        print("[시작 준비] 저장한 경로로 고개를 내린 대기 자세에 돌아가.", flush=True)
    for source_index in range(index, 0, -1):
        start, destination = VIEW_KEYS[source_index], VIEW_KEYS[source_index - 1]
        move_view(robot, poses[start], poses[destination])
    print("[시작 준비] 고개를 내린 대기 자세. 3초 뒤 인사 자세로 이동해.", flush=True)


def recognize_color(source, finder, vision, render):
    previous = None
    frames = 0
    while frames < 3:
        image, _ = source.read()
        if image is None:
            render(None, "")
            previous, frames = None, 0
            continue

        detections = finder.find(image)
        cards = matching_cards(detections, "auto")
        label = cards[0]["class"] if len(cards) == 1 else None
        if label is None:
            frames = 0
        elif label == previous:
            frames += 1
        else:
            frames = 1
        previous = label
        overlay = vision.draw_detections(image, detections[:4])
        render(overlay, "홍길동님 어서오세요.\n빨간색 또는 초록색 카드를 보여 주세요.")
    return label, overlay


def nearest_grasp_point(geometry, flange, calibration, *, tcp_reference=None):
    """사진 위치 대신 카드 양 끝의 3D 거리로 로봇 쪽 집기점을 고른다."""
    ends = short_edge_midpoints(geometry)
    if ends is None:
        return None
    if tcp_reference is None:
        # 카메라만 켠 미리보기는 카메라 렌즈를 거리 기준으로 쓴다.
        distances = np.linalg.norm(ends, axis=1)
    else:
        base_ends = transform_points(ends, flange, calibration)
        distances = np.linalg.norm(base_ends - np.asarray(tcp_reference[:3]), axis=1)
    return ends[int(np.argmin(distances))]


def make_approach_plan(view, target):
    """카드 앞 자세로 이동하는 동안 손목 방향도 맞출 집기 계획을 만든다."""
    plan = make_plan(view, target)
    if plan is None:
        return None
    if math.dist(view[:3], plan.pre_grasp[:3]) < 5.0:
        # 손끝이 이미 접근점 부근이면 카드에서 조금 더 물러난 점에서 방향을 맞춘다.
        farther = np.asarray(plan.pre_grasp[:3]) - 10.0 * target.inward
        plan = replace(plan, pre_grasp=[*farther, *plan.pre_grasp[3:]])
    return plan


def wait_for_card_target(read_observation, render, label):
    """3초가 끝난 뒤 노란 십자가에 해당하는 첫 유효한 3D 좌표를 받는다."""
    previous_reason = None
    while True:
        overlay, target, status = read_observation()
        if target is not None and target.label == label:
            return target
        subtitle = (
            "같은 카드 전체가 화면에 들어오게 해 주세요."
            if status == "SHOW ONE COMPLETE CARD" else status
        )
        render(overlay, f"카드 집기점 확인 중 · {subtitle}")
        if status != previous_reason:
            print(f"[카드 확인 대기] {status}", flush=True)
            previous_reason = status


def handover(robot, poses, source, finder, vision, calibration, render):
    countdown(source, render, "시작 대기 · 잠시 후 카메라를 들어요.")
    if robot is not None:
        move_view(robot, poses["waiting"], poses["greeting"])

    label, overlay = recognize_color(source, finder, vision, render)
    ask = f"{LABELS[label]} 인식 성공. 카드를 가져가도 될까요?\n카드를 기울여 고정하고 손을 빼 주세요."
    render(overlay, ask)
    print(f"[카드 인식] {LABELS[label]}. 카드 확인 자세로 이동.", flush=True)
    if robot is not None:
        move_view(robot, poses["greeting"], poses["card_view"])
        robot.require_path_start(poses["card_view"])
    countdown(source, render, ask)

    last_overlay = None
    view = poses["card_view"] if robot is not None else None

    def select_edge(geometry, flange, hand_eye):
        # 카드 확인 자세의 로봇 손끝에서 더 가까운 끝을 선택한다.
        return nearest_grasp_point(geometry, flange, hand_eye, tcp_reference=view)

    def read_observation():
        nonlocal last_overlay
        observation = read_card(
            source, finder, vision, label, robot, calibration,
            require_lower_half=False, min_depth_mm=MIN_CARD_DEPTH_MM,
            camera_pose_in_preview=True, select_grasp_point=select_edge,
        )
        last_overlay = observation[0]
        return observation

    target = wait_for_card_target(read_observation, render, label)
    if robot is None:
        xyz = ", ".join(f"{point:.1f}" for point in target.edge)
        direction = ", ".join(f"{value:.2f}" for value in target.inward)
        print(f"[미리보기] 카메라 기준 집기점 XYZ ({xyz}) mm | 카드 긴 축 ({direction}).",
              flush=True)
        while True:
            render(last_overlay, f"확정 집기점 · 카메라 XYZ ({xyz}) mm\nQ로 종료")
    robot.require_path_start(view)
    log_grasp_target(view, target)
    plan = make_approach_plan(view, target)
    if plan is None:
        raise PathRejected(f"집기점이 TCP에서 {MAX_PICK_DISTANCE_MM:.0f} mm 범위 밖이야.")
    render(last_overlay, "노란 십자가 확정. 관절 이동으로 카드 앞 자세를 맞춥니다.")
    execute_card_grasp(robot, view, plan)


def execute_card_grasp(robot, view, plan):
    # 손목 각도를 크게 바꾸는 구간은 관절 속도를 지정해 이동한다.
    print("[집기] MoveJ로 카드 앞까지 접근하고 손목 정렬.", flush=True)
    robot.move_camera_view(view, plan.pre_grasp)

    # 방향이 같은 마지막 진입·인출만 직선으로 진행한다.
    try:
        if not robot.check_segments(
            plan.pre_grasp, (plan.grasp, plan.lift, plan.pre_grasp),
            deadline=time.monotonic() + PATH_TIMEOUT_SECONDS, wrist_margin_deg=WRIST_MARGIN_DEG,
        ):
            raise PathRejected("최종 직선 집기 경로 검사 시간이 초과됐어.")
    except PathRejected:
        robot.move_camera_view(plan.pre_grasp, view)
        raise

    print("[집기] 손목 방향을 고정하고 저속 MoveL로 진입.", flush=True)
    move_with_recovery(robot, plan.grasp, STRAIGHT_GRASP_SPEED_MM_S, (plan.pre_grasp,))
    robot.gripper("c")
    time.sleep(GRIPPER_SETTLE_SECONDS)
    move_with_recovery(robot, plan.lift, STRAIGHT_GRASP_SPEED_MM_S, (plan.pre_grasp,))
    move_with_recovery(robot, plan.pre_grasp, STRAIGHT_GRASP_SPEED_MM_S, (plan.pre_grasp,))
    robot.move_camera_view(plan.pre_grasp, view)
    # 복귀 자세 도착이 확인된 뒤에만 카드를 놓는다.
    robot.require_path_start(view)
    robot.gripper("o")
    print("[집기] 카드 확인 자세로 복귀해 RG2를 열었어.", flush=True)


def prepare_handover(robot, poses, *, opening="o"):
    """실기 시작 시 그리퍼를 먼저 열고 저장한 대기 자세로 이동한다."""
    robot.require_standby()
    print("[시작 준비] RG2 열기." if opening == "o" else
          f"[시작 준비] RG2 {int(opening) / 10:g} mm 열기.", flush=True)
    robot.gripper(opening)
    restore_waiting_view(robot, poses)


def run(args):
    robot = source = None
    try:
        if args.teach or args.execute:
            poses = load_views(args.poses) if args.execute else None
            robot = HandoverRobot(args.robot_prefix.rstrip("/"))
            if args.teach:
                teach_views(robot, args.poses)
                return
            initialize_robot(robot, wait_for_enter=False)
            stored_joints = poses.get("joint_positions", {})
            robot.view_joints.update({
                tuple(poses[key]): view_joint_angles(stored_joints[key]).tolist()
                for key in VIEW_KEYS if key in stored_joints
            })
        else:
            poses = None
        calibration = load_calibration(args.calibration) if robot is not None else None

        sys.path.insert(0, str(args.bundle))
        import card_vision as vision
        import model_detectors as models

        refs = vision.load_refs(args.colors)
        params = vision.DetectParams()
        finder = models.CardFinder(models.OpenCVColorDetector(refs, params), refs, params)
        font = ImageFont.truetype(FONT_PATH, 22)
        source = vision.RealSenseSource(width=CLOSE_CAMERA_SIZE[0], height=CLOSE_CAMERA_SIZE[1])
        cv2.namedWindow(WINDOW)
        if robot is not None:
            prepare_handover(robot, poses)
        handover(robot, poses, source, finder, vision, calibration,
                 lambda overlay, subtitle: show(overlay, subtitle, font))
    finally:
        if source is not None:
            source.release()
            cv2.destroyAllWindows()
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    try:
        run(arguments())
    except KeyboardInterrupt:
        pass
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))
