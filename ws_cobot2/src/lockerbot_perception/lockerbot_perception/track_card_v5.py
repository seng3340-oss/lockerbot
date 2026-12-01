"""학습한 출입증 YOLO-seg와 공통 perception 로직으로 v5 카드 집기를 시험한다."""

import argparse
from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import adapters, core
from .handover_perception import BadgePerception
from .vendor.card_motion.track_card import (
    angular_error, load_calibration, short_edge_midpoints, transform_points,
)
from .vendor.card_motion.track_card_v2 import M0609_JOINT_MAX_DEG, PathRejected, UnexpectedStartPose
from .vendor.card_motion.track_card_v3 import (
    GRIPPER_SETTLE_SECONDS,
    MAX_PICK_DISTANCE_MM,
    PATH_TIMEOUT_SECONDS,
    capture_start_pose,
    initialize_robot,
    log_grasp_target,
    to_card_pose,
)
from .vendor.card_motion.track_card_v4 import (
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


def config_path(name):
    local = Path(__file__).resolve().parents[1] / "config" / name
    if local.is_file():
        return local
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("lockerbot_perception")) / "config" / name
    except ImportError:
        return Path(name)


def find_in_project(suffix):
    """소스/설치 위치와 현재 폴더의 상위에서 lockerbot 프로젝트 안의 파일을 찾는다."""
    suffix = Path(suffix)
    for origin in (Path(__file__).resolve(), Path.cwd()):
        for parent in (origin, *origin.parents):
            candidate = parent / suffix
            if candidate.is_file():
                return candidate
    return Path.home() / "lockerbot" / suffix


def default_weights():
    return find_in_project("training/card_train/runs/segment/team_card/weights/best.pt")


def default_face_db(backend):
    # face_test.py enroll 이 기본으로 저장하는 위치 (모델마다 파일이 따로 있음).
    return find_in_project(f"training/face_recognition_test/face_db_{backend}.npz")


@dataclass
class IdentityRules:
    """얼굴 DB 이름 → 사용자, 카드 라벨 → 사용자 연결표 (config/identities.yaml)."""
    users_by_face: dict = field(default_factory=dict)   # face_name -> (user_id, display_name)
    badge_owner: dict = field(default_factory=dict)     # badge_label -> user_id
    require_match: bool = True                          # 얼굴 주인 == 카드 주인일 때만 집기

    @classmethod
    def load(cls, path, require_match=True):
        import yaml
        data = {}
        if path is not None and Path(path).expanduser().is_file():
            with open(Path(path).expanduser(), encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
        users = data.get("users", []) or []
        return cls(
            users_by_face={str(u["face_name"]): (str(u["user_id"]), str(u.get("display_name", "")))
                           for u in users if u.get("face_name") and u.get("user_id")},
            badge_owner={str(u["badge_label"]): str(u["user_id"])
                         for u in users if u.get("badge_label") and u.get("user_id")},
            require_match=require_match,
        )

    def check_badge(self, user, label):
        """얼굴로 확인한 사람과 카드 라벨의 주인이 같은지 본다. 다르면 집지 않는다."""
        if not self.require_match:
            return
        owner = self.badge_owner.get(label)
        name = user.display_name or user.user_id
        if owner is None:
            raise RuntimeError(f"카드 '{label}'의 주인이 identities.yaml에 없어 {name}님 카드인지 확인할 수 없습니다.")
        if owner != user.user_id:
            raise RuntimeError(f"얼굴({name})과 카드('{label}') 주인이 달라 카드를 집지 않습니다.")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, default=default_weights(), help="카드 YOLO-seg best.pt")
    parser.add_argument("--poses", type=Path, default=config_path("handover_poses_v5.json"))
    parser.add_argument("--calibration", type=Path, default=config_path("handover_hand_eye.json"))
    parser.add_argument("--device", default="", help="자동, cpu 또는 0")
    parser.add_argument("--conf", type=float, default=0.70)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--timeout", type=float, default=10.0, help="각 인식 단계 제한 시간(초)")
    parser.add_argument("--card-label", default=None, help="특정 학습 클래스만 허용 (예: soeun_card)")
    parser.add_argument("--serial", default="", help="RealSense 시리얼 번호")
    parser.add_argument("--robot-prefix", default="/dsr01/dsr_controller2")
    face = parser.add_argument_group("얼굴 인식 (인사 자세에서 카드 인식 전에 실행)")
    face.add_argument("--skip-face", action="store_true", help="얼굴 인식 없이 기존처럼 카드만 인식")
    face.add_argument("--face-backend", choices=("insightface", "sface"), default="insightface")
    face.add_argument("--face-db", type=Path, default=None,
                      help="face_test.py enroll 로 만든 얼굴 DB (기본 training/face_recognition_test/face_db_<backend>.npz)")
    face.add_argument("--face-threshold", type=float, default=-1.0, help="-1 = 모델 기본값 (insightface 0.40)")
    face.add_argument("--face-margin", type=float, default=0.05)
    face.add_argument("--face-confirm", type=int, default=5, help="같은 사람이 연속으로 잡혀야 하는 프레임 수")
    face.add_argument("--identities", type=Path, default=config_path("identities.yaml"),
                      help="얼굴 이름·카드 라벨 → user_id 연결표")
    face.add_argument("--no-badge-match", action="store_true",
                      help="얼굴 주인과 카드 주인이 달라도 집기 진행")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--teach", action="store_true", help="직접교시로 대기·인사·카드 자세 저장")
    mode.add_argument("--execute", action="store_true", help="저장한 자세로 실기 집기 실행")
    mode.add_argument("--preview", action="store_true", help="카메라와 자막만 실행 (기본값)")
    args = parser.parse_args()
    if not 0 < args.conf <= 1:
        parser.error("--conf는 0보다 크고 1 이하여야 합니다")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout은 유한한 양수여야 합니다")
    if args.face_confirm < 1:
        parser.error("--face-confirm은 1 이상이어야 합니다")
    if args.face_db is None:
        args.face_db = default_face_db(args.face_backend)
    return args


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
        candidates = []
        for wrist_solution in (solution, solution ^ 1):
            answer = self.request("ik", pos=destination, sol_space=wrist_solution, ref=0)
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

            # 가장 오래 움직이는 관절을 먼저 줄이고, 같으면 전체 회전량을 비교한다.
            changes = np.abs(angles - current)
            cost = (float(np.max(changes)), float(np.linalg.norm(changes)))
            candidates.append((cost, angles))

        if not candidates:
            raise PathRejected(
                "저장한 손끝 자세와 맞는 관절 목표를 확인하지 못했어. "
                "run_v5.sh --teach로 관절각을 함께 저장해 줘."
            )
        return min(candidates, key=lambda candidate: candidate[0])[1]

    def move_camera_view(self, start, destination):
        _, solution = self.require_path_start(start)
        current = view_joint_angles(self.request("joints").pos)
        self.validate_view_target(current, start)
        self.view_joints.setdefault(tuple(start), current.tolist())
        target = self.camera_target_joints(destination, current, solution)
        biggest_turn = float(np.max(np.abs(target - current)))

        print(f"[MoveJ] 카메라 자세 이동. 최대 관절 회전 {biggest_turn:.1f}°.", flush=True)
        try:
            self.request(
                "view_movej", timeout=max(15.0, biggest_turn / VIEW_JOINT_SPEED_DEG_S + 10.0),
                pos=target.tolist(), vel=VIEW_JOINT_SPEED_DEG_S, acc=VIEW_JOINT_ACCEL_DEG_S2,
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
        frame = source.read_color()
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


def read_model_target(perception, label, robot, calibration, view, render):
    """공통 BADGE_GRASP 관측 → 짧은 변 선택 → v5 로봇 기준 CardPose."""
    before = robot.flange() if robot is not None else None
    geometry = perception.acquire_grasp(label, render)
    if robot is not None:
        after = robot.flange()
        if math.dist(before[:3], after[:3]) > 0.5 or angular_error(before, after) > 0.25:
            raise PathRejected("카드 관측 중 로봇이 움직여 집기 좌표를 사용할 수 없습니다.")
    edge = nearest_grasp_point(geometry, before, calibration, tcp_reference=view)
    if edge is None:
        raise PathRejected("카드 짧은 변의 집기점을 계산하지 못했습니다.")
    # 사용자에게 실제로 사용할 끝점을 노란 십자가로 표시합니다.
    intr = perception.last_frame.intr
    u = intr.fx * edge[0] / edge[2] + intr.ppx
    v = intr.fy * edge[1] / edge[2] + intr.ppy
    cv2.drawMarker(perception.overlay, (round(u), round(v)), (0, 255, 255),
                   cv2.MARKER_CROSS, 24, 3)
    target = to_card_pose(geometry, edge, before if robot is not None else [0.] * 6,
                          calibration if robot is not None else np.eye(4), label=label)
    if target is None:
        raise PathRejected("카드의 집기 방향이 유효하지 않습니다.")
    return target


def identify_person(perception, render):
    """인사 자세에서 얼굴 인식 모델로 누구인지 확인한다 (perception_node FACE 모드와 같은 판단)."""
    user = perception.identify_face(render)
    name = user.display_name or user.user_id
    print(f"[얼굴 인식] {name} ({user.user_id}) 유사도 {user.confidence:.2f}.", flush=True)
    render(perception.overlay, f"{name}님 확인.\n출입증 카드를 보여 주세요.")
    return user


def handover(robot, poses, perception, calibration, render, identity=None):
    countdown(perception, render, "시작 대기 · 잠시 후 카메라를 들어요.")
    if robot is not None:
        move_view(robot, poses["waiting"], poses["greeting"])

    # 1) 얼굴로 사람 확인 → 2) 같은 인사 자세에서 카드 라벨 인식 → 3) 주인 일치 확인
    user = identify_person(perception, render) if identity is not None else None
    label, overlay = perception.recognize(render)
    if user is not None:
        identity.check_badge(user, label)
    ask = f"{label} 인식 성공.\n카드를 기울여 고정하고 손을 빼 주세요."
    render(overlay, ask)
    print(f"[카드 인식] {label}. 카드 확인 자세로 이동.", flush=True)
    if robot is not None:
        move_view(robot, poses["greeting"], poses["card_view"])
        robot.require_path_start(poses["card_view"])
    countdown(perception, render, ask)

    view = poses["card_view"] if robot is not None else None
    target = read_model_target(perception, label, robot, calibration, view, render)
    if robot is None:
        xyz = ", ".join(f"{point:.1f}" for point in target.edge)
        direction = ", ".join(f"{value:.2f}" for value in target.inward)
        print(f"[미리보기] {label} | 카메라 집기점 XYZ ({xyz}) mm | 긴 축 ({direction}).",
              flush=True)
        while True:
            render(perception.overlay, f"{label} · 확정 집기점 · 카메라 XYZ ({xyz}) mm\nQ로 종료")
    robot.require_path_start(view)
    log_grasp_target(view, target)
    plan = make_approach_plan(view, target)
    if plan is None:
        raise PathRejected(f"집기점이 TCP에서 {MAX_PICK_DISTANCE_MM:.0f} mm 범위 밖이야.")
    render(perception.overlay, "노란 십자가 확정. 관절 이동으로 카드 앞 자세를 맞춥니다.")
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


def prepare_handover(robot, poses):
    """실기 시작 시 그리퍼를 먼저 열고 저장한 대기 자세로 이동한다."""
    robot.require_standby()
    print("[시작 준비] RG2 열기.", flush=True)
    robot.gripper("o")
    restore_waiting_view(robot, poses)


def run(args):
    robot = perception = camera = None
    try:
        if args.teach or args.execute:
            poses = load_views(args.poses) if args.execute else None
            robot = HandoverRobot(args.robot_prefix.rstrip("/"))
            if args.teach:
                args.poses.parent.mkdir(parents=True, exist_ok=True)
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

        # perception_node와 동일한 모델/깊이 처리. 가중치는 한 번만 불러옵니다.
        detector = adapters.YoloSegDetector(str(args.weights.expanduser()), adapters.seg_args(
            conf=args.conf, track_conf=min(0.50, args.conf), imgsz=args.imgsz, device=args.device,
        ))
        if args.card_label and args.card_label not in detector.names.values():
            raise ValueError(f"모델에 없는 카드 클래스: {args.card_label}. 실제 클래스: {detector.names}")
        identity = face = None
        if not args.skip_face:
            # 얼굴 모델도 로봇이 움직이기 전에 한 번만 불러옵니다 (perception_node FACE와 같은 어댑터).
            identity = IdentityRules.load(args.identities, require_match=not args.no_badge_match)
            face = adapters.FaceRecognizer(
                args.face_backend, str(args.face_db.expanduser()), args.face_threshold, args.face_margin,
                cpu=args.device == "cpu",
            )
            if not identity.users_by_face:
                # 연결표가 없으면 얼굴 DB 이름을 그대로 사용자 이름으로 쓰고, 카드 주인 비교는 끈다.
                print("[얼굴 인식] identities.yaml에 face_name이 없어 DB 이름을 그대로 쓰고 카드 주인 비교를 생략해.",
                      flush=True)
                identity.users_by_face = {n: (n, n) for n in face.matcher.people}
                identity.require_match = False
            missing = sorted(set(face.matcher.people) - set(identity.users_by_face))
            if missing:
                print(f"[얼굴 인식] identities.yaml에 연결되지 않은 얼굴 DB 이름: {', '.join(missing)}", flush=True)
        camera = adapters.FrameGrabber(adapters.RealSenseCamera(
            width=CLOSE_CAMERA_SIZE[0], height=CLOSE_CAMERA_SIZE[1], serial=args.serial,
        ))
        perception = BadgePerception(
            camera, detector, conf=args.conf, timeout=args.timeout, label=args.card_label,
            pose_rules=core.PoseRules(min_depth_m=MIN_CARD_DEPTH_MM / 1000),
            face=face, users_by_face=identity.users_by_face if identity else None,
            face_confirm_frames=args.face_confirm,
        )
        fonts = [FONT_PATH, "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"]
        font_path = next((p for p in fonts if Path(p).is_file()), None)
        font = ImageFont.truetype(font_path, 22) if font_path else ImageFont.load_default()
        cv2.namedWindow(WINDOW)
        if robot is not None:
            prepare_handover(robot, poses)
        handover(robot, poses, perception, calibration,
                 lambda overlay, subtitle: show(overlay, subtitle, font), identity=identity)
    finally:
        if perception is not None:
            perception.close()
        elif camera is not None:
            camera.close()
        cv2.destroyAllWindows()
        if robot is not None:
            robot.close()


def main():
    try:
        run(arguments())
    except KeyboardInterrupt:
        pass
    except (ImportError, KeyError, OSError, RuntimeError, ValueError) as error:
        sys.exit(str(error))


if __name__ == "__main__":
    main()
