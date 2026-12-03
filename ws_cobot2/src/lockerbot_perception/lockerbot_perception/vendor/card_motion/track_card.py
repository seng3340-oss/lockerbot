"""TCP 위치를 고정하고 +Z축이 카드의 위쪽 집기점을 바라보도록 돌린다.

흐름은 카드 검출 → 집기점 찾기 → 로봇 기준 좌표로 변환 → 자세 계산
→ 경로 검사 → 동기 MoveL 순서다. 이동이 끝나면 새 영상으로 다시 계산한다.
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

# 프레임을 읽은 뒤 이 시간이 지나면 새 영상으로 목표를 다시 계산한다.
MAX_FRAME_AGE = 0.75
ALIGNED_DEGREES = 0.4

# 이동을 끝내고 이 시간만큼 기다린 뒤 새 영상으로 다음 자세를 정한다.
MOVE_INTERVAL_SECONDS = 1.0
MAX_STEP_DEGREES = 5.0
TOOL_Z = (0, 0, 1)


def short_edge_midpoints(geometry):
    """카드의 양쪽 짧은 변 가운데를 카메라 기준 3D 좌표(mm)로 반환한다."""
    corners = np.asarray(geometry.get("corners_mm"), dtype=float)
    if corners.shape != (4, 3) or not np.isfinite(corners).all():
        return None
    if np.any(corners[:, 2] <= 0):
        return None

    # 꼭짓점은 순서대로 이어진다. 마주 보는 두 변씩 묶어 길이를 비교한다.
    lengths = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    if np.any(lengths <= 0):
        return None
    if lengths[0] + lengths[2] < lengths[1] + lengths[3]:
        first = (corners[0] + corners[1]) / 2
        opposite = (corners[2] + corners[3]) / 2
    else:
        first = (corners[1] + corners[2]) / 2
        opposite = (corners[3] + corners[0]) / 2

    return first, opposite


def upper_grasp_point(geometry, project):
    """카드의 긴 중심선에서 화면 위쪽에 보이는 끝점의 3D 좌표(mm)를 고른다."""
    points = short_edge_midpoints(geometry)
    if points is None:
        return None
    first, opposite = points
    # 두 끝점을 화면에 다시 찍어 본다. 영상에서는 y가 작을수록 위쪽이다.
    # 정확히 같은 높이일 때는 화면 왼쪽 끝을 고른다.
    first_x, first_y = project(first)
    opposite_x, opposite_y = project(opposite)
    if (first_y, first_x) <= (opposite_y, opposite_x):
        return first
    return opposite


def transform_points(points, flange, flange_from_camera):
    """카메라 → 로봇 손목(플랜지) → 로봇 베이스 순서로 점을 옮긴다."""
    # 체크판 보정으로 얻은 행렬에 카메라의 장착 각도와 위치 차이가 들어 있다.
    camera_rotation = flange_from_camera[:3, :3]
    camera_offset = flange_from_camera[:3, 3]
    flange_points = np.asarray(points) @ camera_rotation.T + camera_offset

    # 손목은 로봇이 돌 때 같이 움직이므로, 이번 영상의 손목 자세를 사용한다.
    flange_rotation = Rotation.from_euler("ZYZ", flange[3:], degrees=True)
    return flange_rotation.apply(flange_points) + flange[:3]


def angular_error(first, second):
    """로봇 자세 두 개가 서로 몇 도 차이 나는지 계산한다."""
    first_rotation, second_rotation = Rotation.from_euler(
        "ZYZ", [first[3:], second[3:]], degrees=True,
    )
    return math.degrees((first_rotation.inv() * second_rotation).magnitude())


def aim_error_deg(pose, target):
    """TCP의 +Z축과 목표로 향하는 방향 사이의 각도(도)를 구한다."""
    direction = np.asarray(target) - pose[:3]
    distance = np.linalg.norm(direction)
    if not np.isfinite(distance) or distance < 1e-6:
        return None

    rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True)
    tcp_z = rotation.apply(TOOL_Z)
    cross_length = np.linalg.norm(np.cross(tcp_z, direction))
    dot = float(tcp_z @ direction)
    return math.degrees(math.atan2(cross_length, dot))


def rotation_angles(rotation):
    """계산한 회전을 두산 드라이버가 받는 ZYZ 각도(도)로 바꾼다."""
    # 몇몇 자세에서 같은 회전을 여러 ZYZ 조합으로 쓸 수 있다.
    # SciPy가 반환하는 조합도 같은 회전이므로 이 경우의 경고만 숨긴다.
    with warnings.catch_warnings():
        warnings.filterwarnings(
            "ignore", message="Gimbal lock detected.*", category=UserWarning,
        )
        return rotation.as_euler("ZYZ", degrees=True).tolist()


def rotation_target(anchor, target, *, current=None, max_step_deg=None):
    """시작 XYZ에서 TCP +Z축을 목표 쪽으로 돌리는 자세를 계산한다."""
    direction = np.asarray(target) - anchor[:3]
    distance = np.linalg.norm(direction)
    if not np.isfinite(distance) or distance < 1e-6:
        return None
    direction = direction / distance

    # 현재 +Z 방향에서 목표 방향까지 필요한 가장 짧은 회전을 구한다.
    pose = anchor if current is None else current
    current_rotation = Rotation.from_euler("ZYZ", pose[3:], degrees=True)
    tcp_z = current_rotation.apply(TOOL_Z)
    axis = np.cross(tcp_z, direction)
    sine = np.linalg.norm(axis)
    cosine = float(tcp_z @ direction)

    if sine < 1e-10:
        # 정확히 반대라면 어느 쪽으로 돌지 애매하다. 이미 같은 쪽이면 자세를 유지한다.
        if cosine < 0:
            return None
        return [*anchor[:3], *pose[3:]]

    angle = math.atan2(sine, cosine)
    if max_step_deg is not None:
        # 목표가 멀면 이번에는 목표 쪽으로 최대 각도만큼만 돌린다.
        angle = min(angle, math.radians(max_step_deg))

    correction = Rotation.from_rotvec((axis / sine) * angle)
    desired_rotation = correction * current_rotation
    return [*anchor[:3], *rotation_angles(desired_rotation)]


def validate_rotation_path(current, command, joints, solve, deadline=float("inf")):
    """한 번에 보낼 회전의 중간 자세와 최종 자세를 같은 관절 구성에서 검사한다."""
    previous = np.asarray(joints, dtype=float)
    if previous.shape != (6,) or not np.isfinite(previous).all():
        return False, "현재 관절각 조회값이 유효하지 않음"
    start, finish = Rotation.from_euler("ZYZ", [current[3:], command[3:]], degrees=True)
    delta = (start.inv() * finish).as_rotvec()
    total_angle = math.degrees(np.linalg.norm(delta))
    # 약 2도마다 중간 자세를 검사하지만, 실제 이동 명령은 최종 자세로 한 번만 보낸다.
    count = max(1, math.ceil(total_angle / 2.0))
    origin = np.asarray(current[:3])
    displacement = np.asarray(command[:3]) - origin
    for index in range(1, count + 1):
        if time.monotonic() > deadline:
            return False, None
        fraction = index / count
        if index == count:
            pose = command
        else:
            rotation = start * Rotation.from_rotvec(delta * fraction)
            pose = [*(origin + displacement * fraction), *rotation_angles(rotation)]
        # IK는 이 자세를 만들려면 여섯 관절을 각각 얼마나 돌려야 하는지 계산한다.
        response = solve(pose)
        candidate = None
        if response is not None:
            candidate = np.asarray(response.conv_posj, dtype=float)
        point = f"경로 검사 {index}/{count}"
        if candidate is None or candidate.shape != (6,) or not np.isfinite(candidate).all():
            return False, f"{point}: IK 해 없음"
        # 작은 자세 변화에 관절각이 크게 튀면 그 경로로 이동하지 않는다.
        changes = np.abs(candidate - previous)
        largest = int(np.argmax(changes))
        if changes[largest] > 12:
            return False, f"{point}: J{largest + 1} {changes[largest]:.1f}° 변화 (제한 12°)"
        previous = candidate
    return True, None


def sample_card_color(frame, point, color, to_lab):
    """클릭한 카드 안쪽 작은 영역의 Lab 중앙값을 기준색으로 사용한다."""
    x, y = map(int, point)
    height, width = frame.shape[:2]
    if not (0 <= x < width and 0 <= y < height):
        return None
    patch = frame[max(0, y - 10):y + 11, max(0, x - 10):x + 11]
    lab = np.median(to_lab(patch).reshape(-1, 3), axis=0)
    # Lab의 a축 부호로 붉은색과 녹색을 구분하고 중성 배경은 등록하지 않는다.
    if not np.isfinite(lab).all() or lab[1] * (1 if color == "red" else -1) < 8:
        return None
    return {"lab": lab.tolist(), "region": "card_patch", "calibrated": True}


def matching_cards(detections, color):
    """자동 색상 모드에서는 유효한 빨강·초록 카드를 후보로 유지한다."""
    accepted = {"red", "green"} if color == "auto" else {color}
    return [
        card
        for card in detections
        if card["class"] in accepted
        and card["shape_ok"]
        and not card["ambiguous"]
        and not card["touches_border"]
    ]


def depth_status(geometry, *, min_depth_mm=300):
    """필요한 RGB-D 조건을 충족하지 못한 이유를 미리보기 화면에 표시한다."""
    if not geometry.get("ok3d"):
        return "No valid card depth"
    depth = geometry["depth_median_mm"]
    if depth < min_depth_mm:
        return f"Too close: {depth:.0f} mm (min {min_depth_mm:.0f})"
    valid = geometry["depth_valid_pct"]
    if valid < 60:
        return f"Low depth coverage: {valid:.0f}% (min 60%)"
    rms = geometry["plane_rms_mm"]
    if rms > 3:
        return f"Noisy card plane: {rms:.1f} mm (max 3.0)"
    if not geometry["size_ok"]:
        return "Card size check failed"
    return None


def consecutive_target_frames(count, command, age_seconds):
    """놓친 프레임 뒤에는 최신 목표를 연속으로 확인하고 추적을 재개한다."""
    if command is None or not 0 <= age_seconds <= MAX_FRAME_AGE:
        return 0
    return min(count + 1, 3)


def load_calibration(path):
    """실측한 카메라 광학 좌표 → 플랜지 변환을 읽는다. 평행이동 단위는 mm다."""
    matrix = np.asarray(json.loads(path.read_text())["T_flange_camera_mm"], dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("T_flange_camera_mm은 유한한 4×4 행렬이어야 해.")
    rotation = matrix[:3, :3]
    if (
        not np.allclose(matrix[3], [0, 0, 0, 1])
        or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
        or not np.isclose(np.linalg.det(rotation), 1, atol=1e-4)
    ):
        raise ValueError("보정 행렬의 회전 또는 마지막 행이 올바르지 않아.")
    return matrix


class Robot:
    """기존 Doosan 드라이버에서 자세를 읽고 동기 직선 회전을 요청한다."""

    def __init__(self, prefix, allow_motion):
        import rclpy
        from dsr_msgs2.srv import (
            GetCurrentPosj,
            GetCurrentPosx,
            GetCurrentToolFlangePosx,
            Ikin,
            MoveLine,
        )
        from rclpy.signals import SignalHandlerOptions

        self.rclpy = rclpy
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("card_tcp_tracking_probe")
        self.client = {}
        services = {
            "tcp": (GetCurrentPosx, "aux_control/get_current_posx"),
            "flange": (GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx"),
        }
        if allow_motion:
            # 보정이나 좌표 확인에서는 자세만 읽으므로 이동 서비스는 열지 않는다.
            services.update(
                joints=(GetCurrentPosj, "aux_control/get_current_posj"),
                ik=(Ikin, "motion/ikin"),
                move=(MoveLine, "motion/move_line"),
            )
        try:
            for key, (service, name) in services.items():
                client = self.node.create_client(service, f"{prefix.rstrip('/')}/{name}")
                if not client.wait_for_service(timeout_sec=3):
                    raise RuntimeError(f"ROS 서비스에 연결하지 못했어. {client.srv_name}")
                self.client[key] = client, service
        except BaseException:
            self.close()
            raise

    def request(self, key, timeout=2.0, **fields):
        client, service = self.client[key]
        # ROS에 요청을 보낸 뒤 바로 아래에서 응답을 기다린다.
        # 동기 MoveL은 드라이버가 이동을 마쳐야 응답하므로 다음 명령이 겹치지 않는다.
        future = client.call_async(service.Request(**fields))
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise RuntimeError(f"{key} 서비스 응답 시간 초과({timeout:g}s). 서비스 {client.srv_name}, 요청 {fields}")
        response = future.result()
        if response is None:
            raise RuntimeError(f"{key} 서비스 응답이 비어 있어. 서비스 {client.srv_name}, 요청 {fields}")
        if not response.success:
            if key == "ik":
                return None
            # 서버가 실패 사유(message)를 주면 그대로 보여 준다. Doosan 서비스처럼 message 가 없으면 생략.
            reason = getattr(response, "message", "")
            detail = f" 사유: {reason}" if reason else " (서버가 사유를 주지 않음)"
            raise RuntimeError(f"{key} 서비스가 실패했어.{detail} 서비스 {client.srv_name}, 요청 {fields}")
        return response

    def tcp(self):
        # 응답의 처음 여섯 값은 XYZ와 회전 각도이고, 일곱 번째는 관절 구성 번호다.
        data = list(self.request("tcp", ref=0).task_pos_info[0].data)
        if (
            len(data) < 7
            or not np.isfinite(data[:7]).all()
            or data[6] not in range(8)
        ):
            raise RuntimeError("현재 TCP 자세 또는 관절 구성 번호가 유효하지 않아.")
        return data[:6], int(data[6])

    def flange(self):
        pose = list(self.request("flange", ref=0).pos)
        if not np.isfinite(pose).all():
            raise RuntimeError("현재 플랜지 자세가 유효하지 않아.")
        return pose

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--color", choices=["auto", "red", "green"], default="auto")
    parser.add_argument("--model", choices=["opencv", "yoloe"], default="opencv")
    parser.add_argument("--weights", default="yoloe-11s-seg.pt")
    parser.add_argument("--colors", type=Path, default=Path("colors.json"))
    parser.add_argument("--calibration", type=Path)
    parser.add_argument("--robot-prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--move", action="store_true")

    args = parser.parse_args()
    if args.move and not args.calibration:
        parser.error("--move에는 실측한 --calibration 파일이 필요해.")
    return args


def run(args):
    """영상을 표시하고 실기 모드에서는 유효한 카드가 보이면 자동 추적한다."""
    sys.path.insert(0, str(args.bundle))
    import cv2
    import card_vision as vision
    import model_detectors as models

    # 시작할 때 카메라 보정 파일과 빨강·초록 카드의 기준색을 읽는다.
    matrix = load_calibration(args.calibration) if args.calibration else None
    refs = vision.load_refs(args.colors)
    for name, ref in list(refs.items()):
        if ref.get("region") == "center_patch" and abs(ref["lab"][1]) < 8:
            refs[name] = vision.load_refs(None)[name]
            print(
                f"이전에 배경에서 등록된 {name} 기준을 이번 실행에서 제외했습니다.",
                flush=True,
            )
    params = vision.DetectParams()
    vision_args = SimpleNamespace(
        prompt_mode="color",
        prompts=[],
        decide="model",
        min_score=0.0,
        conf=None,
        yoloe_weights=args.weights,
        device=None,
    )

    def build_finder():
        # R/G로 색을 새로 등록할 때도 같은 함수로 검출기를 다시 만든다.
        if args.model == "opencv":
            detector = models.OpenCVColorDetector(refs, params)
            return models.CardFinder(detector, refs, params)
        return models.build_finders(vision_args, refs, params, [args.model])[args.model]

    if args.model == "opencv":
        print("OpenCV 색상 검출을 사용합니다.", flush=True)
        if not args.colors.exists():
            print(
                "이 조명의 색 기준이 저장되지 않았어요. 화면에서 카드를 클릭하고 "
                "빨강 R 또는 초록 G를 누른 뒤 S로 저장하세요.",
                flush=True,
            )
    finder = build_finder()
    robot = source = None
    armed = args.move
    valid_frames = 0
    clicked = None
    display_size = None
    window = "Card grasp point / TCP +Z tracking"
    next_move_at = 0.0  # 첫 이동은 유효한 카드가 보이면 바로 시작할 수 있다.

    def select_color_point(event, x, y, flags, userdata):
        nonlocal clicked
        if event == cv2.EVENT_LBUTTONDOWN and display_size is not None:
            width, height = display_size
            clicked = x / width, y / height

    try:
        # 이때 읽은 TCP의 XYZ가 프로그램이 끝날 때까지 회전 중심이 된다.
        if args.calibration:
            robot = Robot(args.robot_prefix, args.move)
            anchor, _ = robot.tcp()
            print(f"고정 TCP XYZ mm = {anchor[:3]}", flush=True)
        print("D435i 연결 중...", flush=True)
        source = vision.RealSenseSource()
        if args.move:
            print(
                "D435i 영상 수신 시작. 카드 윗점을 동기 MoveL로 추적합니다. "
                "Space 일시 정지, Q 종료.",
                flush=True,
            )
        else:
            print("D435i 영상 수신 시작. 미리보기 모드. Q 종료.", flush=True)
        while True:
            # 1. 손목 자세와 카메라 프레임을 읽는다.
            flange = robot.flange() if robot else None
            image, depth = source.read()
            captured = time.monotonic()
            target = command = solution = aim = None
            camera_point = None
            status = "No color candidate: click inside card, press R/G, then S"
            if image is None:
                valid_frames = 0
                continue
            height, width = image.shape[:2]
            # 2. 카드 후보 중 검출 조건을 만족하는 카드 한 장을 고른다.
            detections = finder.find(image)
            matches = matching_cards(detections, args.color)
            overlay = image.copy()
            if not matches and detections:
                overlay = vision.draw_detections(image, detections[:4])
                status = "Color candidate rejected: check color, shape or frame border"
            if len(matches) > 1:
                overlay = vision.draw_detections(image, matches)
                status = "multiple cards: show one or select --color"
            if len(matches) == 1:
                det = matches[0]
                geometry = vision.card_3d(det, depth, source.intr)
                # 팀원 코드의 흰색 중심선 대신 아래에서 실제 집기점만 따로 표시한다.
                overlay = vision.draw_detections(
                    image, [dict(det, long_px=0)], [geometry],
                )
                problem = depth_status(geometry)
                if problem:
                    status = f'{det["class"]} detected | {problem}'
                else:
                    # 3. 팀원 코드가 계산한 3D 모서리에서 위쪽 집기점을 찾는다.
                    camera_point = upper_grasp_point(geometry, source.intr.project)
                    status = "Grasp point unavailable"

            if camera_point is not None:
                # 노란 십자가를 찍어 어떤 점을 향할지 화면에서 바로 볼 수 있게 한다.
                pixel = tuple(round(value) for value in source.intr.project(camera_point))
                cv2.drawMarker(
                    overlay, pixel, (0, 255, 255), cv2.MARKER_CROSS, 24, 3,
                )
                status = "Upper grasp point | camera preview"

                if robot:
                    current, solution = robot.tcp()
                    after = robot.flange()
                    # 촬영 전후 손목이 움직였다면 영상과 자세가 같은 순간인지 알기 어렵다.
                    flange_shift = math.dist(flange[:3], after[:3])
                    flange_turn = angular_error(flange, after)
                    fixed = math.dist(current[:3], anchor[:3]) <= 1

                    if flange_shift > 0.5 or flange_turn > 0.25:
                        status = "Wait for robot to stop"
                    elif args.move and not fixed:
                        if armed:
                            armed = False
                            print(
                                "시작 TCP의 허용 범위를 벗어나 추적을 해제했어.",
                                flush=True,
                            )
                        status = "TCP left fixed XYZ"
                    else:
                        # 4. 집기점과 TCP를 같은 로봇 베이스 좌표계에서 비교한다.
                        target = transform_points(camera_point, flange, matrix)
                        status = "base mm " + np.array2string(target, precision=1)
                        if args.move:
                            # 5. 축이 향해야 할 방향을 구해, 회전 각도만 바꾼다.
                            aim = aim_error_deg(current, target)
                            command = rotation_target(
                                anchor, target, current=current,
                                max_step_deg=MAX_STEP_DEGREES,
                            )
                            if aim is not None:
                                status += f" | TCP +Z error {aim:.2f} deg"
                            if command is None:
                                status += " | No valid rotation target"

            cv2.putText(
                overlay, status, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
                0.62, (0, 255, 255), 2,
            )

            # 6. 화면에 현재 상태를 보여주고 키 입력을 처리한다.
            frame_age = time.monotonic() - captured
            if command is not None and frame_age > MAX_FRAME_AGE:
                command = None
                status += f" | frame too old ({frame_age * 1000:.0f} ms)"
                cv2.putText(
                    overlay, status, (12, 75), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (0, 255, 255), 2,
                )
            valid_frames = consecutive_target_frames(
                valid_frames, command, time.monotonic() - captured,
            )
            if armed:
                if valid_frames < 3:
                    mode = f"WAITING FOR TARGET {valid_frames}/3"
                elif aim is not None and aim < ALIGNED_DEGREES:
                    mode = "ALIGNED"
                elif captured < next_move_at:
                    mode = f"WAITING FOR NEXT MOVE {next_move_at - captured:.1f}s"
                else:
                    mode = "TRACKING"
            else:
                mode = "PAUSED" if args.move else "PREVIEW"
            cv2.putText(
                overlay, f"{mode} | Click card + R/G | S: save | Q: quit",
                (12, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2,
            )

            # 클릭 위치는 창 크기에 대한 비율로 저장해 두고, 원본 영상 좌표로 환산한다.
            fraction = clicked or (0.5, 0.5)
            sample_point = int(fraction[0] * width), int(fraction[1] * height)
            if clicked is not None:
                cv2.drawMarker(overlay, sample_point, (255, 255, 255), cv2.MARKER_CROSS, 16, 1)
            display = vision.fit_window(overlay)
            first_frame = display_size is None
            display_size = display.shape[1], display.shape[0]
            cv2.imshow(window, display)
            if first_frame:
                cv2.setMouseCallback(window, select_color_point)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key in (ord("r"), ord("g"), ord("s")):
                armed = False
                valid_frames = 0
                if key == ord("s"):
                    vision.save_refs(args.colors, refs)
                else:
                    name = "red" if key == ord("r") else "green"
                    ref = sample_card_color(image, sample_point, name, vision.to_lab)
                    if ref is None:
                        print(
                            f"{name} 등록 보류. 카드 안쪽을 클릭한 뒤 해당 색 키를 눌러 주세요.",
                            flush=True,
                        )
                    else:
                        refs[name] = ref
                        finder = build_finder()
                        print(f"{name} 등록 완료. S를 누르면 저장됩니다.", flush=True)
                continue
            if key == ord(" ") and args.move:
                armed = not armed
                valid_frames = 0
                continue
            # 7. 유효한 프레임을 세 번 연속 본 뒤에만 실제로 움직일지 판단한다.
            if not armed or valid_frames < 3:
                continue
            if time.monotonic() - captured > MAX_FRAME_AGE:
                valid_frames = 0
                continue
            if aim is None or aim < ALIGNED_DEGREES:
                continue
            # 대기 중에도 화면은 계속 갱신한다. 대기가 끝나기 전 프레임으로는 움직이지 않는다.
            if captured < next_move_at:
                continue

            # 보낼 자세로 가는 동안 관절이 갑자기 크게 꺾이는 구간이 있는지 확인한다.
            joints = robot.request("joints").pos

            def solve_ik(pose):
                return robot.request("ik", pos=pose, sol_space=solution, ref=0)

            can_move, failure = validate_rotation_path(
                current, command, joints, solve_ik,
                deadline=captured + MAX_FRAME_AGE,
            )
            if failure:
                armed = False
                print(f"회전 보류 (관절 구성 {solution}). {failure}", flush=True)
                continue
            if not can_move or time.monotonic() - captured > MAX_FRAME_AGE:
                valid_frames = 0
                continue
            # 8. sync_type=0으로 한 번 이동하고, 이 요청이 끝날 때까지 기다린다.
            # ref=0과 mode=0은 로봇 베이스 기준의 절대 자세를 뜻한다.
            robot.request(
                "move",
                timeout=8,
                pos=command,
                vel=[10.0, 15.0],
                acc=[20.0, 15.0],  # 회전 가속도를 낮춰 출발과 정지를 완만하게 한다.
                ref=0,
                mode=0,
                sync_type=0,
                blend_type=0,
            )
            # 이동 명령을 보낸 시각이 아니라, 실제 완료 응답이 온 시각부터 센다.
            next_move_at = time.monotonic() + MOVE_INTERVAL_SECONDS
            valid_frames = 0

            # 9. 이동 중 쌓인 프레임을 버린다. 다음 이동은 새 영상에서 다시 판단한다.
            for _ in range(2):
                source.read()
            actual, _ = robot.tcp()
            # 아래 로그는 방금 명령을 보낼 때 사용한 집기점을 기준으로 계산한다.
            after_aim = aim_error_deg(actual, target)
            if after_aim is not None:
                actual_shift = math.dist(actual[:3], anchor[:3])
                print(
                    f"회전 {angular_error(current, actual):.2f}° | "
                    f"TCP +Z 오차 {aim:.2f}° → {after_aim:.2f}° | "
                    f"고정점 편차 {actual_shift:.2f} mm",
                    flush=True,
                )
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
    except (RuntimeError, ValueError, OSError, ImportError, KeyError) as exc:
        sys.exit(str(exc))
