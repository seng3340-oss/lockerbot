"""Phase-2 unknown-object inspection controller: pick -> present -> hand-gesture YRP teleop -> return to bin."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import time

_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(_ROOT), str(_ROOT / "scripts")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from return_selection_dev.unknown_object_sim import collision, geometry, robot, scene
from scripts.lab_hand_teleop import (
    InspectCameraConfig,
    LatestFrameCapture,
    MediaPipeHandTracker,
    PinchClutchTeleop,
    draw_hand_overlay,
    resolve_camera_device,
)
from scripts.lab_unknown_scan import (
    LAB_CONTROLLER_J5_MAX_DEG,
    PATH_CLEARANCE_MARGIN_M,
    as_matrix,
    as_pose,
    build_scan_world,
    close_with_feedback,
    require_grip_width,
)


PRESENT_J5_MAX_DEG = 125.0
TELEOP_J5_MAX_DEG = 130.0
TELEOP_MAX_JOINT_STEP_DEG = 18.0
TELEOP_CLEARANCE_MARGIN_M = 0.018
TELEOP_SELF_COLLISION_MARGIN_M = 0.022
TELEOP_GRIP_SLIP_LIMIT_MM = 6.0


def _normalize_mount(calibration):
    mount = np.asarray(calibration, float).copy()
    if np.linalg.norm(mount[:3, 3]) > 2.0:
        mount[:3, 3] /= 1000.0
    return mount


def _make_placeholder_frame(title, subtitle, size=(640, 360)):
    w, h = size
    img = np.full((h, w, 3), (36, 46, 56), dtype=np.uint8)
    cv2.putText(img, title, (28, h // 2 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (235, 242, 248), 2, cv2.LINE_AA)
    cv2.putText(img, subtitle, (28, h // 2 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (165, 185, 202), 1, cv2.LINE_AA)
    return img


def plan_inspect_presentation_pose(arm, calibration, config, workcell=None, *, width_mm=40.0):
    """Find a collision-free presentation pose centered at ``config.pivot_base_m()`` with maximum wrist freedom."""
    wc = scene.Workcell() if workcell is None else workcell
    mount = _normalize_mount(calibration)
    q_current = np.asarray(arm.request("joints").pos, float)
    tcp, sol_current = arm.tcp()
    T_flange = as_matrix(arm.flange())
    sim_mount = geometry.invert(robot.flange_pose(q_current)) @ T_flange @ mount

    pivot = config.pivot_base_m()
    geo = robot.RobotGeometry()
    world = build_scan_world(wc)
    preferred = (sol_current, sol_current ^ 1)
    alternatives = tuple(s for s in range(8) if s not in preferred)

    for solutions in (preferred, alternatives):
        candidates = []
        for yaw_deg in (0., 30., -30., 60., -60., 90., -90., 180.):
            R_down = Rotation.from_euler("z", yaw_deg, degrees=True).as_matrix() @ np.diag([1., -1., -1.])
            T_tcp = geometry.make_transform(R_down, pivot)
            target = as_pose(T_tcp)
            for cost, sol, goal in arm.camera_ik_options(target, q_current, solutions):
                if abs(goal[4]) <= PRESENT_J5_MAX_DEG:
                    # Prefer J5 near 90 deg for symmetric pitch/roll headroom, with small joint travel.
                    score = abs(abs(goal[4]) - 90.0) + 0.25 * cost[0]
                    candidates.append((score, target, goal, T_tcp))
        for _, target, goal, T_tcp in sorted(candidates, key=lambda item: item[0]):
            clr, _ = collision.configuration_clearance(world, geo, goal, width_mm / 1000., sim_mount)
            if clr < PATH_CLEARANCE_MARGIN_M:
                continue
            ok, _, _ = collision.path_clearance(
                world, geo, q_current, goal, width_mm / 1000., sim_mount,
                margin_m=PATH_CLEARANCE_MARGIN_M, max_step_deg=5.0, check_model_limits=False,
            )
            if not ok:
                continue
            self_ok, _, _ = collision.self_collision_free(
                geo, q_current, goal, width_mm / 1000., sim_mount, margin_m=0.025,
            )
            if not self_ok:
                continue
            return target, goal.tolist(), T_tcp
    raise RuntimeError("검사 카메라 앞 제시 자세를 찾지 못했습니다.")


def validate_teleop_target(T_tcp_target, q_seed, world, geo, sim_mount, flange_to_grip, width_m):
    """Fast per-tick safety gate: virtual IK + J5 singularity + collision + self-collision."""
    T_flange = np.asarray(T_tcp_target, float) @ geometry.invert(flange_to_grip)
    sol = robot.solve_ik(T_flange, [np.asarray(q_seed, float)], tol_mm=2.0, tol_deg=1.0)
    if sol is None:
        return False, None, "IK 범위 밖"
    q_next = sol[0]
    if abs(q_next[4]) > TELEOP_J5_MAX_DEG or abs(q_next[4]) < 12.0:
        return False, None, f"J5 안전 범위 밖 ({q_next[4]:.1f}°)"
    if float(np.max(np.abs(q_next - q_seed))) > TELEOP_MAX_JOINT_STEP_DEG:
        return False, None, "관절 급변 감지"
    clr, part = collision.configuration_clearance(world, geo, q_next, width_m, sim_mount)
    if clr < TELEOP_CLEARANCE_MARGIN_M:
        return False, None, f"작업대 간섭 위험 ({part}: {clr * 1000:.1f} mm)"
    self_dist, pair = collision.self_collision_clearance(geo, q_next, width_m, sim_mount)
    if self_dist < TELEOP_SELF_COLLISION_MARGIN_M:
        return False, None, f"자기 충돌 위험 ({pair}: {self_dist * 1000:.1f} mm)"
    return True, q_next, "OK"


def _open_capture(device_spec, *, width=640, height=480, latest_only=False):
    source = resolve_camera_device(device_spec)
    if source is None:
        return None
    backend = cv2.CAP_V4L2 if isinstance(source, str) else cv2.CAP_ANY
    cap = cv2.VideoCapture(source, backend)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return LatestFrameCapture(cap) if latest_only else cap


def _make_servo_params(teleop_cfg):
    return SimpleNamespace(
        max_speed=float(teleop_cfg.max_lin_speed_mm_s),
        max_ang_speed=float(teleop_cfg.max_ang_speed_deg_s),
        accel=max(180.0, float(teleop_cfg.max_lin_speed_mm_s) * 2.6),
        ang_accel=max(120.0, float(teleop_cfg.max_ang_speed_deg_s) * 4.0),
    )


def _halt_servol_and_sync(arm, teleop):
    """Stop ongoing servol smoothly (DR_SSTO) when clutch releases and align teleop to actual TCP pose."""
    try:
        arm.request("move_stop", timeout=0.5, stop_mode=2)
    except RuntimeError:
        pass
    try:
        curr_pose, _ = arm.tcp()
        teleop.sync_to_tcp(as_matrix(curr_pose))
    except Exception:  # noqa: BLE001
        pass


def _target_changed(prev_T, next_T, *, pos_mm=0.25, ang_deg=0.20):
    if prev_T is None:
        return True
    pos_delta_mm = float(np.linalg.norm(next_T[:3, 3] - prev_T[:3, 3])) * 1000.0
    if pos_delta_mm >= pos_mm:
        return True
    rot_deg = math.degrees(float(np.linalg.norm(Rotation.from_matrix(next_T[:3, :3] @ prev_T[:3, :3].T).as_rotvec())))
    return rot_deg >= ang_deg


class UnknownInspectController:
    """Executes the full admin unknown-object inspection lifecycle on the lab robot thread."""

    def __init__(self, arm, calibration, config, store, panel, *, restore_waiting, tracker_factory=None):
        self.arm = arm
        self.calibration = _normalize_mount(calibration)
        self.config = config if hasattr(config, "camera_rotation_base") else InspectCameraConfig.load(config)
        self.store = store
        self.panel = panel
        self.restore_waiting = restore_waiting
        self.tracker_factory = tracker_factory or MediaPipeHandTracker
        self.workcell = scene.Workcell()
        self.geometry = robot.RobotGeometry()
        self.world = build_scan_world(self.workcell)
        self.width_sample = None
        self._sub = None

    def _subscribe_gripper(self):
        if getattr(self.arm, "node", None) is None:
            return
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState

        def on_width(msg):
            if "finger_joint" not in msg.name:
                return
            idx = msg.name.index("finger_joint")
            if idx < len(msg.position):
                angle = msg.position[idx]
                width = 2000 * (math.cos(angle + 0.76794) * 0.055 - 0.0144 + 0.108505 * math.cos(1.41371))
                self.width_sample = (time.monotonic(), width)

        self._sub = self.arm.node.create_subscription(JointState, "/onrobot_joint_states", on_width, qos_profile_sensor_data)

    def _unsubscribe_gripper(self):
        if self._sub is not None and getattr(self.arm, "node", None) is not None:
            try:
                self.arm.node.destroy_subscription(self._sub)
            except Exception:  # noqa: BLE001
                pass
            self._sub = None

    def settled_width(self):
        started = time.monotonic()
        previous = None
        while time.monotonic() - started < 4.0:
            self.arm.rclpy.spin_once(self.arm.node, timeout_sec=0.12)
            sample = self.width_sample
            if sample is None or sample[0] <= started or sample == previous:
                continue
            if previous and sample[0] - previous[0] >= 0.20:
                if abs(sample[1] - previous[1]) < 1.5 and math.isfinite(sample[1]):
                    return sample[1]
                previous = sample
            elif previous is None:
                previous = sample
        raise RuntimeError("RG2 폭 피드백을 확인하지 못했습니다.")

    def latest_width_nonblocking(self):
        if getattr(self.arm, "rclpy", None) is not None and getattr(self.arm, "node", None) is not None:
            self.arm.rclpy.spin_once(self.arm.node, timeout_sec=0.0)
        return None if self.width_sample is None else self.width_sample[1]

    def _move_joint_checked(self, target_pose, width_mm, *, goal_joints=None, speed=14.0):
        from track_card_v4 import verify_move_arrival

        q_curr = np.asarray(self.arm.request("joints").pos, float)
        curr_tcp, sol_curr = self.arm.tcp()
        T_flange = as_matrix(self.arm.flange())
        sim_mount = geometry.invert(robot.flange_pose(q_curr)) @ T_flange @ self.calibration

        if goal_joints is None:
            preferred = (sol_curr, sol_curr ^ 1)
            alternatives = tuple(s for s in range(8) if s not in preferred)
            chosen = None
            for solutions in (preferred, alternatives):
                for _, _, cand in sorted(self.arm.camera_ik_options(target_pose, q_curr, solutions), key=lambda o: o[0]):
                    if abs(cand[4]) > LAB_CONTROLLER_J5_MAX_DEG:
                        continue
                    ok, _, _ = collision.path_clearance(
                        self.world, self.geometry, q_curr, cand, width_mm / 1000., sim_mount,
                        margin_m=PATH_CLEARANCE_MARGIN_M, max_step_deg=4.0, check_model_limits=False,
                    )
                    if not ok:
                        continue
                    self_ok, _, _ = collision.self_collision_free(
                        self.geometry, q_curr, cand, width_mm / 1000., sim_mount, margin_m=0.025,
                    )
                    if self_ok:
                        chosen = cand
                        break
                if chosen is not None:
                    break
            if chosen is None:
                raise RuntimeError("안전한 관절 이동 경로를 찾지 못했습니다.")
            goal = np.asarray(chosen, float)
        else:
            goal = np.asarray(goal_joints, float)
            ok, _, where = collision.path_clearance(
                self.world, self.geometry, q_curr, goal, width_mm / 1000., sim_mount,
                margin_m=PATH_CLEARANCE_MARGIN_M, max_step_deg=4.0, check_model_limits=False,
            )
            if not ok:
                raise RuntimeError(f"관절 경로 간섭: {where[0]}")
            self_ok, dist, pair = collision.self_collision_free(
                self.geometry, q_curr, goal, width_mm / 1000., sim_mount, margin_m=0.025,
            )
            if not self_ok:
                raise RuntimeError(f"자기 충돌 위험({pair}: {dist * 1000:.1f} mm)")

        self.arm.require_path_start(curr_tcp)
        max_rot = float(np.max(np.abs(goal - q_curr)))
        timeout = max(30.0, 2.0 * max_rot / speed + 15.0)
        self.arm.request("view_movej", timeout=timeout, pos=goal.tolist(), vel=speed, acc=20.0,
                         radius=0.0, mode=0, sync_type=0)
        verify_move_arrival(self.arm, target_pose)

    def _update_status(self, item, phase, **fields):
        payload = {
            "item_id": item["item_id"],
            "owner_name": item.get("owner_name", ""),
            "stored_at_text": item.get("stored_at", ""),
            "phase": phase,
            "engaged": False,
            "hand_detected": False,
            "pinch_ratio": 1.0,
            "yrp_deg": [0.0, 0.0, 0.0],
            "limit_hit": False,
            "inspect_cam_ready": False,
            "hand_cam_ready": False,
            "servol_ready": False,
            "message": "",
        }
        payload.update(fields)
        self.panel.update(drawer="inspecting", level="unknown", inspect=payload)

    def _return_item_to_bin(self, item, place_above, place_target, held_width, opening):
        from track_card_v4 import verify_move_arrival

        self._update_status(item, "returning", message="확인 완료 · 물체를 보관함 원위치로 돌려놓습니다.")
        self._move_joint_checked(place_above, held_width, speed=14.0)
        if not self.arm.check_segments(place_above, (place_target, place_above), deadline=time.monotonic() + 12.0):
            raise RuntimeError("원위치 하강 직선 경로 검사 시간 초과")
        self.arm.move(place_target, speed_mm_s=10.0)
        verify_move_arrival(self.arm, place_target)
        release_open = min(105.0, max(opening, held_width + 15.0))
        self.arm.gripper(str(round(release_open * 10)))
        released_width = self.settled_width()
        if released_width < held_width + 3.0:
            raise RuntimeError("원위치 적재 후 RG2가 충분히 열리지 않았습니다.")
        self.arm.move(place_above, speed_mm_s=15.0)
        verify_move_arrival(self.arm, place_above)

    def run(self, item_id):
        from track_card_v4 import verify_move_arrival

        item = self.store.get_item(item_id)
        if item is None:
            raise RuntimeError(f"미인증 물체 기록을 찾지 못했습니다: {item_id}")
        grasp_plan = item.get("grasp_plan") or {}
        place_above = grasp_plan.get("place_above")
        place_target = grasp_plan.get("place_target")
        if not place_above or not place_target:
            raise RuntimeError("저장된 파지·적재 계획이 없어 살펴보기를 실행할 수 없습니다.")

        expected = float(grasp_plan["grip_width_m"]) * 1000.0
        opening = float(grasp_plan["open_width_m"]) * 1000.0
        self.panel.clear_inspect_events()
        self.store.set_status(item_id, "INSPECTING")
        self._subscribe_gripper()

        holding = False
        held_width = expected
        servol = None
        hand_cap = None
        inspect_cap = None
        tracker = None

        try:
            # 1. Pick selected item from unknown-object bin using stored grasp plan.
            self._update_status(item, "picking", message="보관함에서 선택한 미인증 물체를 파지하는 중입니다.")
            self.arm.require_standby()
            self.arm.gripper(str(round(opening * 10)))
            for _ in range(16):
                self.arm.gripper("d")
            for _ in range(4):
                self.arm.gripper("i")
            actual_open = self.settled_width()
            if abs(actual_open - opening) > 7.0:
                raise RuntimeError("RG2 벌림 폭이 지령과 일치하지 않습니다.")
            self._move_joint_checked(place_above, opening, speed=14.0)
            if not self.arm.check_segments(place_above, (place_target, place_above), deadline=time.monotonic() + 12.0):
                raise RuntimeError("보관함 픽업 직선 경로 검사 시간 초과")
            self.arm.move(place_target, speed_mm_s=8.0)
            verify_move_arrival(self.arm, place_target)
            held_width = close_with_feedback(self.arm, self.settled_width, expected, actual_open)
            holding = True
            self.arm.move(place_above, speed_mm_s=12.0)
            verify_move_arrival(self.arm, place_above)
            lifted_width = require_grip_width(self.settled_width(), expected)
            if abs(lifted_width - held_width) > 4.0:
                raise RuntimeError("보관함에서 들어 올린 뒤 파지 폭이 변했습니다.")

            # 2. Present in front of floor-mounted inspection camera.
            self._update_status(item, "presenting", message="검사 카메라 앞 제시 위치로 이동합니다.")
            present_pose, present_joints, T_tcp_0 = plan_inspect_presentation_pose(
                self.arm, self.calibration, self.config, self.workcell, width_mm=held_width,
            )
            self._move_joint_checked(present_pose, held_width, goal_joints=present_joints, speed=14.0)

            # 3. Open laptop hand webcam, optional floor inspection camera, and Doosan servol stream.
            hand_cap = _open_capture(self.config.hand_camera, width=640, height=480, latest_only=True)
            inspect_cap = (
                _open_capture(self.config.device, width=640, height=480, latest_only=True)
                if self.config.device is not None else None
            )
            if hand_cap is not None:
                tracker = self.tracker_factory()

            servol_ready = False
            try:
                from card_follow import ServolStream, robot_mode

                if robot_mode(self.arm) == 1:
                    servol = ServolStream(self.arm)
                    servol_ready = True
            except Exception as error:  # noqa: BLE001
                print(f"[살펴보기 servol 비활성] {error}", flush=True)

            # Build real-time teleop state & kinematics reference
            q_live = np.asarray(self.arm.request("joints").pos, float)
            tcp_live, _ = self.arm.tcp()
            T_flange_live = as_matrix(self.arm.flange())
            flange_to_grip = geometry.invert(T_flange_live) @ as_matrix(tcp_live)
            sim_mount = geometry.invert(robot.flange_pose(q_live)) @ T_flange_live @ self.calibration

            teleop = PinchClutchTeleop(self.config.camera_rotation_base(), self.config.teleop)
            pivot = self.config.pivot_base_m()
            teleop.reset(T_tcp_0, pivot)
            servo_params = _make_servo_params(self.config.teleop)
            period = 1.0 / max(5.0, float(self.config.teleop.rate_hz))
            inspect_placeholder = _make_placeholder_frame(
                "Inspection Camera Not Connected",
                "Plug USB cam and set config/lab/inspect-camera.json or --inspect-camera",
            )
            hand_placeholder = _make_placeholder_frame(
                "Laptop Hand Webcam Unavailable",
                "Check --hand-camera device index",
            )
            was_moving = False
            last_sent_T = None

            # 4. Real-time teleop loop until admin clicks Finish.
            while not self.panel.inspect_stop_event.is_set():
                t0 = time.monotonic()

                if self.panel.inspect_reset_event.is_set():
                    self.panel.inspect_reset_event.clear()
                    if servol is not None:
                        servol.end()
                    self._update_status(item, "presenting", message="초기 제시 자세로 재정렬하는 중입니다.")
                    self._move_joint_checked(present_pose, held_width, goal_joints=present_joints, speed=14.0)
                    teleop.reset(T_tcp_0, pivot)
                    q_live = np.asarray(self.arm.request("joints").pos, float)
                    was_moving = False
                    last_sent_T = None

                # Inspect camera frame
                if inspect_cap is not None:
                    ok_i, frame_i = inspect_cap.read()
                    if ok_i and frame_i is not None:
                        self.panel.publish_inspect_frame("inspect", frame_i)
                else:
                    self.panel.publish_inspect_frame("inspect", inspect_placeholder)

                # Hand webcam + MediaPipe 21-keypoint detection
                obs = None
                if hand_cap is not None and tracker is not None:
                    ok_h, frame_h = hand_cap.read()
                    if ok_h and frame_h is not None:
                        obs = tracker.detect(frame_h)
                        out = teleop.update(obs, now=t0)
                        vis = draw_hand_overlay(frame_h, obs, out)
                        self.panel.publish_inspect_frame("hand", vis)
                    else:
                        out = teleop.update(None, now=t0)
                else:
                    out = teleop.update(None, now=t0)
                    self.panel.publish_inspect_frame("hand", hand_placeholder)

                # Grip slip safety guard
                live_w = self.latest_width_nonblocking()
                slip_warning = live_w is not None and abs(live_w - held_width) > TELEOP_GRIP_SLIP_LIMIT_MM
                limit_hit = bool(out.limit_hit)
                status_msg = out.status_text

                if slip_warning:
                    status_msg = f"파지 폭 변화 감지({live_w:.1f} mm) · 회전 일시 중단"
                    if servol is not None and was_moving:
                        _halt_servol_and_sync(self.arm, teleop)
                        was_moving = False
                        last_sent_T = None
                elif out.should_move and out.target_T_tcp is not None:
                    if _target_changed(last_sent_T, out.target_T_tcp):
                        q_live = np.asarray(self.arm.request("joints").pos, float)
                        safe, q_next, reason = validate_teleop_target(
                            out.target_T_tcp, q_live, self.world, self.geometry,
                            sim_mount, flange_to_grip, held_width / 1000.0,
                        )
                        if not safe:
                            limit_hit = True
                            status_msg = f"안전 한계 도달 · {reason}"
                            if servol is not None and was_moving:
                                _halt_servol_and_sync(self.arm, teleop)
                                was_moving = False
                                last_sent_T = None
                        elif servol is not None:
                            servol.publish_servol(as_pose(out.target_T_tcp), servo_params, scale=1.0)
                            q_live = q_next
                            last_sent_T = out.target_T_tcp.copy()
                            was_moving = True
                        else:
                            status_msg = f"{out.status_text} (자율 모드에서 로봇 추종)"
                elif servol is not None and was_moving:
                    _halt_servol_and_sync(self.arm, teleop)
                    was_moving = False
                    last_sent_T = None

                self._update_status(
                    item,
                    "teleop",
                    engaged=out.engaged,
                    hand_detected=out.hand_detected,
                    pinch_ratio=round(out.pinch_ratio, 3),
                    yrp_deg=list(out.yrp_deg),
                    limit_hit=limit_hit,
                    inspect_cam_ready=inspect_cap is not None,
                    hand_cam_ready=hand_cap is not None,
                    servol_ready=servol_ready,
                    message=status_msg,
                )
                elapsed = time.monotonic() - t0
                if elapsed < period:
                    self.panel.inspect_stop_event.wait(period - elapsed)
        finally:
            if servol is not None:
                try:
                    servol.end()
                except Exception as error:  # noqa: BLE001
                    print(f"[살펴보기 servol 종료] {error}", flush=True)
            if tracker is not None:
                tracker.close()
            if hand_cap is not None:
                hand_cap.release()
            if inspect_cap is not None:
                inspect_cap.release()
            try:
                if holding:
                    self._return_item_to_bin(item, place_above, place_target, held_width, opening)
                    holding = False
                self.restore_waiting()
            finally:
                self.store.set_status(item_id, "STORED")
                self._unsubscribe_gripper()
                self.panel.drop_inspect_images()
                self.panel.update(drawer="idle", level=None, inspect=None)


def run_in_place_hand_teleop_test(argv=None):
    """Standalone test: rotate the robot in place from its CURRENT pose using laptop webcam hand gestures."""
    import argparse
    from pathlib import Path
    from scripts import lab_entry as lab

    parser = argparse.ArgumentParser(description="현재 로봇 자세에서 제자리 손 제스처 3축 회전 테스트")
    parser.add_argument("--prefix", default="/dsr01/dsr_controller2")
    parser.add_argument("--hand-camera", default=None, help="노트북 웹캠 번호 또는 /dev/videoN (기본 config 값 0)")
    parser.add_argument("--inspect-config", type=Path, default=lab.LAB_CONFIG / "inspect-camera.json")
    parser.add_argument("--calibration", type=Path, default=lab.PERCEPTION_CONFIG / "handover_hand_eye.json")
    parser.add_argument("--no-window", action="store_true", help="OpenCV 미리보기 창 없이 터미널 로그만 출력")
    args = parser.parse_args(argv)

    lab.configure_imports()
    from card_follow import ServolStream, robot_mode
    from track_card import load_calibration
    from track_card_v4 import stop_if_needed

    cfg = InspectCameraConfig.load(args.inspect_config, hand_camera_override=args.hand_camera)
    mount = _normalize_mount(load_calibration(args.calibration))
    wc = scene.Workcell()
    geo = robot.RobotGeometry()
    world = build_scan_world(wc)

    arm = None
    servol = None
    cap = None
    tracker = None
    try:
        arm = lab.open_robot(args)
        arm.require_standby()
        if arm.request("tcp_name").info != "grip":
            raise RuntimeError("활성 TCP를 grip으로 지정하세요.")
        if robot_mode(arm) != 1:
            raise RuntimeError("servol 테스트는 컨트롤러 자율(AUTONOMOUS) 모드에서만 동작합니다.")

        tcp_0, _ = arm.tcp()
        q_0 = np.asarray(arm.request("joints").pos, float)
        T_flange_0 = as_matrix(arm.flange())
        T_tcp_0 = as_matrix(tcp_0)
        flange_to_grip = geometry.invert(T_flange_0) @ T_tcp_0
        sim_mount = geometry.invert(robot.flange_pose(q_0)) @ T_flange_0 @ mount
        pivot = T_tcp_0[:3, 3].copy()

        cap = _open_capture(cfg.hand_camera, width=640, height=480, latest_only=True)
        if cap is None:
            raise RuntimeError(f"손 추적 웹캠을 열지 못했습니다: {cfg.hand_camera}")
        tracker = MediaPipeHandTracker()
        servol = ServolStream(arm)

        teleop = PinchClutchTeleop(cfg.camera_rotation_base(), cfg.teleop)
        teleop.reset(T_tcp_0, pivot)
        servo_params = _make_servo_params(cfg.teleop)
        period = 1.0 / max(5.0, float(cfg.teleop.rate_hz))
        was_moving = False
        last_sent_T = None
        print(
            f"[제자리 손 제스처 테스트 시작] 현재 TCP {[round(v, 1) for v in tcp_0[:3]]} mm 기준 제자리 회전\n"
            "  · 엄지-검지를 오므린 상태로 회전 → 로봇 추종 | 벌리면 즉시 정지\n"
            "  · 창에서 r: 시작 자세로 복귀 · q / Esc / Ctrl+C: 종료",
            flush=True,
        )
        while True:
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            obs = tracker.detect(frame)
            out = teleop.update(obs, now=t0)
            limit_hit = bool(out.limit_hit)

            if out.should_move and out.target_T_tcp is not None:
                if _target_changed(last_sent_T, out.target_T_tcp):
                    q_live = np.asarray(arm.request("joints").pos, float)
                    safe, _, reason = validate_teleop_target(
                        out.target_T_tcp, q_live, world, geo, sim_mount, flange_to_grip, 0.04,
                    )
                    if not safe:
                        limit_hit = True
                        out.limit_hit = True
                        out.status_text = f"LIMIT: {reason}"
                        if was_moving:
                            _halt_servol_and_sync(arm, teleop)
                            was_moving = False
                            last_sent_T = None
                    else:
                        servol.publish_servol(as_pose(out.target_T_tcp), servo_params, scale=1.0)
                        last_sent_T = out.target_T_tcp.copy()
                        was_moving = True
            elif was_moving:
                _halt_servol_and_sync(arm, teleop)
                was_moving = False
                last_sent_T = None

            if not args.no_window:
                vis = draw_hand_overlay(frame, obs, out)
                cv2.imshow("LockerBot In-Place Hand Teleop Test (r: reset, q: quit)", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    servol.end()
                    arm.request("view_movej", timeout=20.0, pos=q_0.tolist(), vel=14.0, acc=20.0,
                                radius=0.0, mode=0, sync_type=0)
                    teleop.reset(T_tcp_0, pivot)
                    was_moving = False
                    last_sent_T = None
            elapsed = time.monotonic() - t0
            if elapsed < period:
                time.sleep(period - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        if servol is not None:
            try:
                servol.end()
            except Exception:  # noqa: BLE001
                pass
        if tracker is not None:
            tracker.close()
        if cap is not None:
            cap.release()
        if not args.no_window:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        if arm is not None:
            try:
                stop_if_needed(arm)
            except Exception:  # noqa: BLE001
                pass
            arm.close()


if __name__ == "__main__":
    run_in_place_hand_teleop_test()
