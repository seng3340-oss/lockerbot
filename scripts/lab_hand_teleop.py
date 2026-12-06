"""Hand-keypoint pinch-clutch and camera-frame 3-axis (Yaw/Roll/Pitch) teleoperation engine.

Designed for LockerBot Phase-2 unknown-object inspection:
  1. Tracks 21 3D hand landmarks from the laptop webcam via MediaPipe Hand Landmarker.
  2. Uses normalized thumb-tip (#4) to index-tip (#8) pinch distance with hysteresis + debounce
     as a clutch: pinch closed = engage robot rotation, pinch open = freeze immediately.
  3. Maps relative 3D hand orientation (SO(3)) into the floor-mounted inspection camera frame
     and pivots the robot TCP around the held object's centre so the item rotates in place.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_INSPECT_CAMERA_CONFIG = ROOT / "config/lab/inspect-camera.json"
DEFAULT_HAND_LANDMARKER_MODEL = ROOT / "config/lab/models/hand_landmarker.task"

# MediaPipe 21-landmark indices
WRIST = 0
THUMB_TIP = 4
INDEX_MCP = 5
INDEX_TIP = 8
MIDDLE_MCP = 9
PINKY_MCP = 17

HAND_CONNECTIONS = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
)


@dataclass
class TeleopParams:
    pinch_engage_ratio: float = 0.44
    pinch_release_ratio: float = 0.50
    pinch_debounce_s: float = 0.05
    hand_loss_timeout_s: float = 0.15
    deadzone_deg: float = 1.8
    gain: float = 1.05
    filter_alpha: float = 0.28
    max_yaw_deg: float = 110.0
    max_pitch_deg: float = 55.0
    max_roll_deg: float = 55.0
    max_step_deg: float = 4.5
    max_ang_speed_deg_s: float = 42.0
    max_lin_speed_mm_s: float = 90.0
    rate_hz: float = 22.0


@dataclass
class InspectCameraConfig:
    device: int | str | None = None
    hand_camera: int | str | None = 0
    camera_position_base_m: np.ndarray = field(default_factory=lambda: np.array([0.22, -0.585, 0.005], float))
    camera_look_dir_base: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.80, 0.60], float))
    presentation_distance_m: float = 0.32
    camera_box_center_m: np.ndarray = field(default_factory=lambda: np.array([0.22, -0.585, -0.005], float))
    camera_box_size_m: np.ndarray = field(default_factory=lambda: np.array([0.09, 0.07, 0.06], float))
    T_base_cam: np.ndarray | None = None
    teleop: TeleopParams = field(default_factory=TeleopParams)

    @classmethod
    def load(cls, path=None, *, device_override=None, hand_camera_override=None):
        cfg_path = Path(path) if path is not None else DEFAULT_INSPECT_CAMERA_CONFIG
        raw = {}
        if cfg_path.is_file():
            raw = json.loads(cfg_path.read_text(encoding="utf-8"))
        teleop_raw = raw.get("teleop") or {}
        valid_fields = TeleopParams.__dataclass_fields__.keys()
        teleop = TeleopParams(**{k: float(v) for k, v in teleop_raw.items() if k in valid_fields})
        device = raw.get("device") if device_override is None else device_override
        hand_cam = raw.get("hand_camera", 0) if hand_camera_override is None else hand_camera_override
        T_cam = raw.get("T_base_cam")
        return cls(
            device=device,
            hand_camera=hand_cam,
            camera_position_base_m=np.asarray(raw.get("camera_position_base_m", [0.22, -0.585, 0.005]), float),
            camera_look_dir_base=np.asarray(raw.get("camera_look_dir_base", [0.0, 0.80, 0.60]), float),
            presentation_distance_m=float(raw.get("presentation_distance_m", 0.32)),
            camera_box_center_m=np.asarray(raw.get("camera_box_center_m", [0.22, -0.585, -0.005]), float),
            camera_box_size_m=np.asarray(raw.get("camera_box_size_m", [0.09, 0.07, 0.06]), float),
            T_base_cam=None if T_cam is None else np.asarray(T_cam, float),
            teleop=teleop,
        )

    def camera_rotation_base(self):
        """Return 3x3 R_base_cam with columns (X_right, Y_down, Z_look) in BASE frame."""
        if self.T_base_cam is not None and self.T_base_cam.shape == (4, 4):
            return self.T_base_cam[:3, :3].copy()
        z_cam = np.asarray(self.camera_look_dir_base, float)
        norm = float(np.linalg.norm(z_cam))
        if norm < 1e-6:
            z_cam = np.array([0.0, 0.80, 0.60], float)
            norm = float(np.linalg.norm(z_cam))
        z_cam = z_cam / norm
        world_up = np.array([0.0, 0.0, 1.0], float)
        x_cam = np.cross(z_cam, world_up)
        if float(np.linalg.norm(x_cam)) < 1e-5:
            x_cam = np.array([1.0, 0.0, 0.0], float)
        else:
            x_cam = x_cam / float(np.linalg.norm(x_cam))
        y_cam = np.cross(z_cam, x_cam)
        y_cam = y_cam / float(np.linalg.norm(y_cam))
        return np.column_stack((x_cam, y_cam, z_cam))

    def camera_origin_base_m(self):
        if self.T_base_cam is not None and self.T_base_cam.shape == (4, 4):
            return self.T_base_cam[:3, 3].copy()
        return self.camera_position_base_m.copy()

    def pivot_base_m(self):
        """Object presentation centre in BASE metres along the inspection camera's optical axis."""
        z_cam = self.camera_rotation_base()[:, 2]
        return self.camera_origin_base_m() + float(self.presentation_distance_m) * z_cam


def list_v4l2_cameras():
    """List available Linux V4L2 capture devices as [(dev_path, name, index)]."""
    devices = []
    root = Path("/sys/class/video4linux")
    if not root.is_dir():
        return devices
    for folder in sorted(root.glob("video*"), key=lambda p: int(p.name[5:]) if p.name[5:].isdigit() else 9999):
        try:
            name = (folder / "name").read_text(encoding="utf-8").strip()
            idx = int((folder / "index").read_text(encoding="utf-8").strip() or 0)
        except (OSError, ValueError):
            continue
        devices.append((f"/dev/{folder.name}", name, idx))
    return devices


def resolve_camera_device(spec):
    """Resolve an int index, /dev/videoN path, or partial V4L2 device name to an OpenCV capture source."""
    if spec is None:
        return None
    if isinstance(spec, int):
        return spec
    text = str(spec).strip()
    if not text:
        return None
    if text.isdecimal():
        return int(text)
    if text.startswith("/dev/"):
        return text
    matches = [dev for dev, name, idx in list_v4l2_cameras() if text.lower() in name.lower() and idx == 0]
    if not matches:
        raise RuntimeError(f"카메라 장치 '{text}'을(를) 찾지 못했습니다(/sys/class/video4linux 확인).")
    return matches[0]


@dataclass
class HandObservation:
    detected: bool = False
    pinch_ratio: float = 1.0
    R_hand: np.ndarray | None = None
    landmarks_2d: np.ndarray | None = None
    handedness: str = "Right"


@dataclass
class TeleopOutput:
    engaged: bool
    should_move: bool
    target_T_tcp: np.ndarray | None
    yrp_deg: tuple[float, float, float]
    pinch_ratio: float
    hand_detected: bool
    limit_hit: bool = False
    status_text: str = ""


def extract_hand_frame(landmarks_3d, *, handedness="Right", landmarks_2d=None, mirror_x=True):
    """Build a right-handed palm rotation matrix (3x3) and normalized thumb-index pinch ratio."""
    pts = np.asarray(landmarks_3d, float).reshape(-1, 3)
    if len(pts) < 21 or not np.isfinite(pts).all():
        return HandObservation(detected=False)
    pts = pts.copy()
    if mirror_x:
        pts[:, 0] = -pts[:, 0]

    palm_scale = float(np.linalg.norm(pts[MIDDLE_MCP] - pts[WRIST]))
    if palm_scale < 1e-4:
        return HandObservation(detected=False)
    pinch_dist = float(np.linalg.norm(pts[THUMB_TIP] - pts[INDEX_TIP]))
    pinch_ratio = pinch_dist / palm_scale

    # Orthonormal palm frame in webcam coordinates (X right, Y down, Z into screen):
    # u_y: wrist -> middle MCP (up along fingers), u_x: pinky MCP -> index MCP (across palm),
    # u_z: palm normal = u_x x u_y.
    u_y = pts[MIDDLE_MCP] - pts[WRIST]
    u_y /= float(np.linalg.norm(u_y))
    across = pts[INDEX_MCP] - pts[PINKY_MCP]
    if str(handedness).lower().startswith("left"):
        across = -across
    u_z = np.cross(across, u_y)
    z_norm = float(np.linalg.norm(u_z))
    if z_norm < 1e-5:
        return HandObservation(detected=False)
    u_z /= z_norm
    u_x = np.cross(u_y, u_z)
    u_x /= float(np.linalg.norm(u_x))
    R_hand = np.column_stack((u_x, u_y, u_z))
    if np.linalg.det(R_hand) < 0:
        R_hand[:, 0] = -R_hand[:, 0]

    return HandObservation(
        detected=True,
        pinch_ratio=pinch_ratio,
        R_hand=R_hand,
        landmarks_2d=None if landmarks_2d is None else np.asarray(landmarks_2d, float),
        handedness=str(handedness),
    )


def _clamp_camera_euler_yxz(R_cam, max_yaw_deg, max_pitch_deg, max_roll_deg):
    """Clamp camera-frame rotation around Y (yaw), X (pitch), Z (roll); return (R_clamped, yrp_deg, clamped)."""
    # Camera frame: X=right (pitch axis), Y=down (yaw axis), Z=look (roll axis).
    yaw_deg, pitch_deg, roll_deg = Rotation.from_matrix(R_cam).as_euler("YXZ", degrees=True)
    c_yaw = float(np.clip(yaw_deg, -max_yaw_deg, max_yaw_deg))
    c_pitch = float(np.clip(pitch_deg, -max_pitch_deg, max_pitch_deg))
    c_roll = float(np.clip(roll_deg, -max_roll_deg, max_roll_deg))
    hit = (abs(c_yaw - yaw_deg) > 1e-3 or abs(c_pitch - pitch_deg) > 1e-3 or abs(c_roll - roll_deg) > 1e-3)
    R_clamped = Rotation.from_euler("YXZ", [c_yaw, c_pitch, c_roll], degrees=True).as_matrix()
    return R_clamped, (round(c_yaw, 1), round(c_roll, 1), round(c_pitch, 1)), hit


class PinchClutchTeleop:
    """Stateful pinch-clutch + SLERP filter + object-pivot camera-frame 3-axis mapper."""

    def __init__(self, R_base_cam, params=None):
        self.R_base_cam = np.asarray(R_base_cam, float).copy()
        self.params = params or TeleopParams()
        self.T_tcp_0 = np.eye(4)
        self.pivot_base_m = np.zeros(3)
        self.R_cam_current = np.eye(3)
        self.R_cam_filtered = np.eye(3)
        self.engaged = False
        self._pinch_since = None
        self._last_seen = 0.0
        self._R_hand_ref = None
        self._R_cam_ref = np.eye(3)

    def reset(self, T_tcp_0, pivot_base_m):
        self.T_tcp_0 = np.asarray(T_tcp_0, float).copy()
        self.pivot_base_m = np.asarray(pivot_base_m, float).copy()
        self.R_cam_current = np.eye(3)
        self.R_cam_filtered = np.eye(3)
        self.engaged = False
        self._pinch_since = None
        self._R_hand_ref = None
        self._R_cam_ref = np.eye(3)

    def sync_to_tcp(self, T_tcp_live):
        """Realign internal orientation state to the actual robot TCP so re-pinching starts smoothly from stopped pose."""
        R_tcp = np.asarray(T_tcp_live, float)[:3, :3]
        R_delta_base = R_tcp @ self.T_tcp_0[:3, :3].T
        R_cam = self.R_base_cam.T @ R_delta_base @ self.R_base_cam
        R_clamped, _, _ = _clamp_camera_euler_yxz(
            R_cam, self.params.max_yaw_deg, self.params.max_pitch_deg, self.params.max_roll_deg,
        )
        self.R_cam_current = R_clamped
        self.R_cam_filtered = R_clamped.copy()
        self._R_cam_ref = R_clamped.copy()

    def _target_from_cam_rot(self, R_cam_total):
        R_delta_base = self.R_base_cam @ R_cam_total @ self.R_base_cam.T
        T = np.eye(4)
        T[:3, :3] = R_delta_base @ self.T_tcp_0[:3, :3]
        T[:3, 3] = self.pivot_base_m + R_delta_base @ (self.T_tcp_0[:3, 3] - self.pivot_base_m)
        return T

    def update(self, obs, *, now=None):
        now = time.monotonic() if now is None else float(now)
        p = self.params

        if obs is None or not obs.detected or obs.R_hand is None:
            self._pinch_since = None
            if self.engaged and (now - self._last_seen) >= p.hand_loss_timeout_s:
                self.engaged = False
                self._R_hand_ref = None
            _, yrp, _ = _clamp_camera_euler_yxz(self.R_cam_current, p.max_yaw_deg, p.max_pitch_deg, p.max_roll_deg)
            return TeleopOutput(
                engaged=self.engaged,
                should_move=False,
                target_T_tcp=None,
                yrp_deg=yrp,
                pinch_ratio=1.0,
                hand_detected=False,
                status_text="손 미검출 · 정지 대기",
            )

        self._last_seen = now
        ratio = float(obs.pinch_ratio)

        # Hysteresis + debounce pinch clutch
        if not self.engaged:
            if ratio <= p.pinch_engage_ratio:
                if self._pinch_since is None:
                    self._pinch_since = now
                if (now - self._pinch_since) >= p.pinch_debounce_s:
                    self.engaged = True
                    self._R_hand_ref = obs.R_hand.copy()
                    self._R_cam_ref = self.R_cam_current.copy()
                    self.R_cam_filtered = self.R_cam_current.copy()
            else:
                self._pinch_since = None
        else:
            if ratio >= p.pinch_release_ratio:
                self.engaged = False
                self._pinch_since = None
                self._R_hand_ref = None

        if not self.engaged or self._R_hand_ref is None:
            _, yrp, _ = _clamp_camera_euler_yxz(self.R_cam_current, p.max_yaw_deg, p.max_pitch_deg, p.max_roll_deg)
            return TeleopOutput(
                engaged=False,
                should_move=False,
                target_T_tcp=None,
                yrp_deg=yrp,
                pinch_ratio=ratio,
                hand_detected=True,
                status_text="핀치 OFF · 엄지-검지를 오므려 조작",
            )

        # Relative hand rotation since clutch engage -> camera frame
        R_rel = obs.R_hand @ self._R_hand_ref.T
        rotvec = Rotation.from_matrix(R_rel).as_rotvec()
        angle_rad = float(np.linalg.norm(rotvec))
        dead_rad = math.radians(p.deadzone_deg)
        if angle_rad <= dead_rad:
            R_delta_cam = np.eye(3)
        else:
            scaled = (angle_rad - dead_rad) * p.gain
            R_delta_cam = Rotation.from_rotvec(rotvec * (scaled / angle_rad)).as_matrix()

        R_desired = R_delta_cam @ self._R_cam_ref
        R_clamped, _, limit_hit = _clamp_camera_euler_yxz(
            R_desired, p.max_yaw_deg, p.max_pitch_deg, p.max_roll_deg,
        )

        # Smooth MediaPipe jitter deadband: ignore sub-0.35° tremor once already settled.
        slerp = Slerp([0.0, 1.0], Rotation.from_matrix([self.R_cam_filtered, R_clamped]))
        R_smooth = slerp(float(np.clip(p.filter_alpha, 0.05, 1.0))).as_matrix()

        step_vec = Rotation.from_matrix(R_smooth @ self.R_cam_current.T).as_rotvec()
        step_deg = math.degrees(float(np.linalg.norm(step_vec)))
        if step_deg < 0.35:
            R_next = self.R_cam_current
        elif step_deg > p.max_step_deg and step_deg > 1e-6:
            R_next = Rotation.from_rotvec(step_vec * (p.max_step_deg / step_deg)).as_matrix() @ self.R_cam_current
        else:
            R_next = R_smooth

        self.R_cam_filtered = R_smooth
        self.R_cam_current = R_next
        _, yrp, _ = _clamp_camera_euler_yxz(R_next, p.max_yaw_deg, p.max_pitch_deg, p.max_roll_deg)
        target_T = self._target_from_cam_rot(R_next)
        status = "핀치 ON · 회전 한계 도달" if limit_hit else "핀치 ON · 카메라 기준 회전 중"
        return TeleopOutput(
            engaged=True,
            should_move=True,
            target_T_tcp=target_T,
            yrp_deg=yrp,
            pinch_ratio=ratio,
            hand_detected=True,
            limit_hit=limit_hit,
            status_text=status,
        )


class MediaPipeHandTracker:
    """Wrapper around MediaPipe Tasks HandLandmarker (CPU, 21 3D landmarks, VIDEO tracking mode)."""

    def __init__(
        self,
        model_path=DEFAULT_HAND_LANDMARKER_MODEL,
        *,
        min_detection_confidence=0.40,
        min_presence_confidence=0.35,
        min_tracking_confidence=0.35,
    ):
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions
        from mediapipe.tasks.python.vision import HandLandmarker, HandLandmarkerOptions, RunningMode

        model_path = Path(model_path)
        if not model_path.is_file():
            raise FileNotFoundError(
                f"MediaPipe 손 관절 모델이 없습니다: {model_path}. "
                "hand_landmarker.task 파일을 config/lab/models/에 배치하세요."
            )
        self._mp = mp
        self._last_ts_ms = 0
        options = HandLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(model_path)),
            running_mode=RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=float(min_detection_confidence),
            min_hand_presence_confidence=float(min_presence_confidence),
            min_tracking_confidence=float(min_tracking_confidence),
        )
        self._landmarker = HandLandmarker.create_from_options(options)

    def detect(self, frame_bgr):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        mp_img = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        ts_ms = max(self._last_ts_ms + 1, int(time.monotonic() * 1000))
        self._last_ts_ms = ts_ms
        res = self._landmarker.detect_for_video(mp_img, ts_ms)
        if not res.hand_landmarks:
            return HandObservation(detected=False)
        lm2d = np.array([[p.x, p.y] for p in res.hand_landmarks[0]], float)
        world = res.hand_world_landmarks[0] if res.hand_world_landmarks else res.hand_landmarks[0]
        lm3d = np.array([[p.x, p.y, p.z] for p in world], float)
        handed = "Right"
        if res.handedness and res.handedness[0]:
            handed = res.handedness[0][0].category_name or "Right"
        return extract_hand_frame(lm3d, handedness=handed, landmarks_2d=lm2d, mirror_x=True)

    def close(self):
        if getattr(self, "_landmarker", None) is not None:
            self._landmarker.close()
            self._landmarker = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def draw_hand_overlay(frame_bgr, obs, out, *, flip_preview=True):
    """Draw 21-point hand skeleton, thumb-index pinch line, and clutch/YRP status onto a BGR frame."""
    vis = cv2.flip(frame_bgr, 1) if flip_preview else frame_bgr.copy()
    h, w = vis.shape[:2]
    if obs is not None and obs.detected and obs.landmarks_2d is not None:
        pts_px = []
        for x_n, y_n in obs.landmarks_2d:
            px = int(round((1.0 - x_n if flip_preview else x_n) * w))
            py = int(round(y_n * h))
            pts_px.append((px, py))
        bone_color = (80, 235, 140) if (out and out.engaged) else (210, 200, 120)
        for a, b in HAND_CONNECTIONS:
            cv2.line(vis, pts_px[a], pts_px[b], bone_color, 2, cv2.LINE_AA)
        for idx, pt in enumerate(pts_px):
            r = 5 if idx in (THUMB_TIP, INDEX_TIP, WRIST) else 3
            col = (60, 255, 110) if idx in (THUMB_TIP, INDEX_TIP) and out and out.engaged else (255, 240, 220)
            cv2.circle(vis, pt, r, col, -1, cv2.LINE_AA)
        pinch_col = (50, 245, 95) if (out and out.engaged) else (80, 185, 255)
        cv2.line(vis, pts_px[THUMB_TIP], pts_px[INDEX_TIP], pinch_col, 3, cv2.LINE_AA)

    banner_col = (36, 130, 62) if (out and out.engaged) else (52, 66, 82)
    cv2.rectangle(vis, (0, 0), (w, 38), banner_col, -1)
    if out is not None:
        y, r, p = out.yrp_deg
        label = (
            f"{'PINCH ON' if out.engaged else 'PINCH OFF'} | "
            f"ratio {out.pinch_ratio:.2f} | Y {y:+.0f} R {r:+.0f} P {p:+.0f} deg"
        )
    else:
        label = "HAND TRACKER READY"
    cv2.putText(vis, label, (12, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2, cv2.LINE_AA)
    return vis


class LatestFrameCapture:
    """Thread-safe wrapper draining a VideoCapture continuously so read() never delivers stale queued frames."""

    def __init__(self, cap):
        self._cap = cap
        self._lock = Lock()
        self._stop = Event()
        self._frame = None
        self._seq = 0
        self._last_read_seq = 0
        self._thread = Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while not self._stop.is_set():
            ok, frame = self._cap.read()
            if ok and frame is not None:
                with self._lock:
                    self._frame = frame
                    self._seq += 1
            else:
                self._stop.wait(0.01)

    def read(self, wait_s=0.15):
        deadline = time.monotonic() + wait_s
        while True:
            with self._lock:
                if self._frame is not None and self._seq != self._last_read_seq:
                    self._last_read_seq = self._seq
                    return True, self._frame.copy()
                fallback = None if self._frame is None else self._frame.copy()
            if self._stop.is_set() or time.monotonic() >= deadline:
                return (fallback is not None), fallback
            time.sleep(0.004)

    def isOpened(self):
        return bool(not self._stop.is_set() and self._cap.isOpened())

    def release(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._cap.release()


def _main():
    import argparse

    parser = argparse.ArgumentParser(description="Standalone webcam hand pinch-clutch + YRP preview (no robot).")
    parser.add_argument("--camera", default=0, help="Webcam index, /dev/videoN, or device name")
    parser.add_argument("--config", type=Path, default=DEFAULT_INSPECT_CAMERA_CONFIG)
    parser.add_argument("--list-cameras", action="store_true")
    args = parser.parse_args()
    if args.list_cameras:
        for dev, name, idx in list_v4l2_cameras():
            print(f"{dev} [idx={idx}]: {name}")
        return
    cfg = InspectCameraConfig.load(args.config)
    teleop = PinchClutchTeleop(cfg.camera_rotation_base(), cfg.teleop)
    teleop.reset(np.eye(4), cfg.pivot_base_m())
    src = resolve_camera_device(args.camera)
    cap = cv2.VideoCapture(src, cv2.CAP_V4L2 if isinstance(src, str) else cv2.CAP_ANY)
    if not cap.isOpened():
        raise RuntimeError(f"웹캠을 열지 못했습니다: {src}")
    try:
        with MediaPipeHandTracker() as tracker:
            while True:
                ok, frame = cap.read()
                if not ok:
                    continue
                obs = tracker.detect(frame)
                out = teleop.update(obs)
                vis = draw_hand_overlay(frame, obs, out)
                cv2.imshow("LockerBot Hand Teleop Preview (q to quit)", vis)
                if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                    break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    _main()
