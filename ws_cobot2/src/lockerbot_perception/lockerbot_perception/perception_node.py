#!/usr/bin/env python3
"""perception_node: task_manager_node 의 인식 요청을 받는 액션 서버.

  /lockerbot/identify_user  (IdentifyUser)  FACE, BADGE_OWNER
  /lockerbot/detect_items   (DetectItems)   BADGE_GRASP, SCAN_TRAY, FIND_ITEMS
  /lockerbot/camera/image_raw (sensor_msgs/Image)  FACE 중 원본 미리보기 (publish_preview)
  /lockerbot/perception/debug_image (sensor_msgs/Image)  항상: 마스크·박스(이름 conf)·모드/단계
  show_window:=true 이면 같은 그림을 OpenCV 창으로도 띄움

카메라는 FrameGrabber 스레드 하나만 엽니다. 액션과 미리보기는 그 최신 프레임을 같이 씁니다.

카메라가 하나라 Goal 은 한 번에 하나만 받습니다. 처리 중에 온 Goal 은 접수 전에 거절해요.
판단 로직은 core.py, 카메라/모델은 adapters.py 에 있습니다.
"""
from __future__ import annotations

import math
import os
import sqlite3
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image

from lockerbot_interfaces.action import DetectItems, IdentifyUser
from lockerbot_interfaces.msg import DetectedItem, OperationStatus

from . import adapters, core
from .vendor import card_seg


def to_time_msg(t: float) -> TimeMsg:
    sec = int(math.floor(t))
    return TimeMsg(sec=sec, nanosec=min(999_999_999, int(round((t - sec) * 1e9))))


def make_status(code: int, message: str) -> OperationStatus:
    s = OperationStatus()
    s.code = int(code)
    s.success = code == core.Code.OK
    s.message = message if (message or s.success) else "실패 (사유 미기재)"
    return s


def load_yaml(path):
    if not path:
        return {}
    import yaml
    with open(os.path.expanduser(path), encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


class ItemLabels:
    """DB 개별 물품 ID → 검출 라벨. 1) identities.yaml items 2) (선택) SQLite items.name → name_labels."""

    def __init__(self, static: dict, name_labels: dict, db_path: str):
        self.static = {str(k): str(v) for k, v in (static or {}).items()}
        self.name_labels = {str(k): str(v) for k, v in (name_labels or {}).items()}
        self.db_path = os.path.expanduser(db_path) if db_path else ""

    def resolve(self, item_ids) -> dict:
        out = {i: self.static[i] for i in item_ids if i in self.static}
        rest = [i for i in item_ids if i not in out]
        if rest and self.db_path and os.path.exists(self.db_path):
            # 읽기 전용으로 이름만 봅니다. perception 은 DB 에 쓰지 않아요.
            con = sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True)
            try:
                for iid in rest:
                    row = con.execute("SELECT name FROM items WHERE item_id = ?", (iid,)).fetchone()
                    if row and row[0] in self.name_labels:
                        out[iid] = self.name_labels[row[0]]
            finally:
                con.close()
        return out


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception_node")
        names = []

        def p(name, default):
            names.append(name)
            self.declare_parameter(name, default)
        # 카메라
        p("camera_source", "realsense")           # realsense | mock | image:/path.jpg
        p("camera_width", 1280)
        p("camera_height", 720)
        p("camera_fps", 30)
        p("camera_serial", "")
        p("hole_fill", 2)
        p("camera_frame_id", "camera_color_optical_frame")
        p("publish_preview", True)
        # 실시간 디버그 영상
        p("publish_debug", True)
        p("debug_topic", "/lockerbot/perception/debug_image")
        p("preview_fps", 15.0)
        p("show_window", False)                   # Docker 에 DISPLAY 가 있어야 함
        p("idle_detect", "card")                  # 쉴 때 미리보기에서 돌릴 모델: card | item | face | none
        p("debug_hold_sec", 1.0)                  # 액션 결과 그림을 이 시간 동안 유지
        # 공통 모델 설정
        p("device", "")                            # "" 자동, "0" GPU, "cpu"
        p("imgsz", 640)
        p("max_distance", 1.0)
        p("depth_min", 0.1)
        p("depth_max", 3.0)
        # 카드 (BADGE_GRASP, BADGE_OWNER)
        p("card_backend", "yolo_seg")             # yolo_seg | mock
        p("card_weights", "models/card_best.pt")
        p("card_conf", 0.70)
        p("card_track_conf", 0.50)
        p("card_mock_labels", ["hojin_card"])
        # 물품 (SCAN_TRAY, FIND_ITEMS)
        p("item_backend", "yolo_seg")             # yolo_seg | yolo_world | mock
        p("item_weights", "models/object_best.pt")
        p("item_conf", 0.50)
        p("item_track_conf", 0.35)
        p("world_weights", "yolov8s-worldv2.pt")
        p("world_prompts_file", "")               # yolo_world_test 의 prompts.json 형식
        p("item_mock_labels", ["car_key", "lip_balm"])
        # 얼굴 (FACE)
        p("face_backend", "insightface")          # insightface | sface | mock
        p("face_db_path", "~/.lockerbot/face_db_insightface.npz")
        p("face_threshold", -1.0)                  # -1 = face_test.py 기본값
        p("face_margin", 0.05)
        p("face_cpu", False)
        p("face_mock_name", "")
        # 판단 기준
        p("identities_file", "")                  # users / items / name_labels
        p("storage_db_path", "")                  # 비우면 DB 조회 안 함
        p("confirm_frames", 3)
        p("max_miss", 1)
        p("match_iou", 0.4)
        p("scan_frames", 8)
        p("face_confirm_frames", 5)
        p("max_observe_sec", 10.0)
        p("observation_valid_sec", 5.0)
        p("max_tilt_deg", 35.0)
        p("min_valid_depth_ratio", 0.5)
        p("card_size_tol", 0.35)
        p("grasp_min_depth", 0.15)
        p("grasp_max_depth", 1.0)
        p("min_fill_ratio", 0.85)
        p("preload_models", True)

        self.P = {name: self.get_parameter(name).value for name in names}

        ids = load_yaml(self.P["identities_file"])
        users = ids.get("users", []) or []
        self.users_by_face = {str(u["face_name"]): (str(u["user_id"]), str(u.get("display_name", "")))
                              for u in users if u.get("face_name")}
        self.users_by_badge = {str(u["badge_label"]): (str(u["user_id"]), str(u.get("display_name", "")))
                               for u in users if u.get("badge_label")}
        self.item_labels = ItemLabels(ids.get("items", {}), ids.get("name_labels", {}),
                                      self.P["storage_db_path"])

        self.pose_rules = core.PoseRules(
            min_valid_depth_ratio=self.P["min_valid_depth_ratio"], max_tilt_deg=self.P["max_tilt_deg"],
            size_tol=self.P["card_size_tol"], min_depth_m=self.P["grasp_min_depth"],
            max_depth_m=self.P["grasp_max_depth"], min_fill_ratio=self.P["min_fill_ratio"])
        self.scan_rules = core.ScanRules(confirm_frames=self.P["confirm_frames"],
                                         scan_frames=self.P["scan_frames"],
                                         max_observe_s=self.P["max_observe_sec"])

        self._busy = threading.Lock()
        self._load_lock = threading.Lock()
        self._models = {}
        self._infer_lock = threading.Lock()       # 같은 모델을 두 스레드가 동시에 안 쓰게
        self._dbg_lock = threading.Lock()
        self._dbg = {"mode": "IDLE", "stage": "", "count": 0, "cards": [], "faces": [], "t": 0.0}
        self._preview_stop = threading.Event()
        self._preview_thread = None

        cb = ReentrantCallbackGroup()
        self.preview_pub = self.create_publisher(Image, "/lockerbot/camera/image_raw", qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, self.P["debug_topic"], qos_profile_sensor_data)
        self.identify_server = ActionServer(
            self, IdentifyUser, "/lockerbot/identify_user", execute_callback=self.execute_identify,
            goal_callback=self.goal_identify, cancel_callback=self.on_cancel, callback_group=cb)
        self.detect_server = ActionServer(
            self, DetectItems, "/lockerbot/detect_items", execute_callback=self.execute_detect,
            goal_callback=self.goal_detect, cancel_callback=self.on_cancel, callback_group=cb)

        if self.P["preload_models"]:
            for key in ("camera", "card", "item", "face"):
                try:
                    self._get(key)
                except Exception as e:  # 노드는 살려 두고, 해당 모드 요청 때 EXECUTION_FAILED
                    self.get_logger().error(f"[{key}] 준비 실패: {e}")
        if self.P["publish_debug"] or self.P["show_window"]:
            if "camera" not in self._models:
                try:
                    self._get("camera")          # 미리보기용으로 카메라는 먼저 염
                except Exception as e:
                    self.get_logger().error(f"[camera] 준비 실패: {e}")
            self._preview_thread = threading.Thread(target=self._preview_loop, name="preview", daemon=True)
            self._preview_thread.start()
        self.get_logger().info(
            f"perception_node 준비. camera={self.P['camera_source']} card={self.P['card_backend']} "
            f"item={self.P['item_backend']} face={self.P['face_backend']} "
            f"users(face {len(self.users_by_face)}, badge {len(self.users_by_badge)})")

    # ------------------------------------------------------------------ 모델/카메라 (지연 로딩)
    def _seg_args(self, conf, track_conf):
        P = self.P
        return adapters.seg_args(conf=conf, track_conf=track_conf, imgsz=P["imgsz"], device=P["device"],
                                 max_distance=P["max_distance"], depth_min=P["depth_min"],
                                 depth_max=P["depth_max"])

    def _build(self, key):
        P = self.P
        if key == "camera":
            return adapters.FrameGrabber(adapters.make_camera(
                P["camera_source"], P["camera_width"], P["camera_height"],
                P["camera_fps"], P["camera_serial"], P["hole_fill"]))
        if key == "card":
            if P["card_backend"] == "mock":
                return adapters.MockSegDetector(P["card_mock_labels"])
            return adapters.YoloSegDetector(os.path.expanduser(P["card_weights"]),
                                            self._seg_args(P["card_conf"], P["card_track_conf"]))
        if key == "item":
            if P["item_backend"] == "mock":
                return adapters.MockSegDetector(P["item_mock_labels"])
            if P["item_backend"] == "yolo_world":
                import json
                groups = {"car_key": ["car key", "key fob"], "lip_balm": ["lip balm", "chapstick"],
                          "candy_can": ["candy tin", "mint tin"], "ear_phone_case": ["earbuds case"]}
                if P["world_prompts_file"]:
                    with open(os.path.expanduser(P["world_prompts_file"]), encoding="utf-8") as f:
                        groups = json.load(f)
                return adapters.YoloWorldDetector(P["world_weights"], groups, conf=P["item_conf"],
                                                  imgsz=P["imgsz"], device=P["device"],
                                                  depth_min=P["depth_min"], depth_max=P["depth_max"],
                                                  max_distance=P["max_distance"])
            return adapters.YoloSegDetector(os.path.expanduser(P["item_weights"]),
                                            self._seg_args(P["item_conf"], P["item_track_conf"]))
        if key == "face":
            if P["face_backend"] == "mock":
                return adapters.MockFaceRecognizer(P["face_mock_name"])
            return adapters.FaceRecognizer(P["face_backend"], os.path.expanduser(P["face_db_path"]),
                                           P["face_threshold"], P["face_margin"], cpu=P["face_cpu"])
        raise KeyError(key)

    def _get(self, key):
        with self._load_lock:
            if key not in self._models:
                self._models[key] = self._build(key)
                self.get_logger().info(f"[{key}] 준비 완료")
            return self._models[key]

    def _confirmer(self, show_conf):
        return card_seg.DetectionConfirmation(self.P["confirm_frames"], self.P["match_iou"], show_conf,
                                              self.P["max_miss"])

    # ------------------------------------------------------------------ 접수/취소
    def _try_reserve(self, kind, problem):
        if problem:
            self.get_logger().warn(f"{kind} 거절: {problem}")
            return GoalResponse.REJECT
        if not self._busy.acquire(blocking=False):
            self.get_logger().warn(f"{kind} 거절: 다른 인식 작업 처리 중 (BUSY)")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def goal_identify(self, goal):
        t = core.duration_to_sec(goal.timeout.sec, goal.timeout.nanosec)
        return self._try_reserve(f"IdentifyUser[{goal.mode}]",
                                 core.validate_identify_goal(goal.mode, goal.session_id, t))

    def goal_detect(self, goal):
        t = core.duration_to_sec(goal.timeout.sec, goal.timeout.nanosec)
        return self._try_reserve(f"DetectItems[{goal.mode}]", core.validate_detect_goal(
            goal.mode, goal.session_id, goal.task_id, goal.location_id, goal.target_item_ids, t))

    def on_cancel(self, _goal_handle):
        return CancelResponse.ACCEPT       # 인식은 물리 동작이 없어서 언제든 멈춰도 안전

    # ------------------------------------------------------------------ 공통 실행 틀
    def _ctx(self, goal_handle, timeout_s, fb_factory):
        def feedback(stage, progress, count, message):
            with self._dbg_lock:
                self._dbg.update(stage=stage, count=int(count))
            goal_handle.publish_feedback(fb_factory(stage, progress, count, message))
        return core.LoopCtx(deadline=time.monotonic() + timeout_s,
                            is_cancelled=lambda: goal_handle.is_cancel_requested, feedback=feedback)

    @staticmethod
    def _finish(goal_handle, code):
        if code == core.Code.OK:
            goal_handle.succeed()
        elif code == core.Code.CANCELLED:
            goal_handle.canceled()
        else:
            goal_handle.abort()

    # ------------------------------------------------------------------ IdentifyUser
    def execute_identify(self, goal_handle):
        goal = goal_handle.request
        try:
            outcome = self._run_identify(goal_handle, goal)
        except core.Cancelled:
            outcome = core.IdentifyOutcome(core.Code.CANCELLED, "요청이 취소되었습니다")
        except Exception as e:
            self.get_logger().error(f"IdentifyUser 실행 오류: {e!r}")
            outcome = core.IdentifyOutcome(core.Code.EXECUTION_FAILED, f"인식 실행 오류: {e}")
        finally:
            self._set_mode("IDLE", keep_results=True)
            self._busy.release()

        res = IdentifyUser.Result()
        res.status = make_status(outcome.code, outcome.message)
        if outcome.success:                      # 실패하면 사용자 ID 를 채우지 않음
            res.user_id = outcome.user_id
            res.display_name = outcome.display_name
            res.confidence = float(outcome.confidence)
            res.observed_at = to_time_msg(outcome.observed_at)
        self.get_logger().info(f"IdentifyUser[{goal.mode}] → code {outcome.code} {outcome.user_id} "
                               f"{outcome.message}")
        self._finish(goal_handle, outcome.code)
        return res

    def _run_identify(self, goal_handle, goal):
        timeout_s = core.duration_to_sec(goal.timeout.sec, goal.timeout.nanosec)

        def fb(stage, progress, _count, message):
            m = IdentifyUser.Feedback()
            m.stage, m.progress, m.message = stage, float(progress), message
            return m

        ctx = self._ctx(goal_handle, timeout_s, fb)
        frames = self._get("camera").stream()
        self._set_mode(goal.mode)
        if goal.mode == "FACE":
            face = self._get("face")
            on_frame = self._publish_preview if self.P["publish_preview"] else None
            return core.run_face(frames, self._wrap_face(face), ctx, self.users_by_face,
                                 self.P["face_confirm_frames"], self.P["max_observe_sec"], on_frame)
        card = self._get("card")
        return core.run_badge_owner(frames, self._wrap_det(card), self._confirmer(self.P["card_conf"]), ctx,
                                    self.users_by_badge, self.P["max_observe_sec"])

    def _publish_preview(self, frame):
        self.preview_pub.publish(self._image_msg(frame.color, frame.stamp))

    # ------------------------------------------------------------------ DetectItems
    def execute_detect(self, goal_handle):
        goal = goal_handle.request
        try:
            outcome = self._run_detect(goal_handle, goal)
        except core.Cancelled:
            outcome = core.DetectOutcome(core.Code.CANCELLED, "요청이 취소되었습니다")
        except Exception as e:
            self.get_logger().error(f"DetectItems 실행 오류: {e!r}")
            outcome = core.DetectOutcome(core.Code.EXECUTION_FAILED, f"인식 실행 오류: {e}")
        finally:
            self._set_mode("IDLE", keep_results=True)
            self._busy.release()

        res = DetectItems.Result()
        res.status = make_status(outcome.code, outcome.message)
        res.items = [self._to_msg(d) for d in outcome.items]
        res.missing_item_ids = list(outcome.missing_item_ids)
        self.get_logger().info(f"DetectItems[{goal.mode}] → code {outcome.code}, items {len(res.items)}, "
                               f"missing {list(res.missing_item_ids)} {outcome.message}")
        self._finish(goal_handle, outcome.code)
        return res

    def _run_detect(self, goal_handle, goal):
        timeout_s = core.duration_to_sec(goal.timeout.sec, goal.timeout.nanosec)

        def fb(stage, progress, count, message):
            m = DetectItems.Feedback()
            m.stage, m.progress, m.detected_count, m.message = stage, float(progress), int(count), message
            return m

        ctx = self._ctx(goal_handle, timeout_s, fb)
        frames = self._get("camera").stream()
        self._set_mode(goal.mode)
        if goal.mode == "BADGE_GRASP":
            card = self._get("card")
            return core.run_badge_grasp(frames, self._wrap_det(card), self._confirmer(self.P["card_conf"]), ctx,
                                        self.pose_rules, self.scan_rules)
        item = self._get("item")
        targets = list(goal.target_item_ids)
        labels = self.item_labels.resolve(targets) if targets else {}
        return core.run_item_scan(frames, self._wrap_det(item), self._confirmer(self.P["item_conf"]), ctx,
                                  self.scan_rules, goal.mode, targets, labels)

    def _to_msg(self, d: core.Detection) -> DetectedItem:
        m = DetectedItem()
        m.detection_id = d.detection_id
        m.item_id = d.item_id
        m.label = d.label
        m.confidence = float(d.confidence)
        ps = PoseStamped()
        ps.header.stamp = to_time_msg(d.observed_at)
        ps.header.frame_id = self.P["camera_frame_id"]
        if d.position is not None:
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = d.position
        if d.orientation is not None:
            (ps.pose.orientation.x, ps.pose.orientation.y,
             ps.pose.orientation.z, ps.pose.orientation.w) = d.orientation
        else:
            ps.pose.orientation.w = 1.0
        m.grasp_pose = ps
        m.pose_valid = bool(d.pose_valid)
        m.valid_until = to_time_msg(d.observed_at + self.P["observation_valid_sec"]) if d.pose_valid else TimeMsg()
        m.occluded = bool(d.occluded)
        return m

    # ------------------------------------------------------------------ 실시간 디버그 영상
    def _set_mode(self, mode, keep_results=False):
        with self._dbg_lock:
            self._dbg.update(mode=mode, stage="", count=0)
            if not keep_results:
                self._dbg.update(cards=[], faces=[])
            self._dbg["t"] = time.monotonic()

    def _wrap_det(self, det):
        """액션에서 부르는 detect: 모델 잠금 + 결과를 디버그 그림용으로 기록."""
        def detect(frame):
            with self._infer_lock:
                cards = det.detect(frame)
            with self._dbg_lock:
                self._dbg.update(cards=list(cards), faces=[], t=time.monotonic())
            return cards
        return detect

    def _wrap_face(self, face):
        def recognize(frame):
            with self._infer_lock:
                hit = face.recognize(frame)
            with self._dbg_lock:
                self._dbg.update(cards=[], faces=[hit] if hit else [], t=time.monotonic())
            return hit
        return recognize

    def _idle_infer(self, frame):
        """쉬는 동안 idle_detect 모델을 돌려 그림에 표시 (액션 결과로는 안 씀)."""
        key = self.P["idle_detect"]
        if key not in ("card", "item", "face") or key not in self._models:
            return [], []
        if not self._infer_lock.acquire(blocking=False):
            return None                       # 액션이 모델을 쓰는 중
        try:
            m = self._models[key]
            if key == "face":
                hit = m.recognize(frame)
                return [], [hit] if hit else []
            return m.detect(frame), []
        finally:
            self._infer_lock.release()

    def _preview_loop(self):
        import cv2
        period = 1.0 / max(1.0, float(self.P["preview_fps"]))
        window = "perception_node"
        last_seq = 0
        while not self._preview_stop.is_set():
            t0 = time.monotonic()
            grabber = self._models.get("camera")
            if grabber is None:
                time.sleep(0.5)
                continue
            last_seq, frame = grabber.wait_next(last_seq, timeout=0.5)
            if frame is None:
                continue
            try:
                with self._dbg_lock:
                    st = dict(self._dbg)
                busy = st["mode"] != "IDLE"
                cards, faces = st["cards"], st["faces"]
                if not busy and time.monotonic() - st["t"] > self.P["debug_hold_sec"]:
                    r = self._idle_infer(frame)
                    cards, faces = r if r is not None else ([], [])
                header = st["mode"] + (f" | {st['stage']}" if busy and st["stage"] else "")
                if not busy and self.P["idle_detect"] in ("card", "item", "face"):
                    header += f" (preview: {self.P['idle_detect']})"
                header += f" | {len(cards) + len(faces)} det"
                vis = adapters.draw_debug(frame.color, cards, faces, header)
                if self.P["publish_debug"]:
                    self.debug_pub.publish(self._image_msg(vis, frame.stamp))
                if self.P["show_window"]:
                    cv2.imshow(window, vis)
                    cv2.waitKey(1)
            except Exception as e:
                self.get_logger().warn(f"미리보기 오류: {e!r}", throttle_duration_sec=5.0)
            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)
        if self.P["show_window"]:
            cv2.destroyAllWindows()

    def _image_msg(self, img, stamp):
        msg = Image()
        msg.header.stamp = to_time_msg(stamp)
        msg.header.frame_id = self.P["camera_frame_id"]
        msg.height, msg.width = int(img.shape[0]), int(img.shape[1])
        msg.encoding, msg.is_bigendian, msg.step = "bgr8", 0, int(img.shape[1] * 3)
        msg.data = img.tobytes()
        return msg

    def destroy_node(self):
        self._preview_stop.set()
        if self._preview_thread is not None:
            self._preview_thread.join(timeout=2.0)
        cam = self._models.get("camera")
        if cam is not None:
            cam.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
