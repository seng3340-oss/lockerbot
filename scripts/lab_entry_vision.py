"""Lab entry vision: one RealSense pipeline shared by face, badge and item recognition.

LabVision owns a single D435i (color + depth aligned to color) and reuses
  * training/face_recognition_test/face_test.py   (InsightFace/SFace + FaceDB + Matcher)
  * YOLO segmentation weights for team cards (hojin_card, jihwan_card, ...) and
    items (candy_can, car_key, ear_phone_case, lip_balm); labels are used as trained
  * the v5 card tracker geometry (scripts/card_tracker: read_card, to_card_pose,
    nearest_grasp_point) so card_target() returns the very same CardPose type.

The caller must put the card tracker folder (scripts/card_tracker: track_card*.py) on sys.path before constructing LabVision; it is imported lazily in __init__. Camera access,
the 3D card geometry and the overlay drawing live in lab_card_geometry.py (colour-free).

This module never talks to the robot itself: card_target()/scan_items() only call the
read-only `robot.flange()` / `robot.tcp()` of the object passed in (a v5 HandoverRobot).
"""

from __future__ import annotations

from collections import Counter
from contextlib import nullcontext
from dataclasses import dataclass
import importlib.util
from itertools import product
import math
import sys
import threading
import time
import types
from pathlib import Path

import cv2
import numpy as np

import lab_drawer_space as drawer_space

HERE = Path(__file__).resolve().parent
FACE_TEST_PATH = HERE.parent / "training" / "face_recognition_test" / "face_test.py"
CAMERA_SIZE = (848, 480)  # same size as the v5 close-range camera (CLOSE_CAMERA_SIZE)
MAX_MISSING_FRAMES = 30
STATIONARY_MM = 0.5  # same stop tolerances as track_card_v3.read_card
STATIONARY_DEG = 0.25
DRAWER_DETECT_MARGIN_MM = 15.  # a detection whose centre is farther than this outside the drawer's taught floor is not in the drawer
TRAY_FINGER_MARGIN_MM = 6.
TRAY_FINGER_REACH_BEHIND_TCP_MM = 60.
TRAY_FINGER_DEPTH_MARGIN_MM = 20.



CARD_ASPECT = 85.6 / 54.0  # ID-1 card long/short side
YOLO_FILL_MIN = 0.70
YOLO_ASPECT_TOL = 0.50
CARD_LONG_MM = 85.6  # ID-1 card long side
SQUARE_LABELS = ("ear_phone_case",)  # QCY earphone case: a rounded square (PR #12 SQUARE_FOOTPRINT_LABELS)
SQUARE_RATIO = 1.15  # long/short side below this: no usable short axis
SQUARE_FILL = 0.9  # a rounded square fills >= 0.9 of its bounding rectangle, a circle only 0.785
RELAXED_DEPTH_COVERAGE_PCT = 35.
RELAXED_PLANE_RMS_MM = 8.
RELAXED_MIN_CARD_DEPTH_MM = 160.
RELAXED_MATCH_MM = 15.
RELAXED_MATCH_DEG = 15.
ANY_CARD_CONF = 0.35  # --accept-any-card test mode only
CARD_GRASP_CONF = 0.50  # Independent of the badge identity test override.
TABLET_ITEM_CONF = 0.50  # 관리자 서랍 점검 화면의 물품 박스(observe_drawer 기본값과 같음)

VIEWER_WINDOW = "Lockerbot RealSense (live)"
VIEWER_ANNOTATION_SECONDS = 1.5  # an annotated frame stays on screen this long after the last recognition step


class SharedSource:
    """RealSense source shared by the recognition code and the always-on viewer.

    All reads go through one lock, so the viewer's own reads (while the robot just moves) never steal
    frames from a recognition step and vice versa. Every frame read is remembered for the viewer.
    """

    def __init__(self, source):
        self._source = source
        self._lock = threading.Lock()
        self.latest = None
        self.latest_time = 0.

    def read(self):
        with self._lock:
            image, depth = self._source.read()
        if image is not None:
            self.latest, self.latest_time = image, time.monotonic()
        return image, depth

    def try_read(self):
        """Viewer read: returns the frame, or None while a recognition step is reading."""
        if not self._lock.acquire(blocking=False):
            return None
        try:
            image, _ = self._source.read()
        finally:
            self._lock.release()
        if image is not None:
            self.latest, self.latest_time = image, time.monotonic()
        return image

    def __getattr__(self, name):  # intr, depth_scale_mm, release, ...
        return getattr(self._source, name)


class LabVisionError(RuntimeError):
    """Camera, model or depth problem. Never means 'nothing found'."""


class FloorTeachAborted(LabVisionError):
    """The operator pressed q/Esc while clicking floor corners."""


class LabVisionTimeout(LabVisionError, TimeoutError):
    """The bounded wait ended without a stable observation."""


@dataclass(frozen=True)
class ItemDetection:
    label: str
    xyz: tuple[float, float, float]
    width_mm: float
    short_axis_deg: float | None
    footprint: tuple = ()  # outline vertices (dx, dy) relative to xyz, BASE mm; () when unknown
    axis_period_deg: float = 180.  # short_axis_deg repeats every this many degrees (90 for a square: either pair of sides)


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise LabVisionError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop(name, None)
        raise
    return module


def _model_names(model):
    names = getattr(model, "names", None) or {}
    return dict(names) if isinstance(names, dict) else dict(enumerate(names))


def _predict(model, image, *, conf, imgsz, device):
    """YOLO-seg inference -> [{label, conf, box, mask(uint8 0/255, frame sized)}]."""
    result = model.predict(image, conf=conf, iou=0.5, imgsz=imgsz, device=device,
                           max_det=10, verbose=False)[0]
    if result.boxes is None or len(result.boxes) == 0 or result.masks is None:
        return []
    names = _model_names(model)
    height, width = image.shape[:2]
    confs = result.boxes.conf.cpu().numpy()
    boxes = result.boxes.xyxy.cpu().numpy()
    classes = result.boxes.cls.cpu().numpy().astype(int)
    found = []
    for polygon, score, box, class_id in zip(result.masks.xy, confs, boxes, classes):
        if polygon is None or len(polygon) < 3:
            continue
        mask = np.zeros((height, width), np.uint8)
        cv2.fillPoly(mask, [np.round(polygon).astype(np.int32)], 255)
        found.append({"label": str(names.get(int(class_id), class_id)), "conf": float(score),
                      "box": box.tolist(), "mask": mask})
    return found


def _one_per_card(found, iou=0.5):
    """One physical card can be reported under two classes; keep the strongest of each overlapping group."""
    kept = []
    for item in sorted(found, key=lambda f: -f["conf"]):
        ax1, ay1, ax2, ay2 = item["box"]
        for other in kept:
            bx1, by1, bx2, by2 = other["box"]
            inter = max(0., min(ax2, bx2) - max(ax1, bx1)) * max(0., min(ay2, by2) - max(ay1, by1))
            union = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
            if union > 0 and inter / union >= iou:
                break
        else:
            kept.append(item)
    return kept


def _relaxed_depth_status(geometry, *, min_depth_mm=300):
    """v5 depth_status with looser coverage and plane-noise limits for a hand-held, tilted card."""
    if not geometry.get("ok3d"):
        return "No valid card depth"
    depth = geometry["depth_median_mm"]
    if depth < min(min_depth_mm, RELAXED_MIN_CARD_DEPTH_MM):
        return f"Too close: {depth:.0f} mm (min {RELAXED_MIN_CARD_DEPTH_MM:.0f})"
    if geometry["depth_valid_pct"] < RELAXED_DEPTH_COVERAGE_PCT:
        return f"Low depth coverage: {geometry['depth_valid_pct']:.0f}% (min {RELAXED_DEPTH_COVERAGE_PCT:.0f}%)"
    if geometry["plane_rms_mm"] > RELAXED_PLANE_RMS_MM:
        return f"Noisy card plane: {geometry['plane_rms_mm']:.1f} mm (max {RELAXED_PLANE_RMS_MM:.0f})"
    return None


def _relaxed_match(first, second):
    """Looser consecutive-frame agreement than track_card_v3.card_matches (hand-held card jitter)."""
    cosine = float(np.clip(np.dot(first.inward, second.inward), -1., 1.))
    return (math.dist(first.edge, second.edge) <= RELAXED_MATCH_MM
            and math.degrees(math.acos(cosine)) <= RELAXED_MATCH_DEG)


class _YoloCardFinder:
    """Card finder (`find(image)`) whose classes are the trained YOLO labels.

    The v5 read_card() only needs the detection dict of lab_card_geometry, so each YOLO mask is turned into
    one with detection_from_mask and its class is the YOLO label. There is no colour logic.
    """

    def __init__(self, owner, label, conf):
        self.owner, self.label, self.conf = owner, label, conf
        self.last = []

    def find(self, image):
        owner = self.owner
        vision = owner._vision
        detections = []
        found = _predict(owner._card_model, image, conf=self.conf, imgsz=owner._imgsz, device=owner._device)
        if getattr(owner, "_tablet", None):
            owner._tablet.publish(image, cards=found)
        for item in found:
            detection = vision.detection_from_mask(image.shape, item["mask"],
                                                   extra={"score": item["conf"], "box_xyxy": item["box"]})
            if detection is None:
                continue
            # Classroom test mode: any detected card counts as the requested class.
            detection["class"] = self.label if owner._any_card_as else item["label"]
            detection["model_class"] = item["label"]
            # A tilted card is a perspective quad: the default +/-25% aspect gate would reject it.
            # The 3D corners (card_3d) are what the grasp uses, so only reject clearly non-card blobs.
            detection["shape_ok"] = bool(detection["fill"] >= YOLO_FILL_MIN
                                         and abs(detection["aspect"] - CARD_ASPECT) <= CARD_ASPECT * YOLO_ASPECT_TOL)
            detections.append(detection)
        detections.sort(key=lambda d: -d["score"] if owner._any_card_as else -d["area_px"])
        if owner._any_card_as and detections:
            detections = detections[:1]  # classroom test: the strongest card is the badge
        self.last = detections
        return detections


def pixel_to_base(depth_mm, intr, pixel, flange, calibration, transform, *, half=3,
                  min_depth_mm=150., max_depth_mm=1000., min_valid_fraction=0.4, max_spread_mm=8.):
    """BASE mm of one clicked pixel: median aligned depth around it -> camera -> flange -> BASE.

    Same chain as the item scan (``track_card.transform_points`` with the flange hand-eye).
    Raises ValueError (Korean) when the depth around the click is missing or unstable.
    """
    u, v = int(round(pixel[0])), int(round(pixel[1]))
    height, width = depth_mm.shape[:2]
    if not (half <= u < width - half and half <= v < height - half):
        raise ValueError("화면 가장자리에서 조금 떨어진 곳을 클릭하세요.")
    window = depth_mm[v - half:v + half + 1, u - half:u + half + 1].astype(np.float64).ravel()
    good = window[(window >= min_depth_mm) & (window <= max_depth_mm)]
    if good.size < min_valid_fraction * window.size:
        raise ValueError(f"클릭 주변 깊이가 부족합니다({good.size}/{window.size}). 다른 점을 클릭하세요.")
    z = float(np.median(good))
    if float(np.percentile(np.abs(good - z), 90)) > max_spread_mm:
        raise ValueError("클릭 주변 깊이가 불안정합니다(모서리·반사). 바닥이 평평하게 보이는 점을 클릭하세요.")
    camera = np.array([(u - intr.cx) / intr.fx * z, (v - intr.cy) / intr.fy * z, z])
    return np.asarray(transform(camera, flange, calibration), dtype=float), z


def tray_finger_regions(shape, intr, tcp, flange, calibration, opening_mm):
    """Project each empty RG2 finger separately, with a maximum camera depth for that finger."""
    from scipy.spatial.transform import Rotation

    grip_rotation, flange_rotation = Rotation.from_euler("ZYZ", [tcp[3:], flange[3:]], degrees=True)
    near = opening_mm / 2. - TRAY_FINGER_MARGIN_MM
    far = opening_mm / 2. + drawer_space.FINGER_THICKNESS_MM + TRAY_FINGER_MARGIN_MM
    half_length = drawer_space.FINGER_LENGTH_MM / 2. + TRAY_FINGER_MARGIN_MM
    regions = []
    for side in (-1., 1.):
        local = np.array(list(product((side * near, side * far), (-half_length, half_length),
                                      (-TRAY_FINGER_REACH_BEHIND_TCP_MM, TRAY_FINGER_MARGIN_MM))))
        base = grip_rotation.apply(local) + tcp[:3]
        flange_points = flange_rotation.inv().apply(base - flange[:3])
        camera = (flange_points - calibration[:3, 3]) @ calibration[:3, :3]
        if np.any(camera[:, 2] <= 0.):
            continue
        x, y, z = camera.T
        pixels = np.column_stack((intr.fx * x / z + intr.cx, intr.fy * y / z + intr.cy))
        region = np.zeros(shape, dtype=np.uint8)
        cv2.fillConvexPoly(region, cv2.convexHull(np.rint(pixels).astype(np.int32)), 1)
        regions.append((region.astype(bool), float(z.max()) + TRAY_FINGER_DEPTH_MARGIN_MM))
    return regions


class LabVision:
    """Face / badge / item recognition on one shared RealSense pipeline.

    face_models : path to the face DB (.npz), a directory holding face_db_<backend>.npz, or a
                  dict {db, backend='insightface'|'sface', model='buffalo_l', threshold,
                  margin, det_size, cpu, face_test, model_dir, empty_db}. empty_db=True (explicit
                  test only) allows a missing/empty DB: every genuine face is 'Unknown'.
                  None = defaults next to training/face_recognition_test/face_test.py.
    card_weights: YOLO-seg .pt with the team card classes.
    item_weights: YOLO-seg .pt with the item classes.
    """

    def __init__(self, face_models, card_weights, item_weights, *, camera_size=CAMERA_SIZE,
                 device=None, imgsz=640, any_card_as=None,
                 preview=False, load_face=True):
        # any_card_as: explicit classroom test only. When set, exactly one card of ANY
        # trained class (lower confidence) is reported as this badge class.
        self._any_card_as = any_card_as
        self._preview_enabled = bool(preview)  # True = always-on live viewer
        self._published = None  # (annotated frame, monotonic time) from the latest recognition step
        self._viewer_stop = threading.Event()
        self._viewer_thread = None
        self._tablet = None
        self._tablet_thread = None
        self._lock = threading.RLock()
        self._source = None
        self._closed = False
        self._device, self._imgsz = device, imgsz
        self._import_tracker()
        try:
            if load_face:
                self._load_face(face_models)
            self._card_model = self._load_card_model(card_weights)
            self._item_model = self._load_yolo(item_weights)
            self._source = SharedSource(self._vision.RealSenseSource(width=camera_size[0], height=camera_size[1]))
            if self._preview_enabled:
                self.start_viewer()
        except BaseException:
            self.close()
            raise

    def accept_any_card_as(self, label):
        """Classroom test only: report any single card as this badge class (None = strict, the default)."""
        self._any_card_as = label

    # ------------------------------------------------------------------ setup
    def _import_tracker(self):
        try:
            import lab_card_geometry as vision
            import track_card
            import track_card_v3
            import track_card_v4
            import track_card_v5
        except ImportError as error:
            raise LabVisionError(
                f"sys.path needs scripts/card_tracker (track_card*.py): {error}") from error
        self._vision = vision
        self._tracker = types.SimpleNamespace(
            transform_points=track_card.transform_points,
            angular_error=track_card.angular_error,
            read_card=track_card_v3.read_card,
            card_matches=track_card_v3.card_matches,
            min_card_depth_mm=track_card_v4.MIN_CARD_DEPTH_MM,
            nearest_grasp_point=track_card_v5.nearest_grasp_point,
        )

    def _load_yolo(self, weights):
        path = Path(weights).expanduser()
        if not path.is_file():
            raise LabVisionError(f"YOLO weights not found: {path}")
        from ultralytics import YOLO
        return YOLO(str(path))

    def _load_card_model(self, weights):
        """Card YOLO weights; class names are normalised to '<user>_card' (the EXP03 release names them just '<user>')."""
        model = self._load_yolo(weights)
        names = _model_names(model)
        fixed = {index: name if name.endswith("_card") else f"{name}_card" for index, name in names.items()}
        if fixed != names:
            model.model.names = fixed
        return model

    def _load_face(self, spec):
        config = dict(spec) if isinstance(spec, dict) else {"db": spec}
        face_test = _load_module("lab_face_test", config.get("face_test", FACE_TEST_PATH))
        backend_name = config.get("backend", "insightface")
        if backend_name not in face_test.DEFAULT_THRESHOLD:
            raise LabVisionError(f"unknown face backend: {backend_name}")
        empty_db = config.get("empty_db") is True  # explicit classroom test: nobody enrolled
        db_path = Path(config["db"]).expanduser() if config.get("db") else Path(FACE_TEST_PATH).parent
        if db_path.is_dir():
            db_path = db_path / f"face_db_{backend_name}.npz"
        if not db_path.is_file() and not empty_db:
            raise LabVisionError(f"face DB not found (enroll first): {db_path}")
        args = types.SimpleNamespace(
            backend=backend_name, model=config.get("model", "buffalo_l"),
            det_size=config.get("det_size", 640), cpu=config.get("cpu", False),
            model_dir=str(config.get("model_dir", Path(FACE_TEST_PATH).parent / "models")))
        try:  # face_test exits the process on missing insightface / empty DB / failed download
            self._face_backend = face_test.make_backend(args)
            database = face_test.FaceDB(str(db_path), load=db_path.is_file())
            if database.names:
                threshold = config.get("threshold", face_test.DEFAULT_THRESHOLD[backend_name])
                self._matcher = face_test.Matcher(database, threshold, config.get("margin", 0.0))
            elif empty_db:
                self._matcher = None  # every genuine face is reported as Unknown
            else:
                raise LabVisionError(f"face DB has no enrolled faces: {db_path}")
        except SystemExit as error:
            raise LabVisionError(f"face model setup failed: {error}") from error
        self._face_test = face_test
        # face_camera: faces from a separate webcam (index, /dev/videoN or part of its name, e.g. "C270");
        # badge / item / drawer vision keep the RealSense. None = faces from the RealSense too (as before).
        self._face_camera_spec = config.get("camera")

    # -------------------------------------------------------------- lifecycle
    def close(self):
        self.stop_tablet()
        self.stop_viewer()
        camera, self._face_camera = getattr(self, "_face_camera", None), None
        if camera is not None:
            camera.release()
        with self._lock:
            self._closed = True
            source, self._source = self._source, None
            if source is not None:
                source.release()

    # ------------------------------------------------------------ live viewer
    def _tablet_scan(self, title):
        """외출·퇴근 등 작업 중 관측·스캔하는 동안 태블릿 작업 화면에 카메라를 띄운다(태블릿 UI 가 없으면 아무것도 안 함)."""
        tablet = getattr(self, "_tablet", None)
        view = getattr(tablet, "scan_view", None)
        return view(title) if view is not None else nullcontext()

    def _tablet_scan_frame(self, image, outlines):
        """관측·스캔 한 장과 그 인식 윤곽(_preview 의 outlines)을 바운딩 박스로 태블릿에 보낸다. 무시한 검출은 빼고."""
        tablet = getattr(self, "_tablet", None)
        if image is None or not hasattr(tablet, "scan_view"):
            return
        items = []
        for mask, text in outlines:
            if "무시" in text:  # 서랍 밖·위치 불명: 이번 작업에서 쓰지 않는 검출
                continue
            x, y, w, h = cv2.boundingRect(mask)
            if w == 0 or h == 0:
                continue
            label, _, rest = text.partition(" ")
            try:
                conf = float(rest.split()[0])
            except (IndexError, ValueError):
                conf = None
            items.append({"label": label, "conf": conf, "box": [x, y, x + w, y + h]})
        try:
            tablet.publish(image, items=items)
        except cv2.error as error:
            print(f"[태블릿 표시 실패(무시)] {error}", flush=True)

    def _tablet_items(self, image):
        """관리자 서랍 점검 화면에 그릴 물품 인식 결과. 그릴 때가 아니거나 모델을 다른 작업이 쓰는 중이면 None."""
        wants = getattr(self._tablet, "wants_items", None)
        if getattr(self, "_item_model", None) is None or wants is None or not wants():
            return None
        if not self._lock.acquire(blocking=False):  # 로봇 작업이 인식 모델을 쓰는 중: 박스 없이 영상만 보낸다
            return None
        try:
            return _predict(self._item_model, image, conf=TABLET_ITEM_CONF, imgsz=self._imgsz, device=self._device)
        finally:
            self._lock.release()

    def start_tablet(self, panel):
        self._tablet = panel
        self._tablet_stop = threading.Event()

        def stream():
            while not self._tablet_stop.wait(.10):
                source = self._source
                if source is None:
                    return
                try:
                    if self._tablet.wants_image():
                        image = source.try_read() if not self._preview_enabled else source.latest
                        if image is not None and time.monotonic() - source.latest_time < .4:
                            # panel.publish(image)
                            items = self._tablet_items(image)
                            panel.publish(image) if items is None else panel.publish(image, items=items)
                except (RuntimeError, cv2.error):
                    continue

        self._tablet_thread = threading.Thread(target=stream, daemon=True)
        self._tablet_thread.start()

    def stop_tablet(self):
        if self._tablet_thread is not None:
            self._tablet_stop.set()
            self._tablet_thread.join()

    def start_viewer(self):
        """Open the live camera window. It stays up for the whole run: plain video while the arm moves,
        annotated with boxes/outlines/labels while a recognition step is working."""
        if self._viewer_thread is not None:
            return
        self._viewer_stop.clear()
        self._viewer_thread = threading.Thread(target=self._viewer_loop, name="lockerbot-viewer", daemon=True)
        self._viewer_thread.start()

    def stop_viewer(self):
        self._viewer_stop.set()
        thread, self._viewer_thread = self._viewer_thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.)
        if thread is not None:
            try:
                cv2.destroyWindow(VIEWER_WINDOW)
            except cv2.error:
                pass

    def _viewer_loop(self):
        try:
            cv2.namedWindow(VIEWER_WINDOW, cv2.WINDOW_NORMAL)
        except cv2.error as error:
            print(f"[뷰어 꺼짐] 화면을 열 수 없습니다: {error}", flush=True)
            return
        while not self._viewer_stop.is_set():
            source = self._source
            if source is None:
                break
            try:
                source.try_read()
                frame = self.viewer_frame()
                if frame is not None:
                    cv2.imshow(VIEWER_WINDOW, frame)
                cv2.waitKey(15)
            except (RuntimeError, cv2.error):
                time.sleep(0.05)

    def viewer_frame(self):
        """What the window shows now: the latest annotated frame if fresh, else the plain latest frame."""
        source = self._source
        if source is None:
            return None
        published = self._published
        if published is not None and time.monotonic() - published[1] < VIEWER_ANNOTATION_SECONDS:
            return published[0]
        if source.latest is None:
            return None
        frame = source.latest.copy()
        cv2.putText(frame, "LIVE", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(frame, "LIVE", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (80, 255, 80), 1)
        return frame

    def _publish(self, frame):
        self._published = (frame, time.monotonic())

    @staticmethod
    def _label(out, text, x, y, color=(255, 200, 0), scale=0.55):
        cv2.putText(out, text, (int(x), int(max(15, y))), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4)
        cv2.putText(out, text, (int(x), int(max(15, y))), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1)

    def _preview(self, image, lines, *, overlay=None, detections=None, boxes=(), outlines=()):
        """Annotate a frame with what the recognition step sees and show it in the live viewer.

        boxes: (xyxy, text) rectangles; outlines: (mask, text) segmentation contours with a label.
        """
        if not self._preview_enabled or image is None:
            return
        try:
            if overlay is not None:
                out = overlay.copy()
            elif detections:
                out = self._vision.draw_detections(image, detections[:4])
            else:
                out = image.copy()
            for box, text in boxes:
                x1, y1, x2, y2 = (int(v) for v in box)
                cv2.rectangle(out, (x1, y1), (x2, y2), (255, 200, 0), 2)
                self._label(out, text, x1, y1 - 6)
            for mask, text in outlines:
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                if not contours:
                    continue
                contour = max(contours, key=cv2.contourArea)
                cv2.drawContours(out, [contour], -1, (0, 255, 255), 2)
                x, y, _, _ = cv2.boundingRect(contour)
                self._label(out, text, x, y - 6, (0, 255, 255))
            y = 24
            for line in lines:
                self._label(out, line, 10, y, (255, 255, 255), 0.6)
                y += 24
            self._publish(out)
        except cv2.error as error:
            print(f"[뷰어 표시 실패(무시)] {error}", flush=True)

    @staticmethod
    def _detection_lines(detections):
        if not detections:
            return ["no card"]
        return [f"{d['class']}: shape_ok={d['shape_ok']} aspect={d.get('aspect', 0):.2f} fill={d.get('fill', 0):.2f} "
                f"border={d['touches_border']}" for d in detections[:3]]

    def show_card_preview(self, seconds, text):
        """Show the live camera with the card segmentation result for `seconds` (a plain wait if the viewer is off)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self._preview_enabled:
                time.sleep(max(0., end - time.monotonic()))
                return
            with self._lock:
                image, _ = self._read()
                detections = _YoloCardFinder(self, self._any_card_as or "card", CARD_GRASP_CONF).find(image)
            self._preview(image, [text, f"{max(0., end - time.monotonic()):.0f}s", *self._detection_lines(detections)],
                          detections=detections)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _require_open(self):
        if self._closed or self._source is None:
            raise LabVisionError("LabVision is closed")

    def _read(self):
        """One color frame + aligned depth (mm). Camera failures raise, never return empty."""
        self._require_open()
        for _ in range(MAX_MISSING_FRAMES):
            try:
                image, depth = self._source.read()
            except RuntimeError as error:
                raise LabVisionError(f"RealSense read failed: {error}") from error
            if image is not None:
                return image, depth
        raise LabVisionError("RealSense returned no color frames")

    # ------------------------------------------------------------------- face
    @staticmethod
    def _webcam_source(spec):
        """cv2.VideoCapture source for `spec`: a number, a /dev/video path, or part of a V4L2 device name.

        By name the lowest-numbered capture node is used (a RealSense or a webcam exposes several /dev/video nodes;
        only the one with index 0 delivers the colour image)."""
        spec = str(spec)
        if spec.isdecimal():
            return int(spec)
        if spec.startswith("/dev/"):
            return spec
        nodes = []
        for folder in Path("/sys/class/video4linux").glob("video*"):
            try:
                name = (folder / "name").read_text().strip()
                index = int((folder / "index").read_text().strip() or 0)
            except (OSError, ValueError):
                continue
            if spec.lower() in name.lower() and index == 0:
                nodes.append((int(folder.name[5:]), name))
        if not nodes:
            raise LabVisionError(f"얼굴 인식 웹캠 '{spec}'을(를) 찾지 못했습니다(/sys/class/video4linux 의 장치 이름).")
        number, _ = min(nodes)
        return f"/dev/video{number}"

    def _read_face(self):
        """One colour frame for face recognition: from the face webcam when one is set, else the RealSense."""
        spec = getattr(self, "_face_camera_spec", None)
        if spec is None:
            image, _ = self._read()
            return image
        self._require_open()
        camera = getattr(self, "_face_camera", None)
        if camera is None:
            source = self._webcam_source(spec)
            camera = cv2.VideoCapture(source, cv2.CAP_V4L2)
            if not camera.isOpened():
                raise LabVisionError(f"얼굴 인식 웹캠을 열지 못했습니다: {source}")
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            for _ in range(5):  # let exposure settle
                camera.read()
            self._face_camera = camera
            width, height = camera.get(cv2.CAP_PROP_FRAME_WIDTH), camera.get(cv2.CAP_PROP_FRAME_HEIGHT)
            print(f"[얼굴 인식] 웹캠 {source} ({width:.0f}x{height:.0f})으로 얼굴을 봅니다.", flush=True)
        for _ in range(MAX_MISSING_FRAMES):
            ok, image = camera.read()
            if ok and image is not None:
                return image
        raise LabVisionError("얼굴 인식 웹캠에서 영상을 받지 못했습니다")

    def _analyze_faces(self, image):
        if self._matcher is None:  # empty_db test mode: detect only, nobody can match
            return [{**face, "name": self._face_test.UNKNOWN}
                    for face in self._face_backend.detect(image)]
        return self._face_test.analyze(self._face_backend, self._matcher, image)

    FACE_WINDOW_SECONDS = 2.5  # frames older than this no longer count towards a decision

    @staticmethod
    def _face_target(results, depth, image_shape, tracked):
        """Pick a central, nearby face, then keep its screen position for this attempt."""
        if depth is None:
            return results[0] if tracked is None and len(results) == 1 else None
        height, width = image_shape[:2]
        candidates = []
        for result in results:
            x1, y1, x2, y2 = result["bbox"]
            x, y = (x1 + x2) / 2, (y1 + y2) / 2
            centrality = math.hypot(x / width - .5, y / height - .5)
            if not (.25 <= x / width <= .75 and .15 <= y / height <= .85):
                continue
            rx, ry = max(1, int((x2 - x1) / 6)), max(1, int((y2 - y1) / 6))
            sample = depth[max(0, int(y) - ry):int(y) + ry + 1, max(0, int(x) - rx):int(x) + rx + 1]
            valid = sample[np.isfinite(sample) & (sample > 0)]
            if valid.size < 5:
                continue
            z = float(np.median(valid))
            if tracked is None:
                candidates.append((z + 400. * centrality, result, (x, y, z)))
            else:
                dx, dy = x - tracked[0], y - tracked[1]
                dz = abs(z - tracked[2])
                if math.hypot(dx, dy) <= max(width, height) * .12 and dz <= 250.:
                    candidates.append((math.hypot(dx, dy) + dz * .25, result, (x, y, z)))
        candidates.sort(key=lambda candidate: candidate[0])
        if not candidates:
            return None
        ambiguity = 45. if tracked is None else 15.
        if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < ambiguity:
            return None
        return candidates[0][1], candidates[0][2]

    def get_face(self, timeout=10.0, *, confirm_frames=3, min_det_score=0.6, min_face_px=60):
        """Confirm one central face tracked across frames. Never choose a known name over a closer face."""
        with self._lock:
            started = time.monotonic()
            deadline = started + timeout
            recent, tracked, missed_tracked = [], None, 0
            rejected, frames, best_seen = Counter(), 0, 0.
            while time.monotonic() < deadline:
                if getattr(self, "_face_camera_spec", None) is None:
                    image, depth = self._read()
                else:
                    image, depth = self._read_face(), None
                frames += 1
                seen = self._analyze_faces(image)
                if seen:
                    best_seen = max(best_seen, max(r["score"] for r in seen))
                results = [r for r in seen if r["score"] >= min_det_score
                           and r["bbox"][2] - r["bbox"][0] >= min_face_px]
                target = self._face_target(results, depth, image.shape, tracked)
                if target is not None and depth is not None:
                    target, tracked = target
                    missed_tracked = 0
                elif tracked is not None:
                    missed_tracked += 1
                    if missed_tracked >= confirm_frames:
                        tracked, missed_tracked = None, 0
                if getattr(self, "_tablet", None):
                    self._tablet.publish(image, [target] if target is not None else [])
                self._preview(image, ["FACE ID", f"faces: {len(seen)}"],
                              boxes=[(r["bbox"], f"{r['name']} {r['score']:.2f}"
                                      + (" (selected)" if r is target else "")) for r in seen])
                if target is None:
                    reason = ("no face" if not seen else "face too small or low score" if not results
                              else f"{len(results)} faces: no unambiguous central target")
                    rejected[reason] += 1
                    continue
                now = time.monotonic()
                window = max(self.FACE_WINDOW_SECONDS, (now - started) / frames * (confirm_frames + 1))
                recent = [(t, n) for t, n in recent if now - t <= window]
                recent.append((now, target["name"]))
                registered = {n for _, n in recent if n != self._face_test.UNKNOWN}
                if len(registered) > 1:
                    rejected["two registered names alternate"] += 1
                    continue
                for name in registered or {self._face_test.UNKNOWN}:
                    if sum(1 for _, n in recent if n == name) >= confirm_frames:
                        return name
            average = (time.monotonic() - started) / max(frames, 1)
            why = ", ".join(f"{reason} {count}" for reason, count in rejected.most_common()) or "-"
            raise LabVisionTimeout(f"stable central face not seen within {timeout:.1f}s: {frames} frames "
                                   f"({average:.2f} s each), rejected: {why}; best detector score {best_seen:.2f}")

    # ------------------------------------------------------------------ badge
    def get_badge(self, timeout=10.0, *, confirm_frames=3, conf=0.7):
        """Trained card class (e.g. 'hojin_card') when exactly one card is stably in view."""
        if self._any_card_as:
            return self._get_any_badge(timeout, confirm_frames)
        with self._lock:
            deadline = time.monotonic() + timeout
            last_label, streak, reason = None, 0, "no card"
            while time.monotonic() < deadline:
                image, _ = self._read()
                found = _one_per_card(_predict(self._card_model, image, conf=conf, imgsz=self._imgsz,
                                               device=self._device))
                if getattr(self, "_tablet", None):
                    self._tablet.publish(image, cards=found)
                if self._preview_enabled:
                    self._preview(image, [f"CARD ID: cards={len(found)} (need exactly 1)"],
                                  boxes=[(f["box"], f"{f['label']} {f['conf']:.2f}") for f in found],
                                  outlines=[(f["mask"], "") for f in found])
                if len(found) != 1:
                    last_label, streak = None, 0
                    reason = "no card" if not found else f"{len(found)} cards: " + ", ".join(
                        f"{f['label']} {f['conf']:.2f}" for f in found)
                    continue
                label = self._any_card_as or found[0]["label"]
                streak = streak + 1 if label == last_label else 1
                last_label = label
                if streak >= confirm_frames:
                    return label
            raise LabVisionTimeout(f"stable single card not seen within {timeout:.1f}s ({reason})")

    def _get_any_badge(self, timeout, confirm_frames):
        """Classroom test mode: any card seen for N frames counts as the badge.

        A frame counts when the YOLO card model sees at least one card (low confidence; the
        strongest one is used).
        """
        with self._lock:
            deadline = time.monotonic() + timeout
            streak = 0
            while time.monotonic() < deadline:
                image, _ = self._read()
                found = _predict(self._card_model, image, conf=ANY_CARD_CONF, imgsz=self._imgsz,
                                 device=self._device)
                if getattr(self, "_tablet", None):
                    self._tablet.publish(image, cards=found)
                self._preview(image, [f"CARD ID (any card): cards={len(found)}"],
                              boxes=[(f["box"], f"{f['label']} {f['conf']:.2f}") for f in found],
                              outlines=[(f["mask"], "") for f in found])
                if found:
                    streak += 1
                    if streak >= confirm_frames:
                        return self._any_card_as
                else:
                    streak = 0
            raise LabVisionTimeout(f"no card seen within {timeout:.1f}s (YOLO conf>={ANY_CARD_CONF})")

    # ------------------------------------------------------------ card target
    def follow_perception(self, label, *, conf=CARD_GRASP_CONF, camera_delay_s=0.05):
        """카드 따라가기용 카메라 스레드(card_follow.CameraPerception). start()/poll()/stop().

        card_target 과 같은 YOLO 카드 검출·깊이 완화 기준을 매 프레임 적용해 카드 3D 기하만 낸다(로봇 호출 없음).
        """
        import card_follow

        self._require_open()
        return card_follow.CameraPerception(
            self._source, _YoloCardFinder(self, label, conf), _relaxed_depth_status, card_follow.RealClock(),
            camera_delay_s, RELAXED_MIN_CARD_DEPTH_MM, label)

    def card_target(self, robot, calibration, label, timeout=30.0, *, confirm_frames=2,
                    conf=CARD_GRASP_CONF, min_edge_z_mm=None):
        """v5 CardPose (robot base mm) of the one fresh card of class `label`.

        Every frame is new; the same-class YOLO mask goes through track_card_v3.read_card
        (card_3d, depth checks, to_card_pose) with the v5 nearest-end grasp point selection
        measured from the current TCP. `confirm_frames` consecutive poses must agree
        (track_card_v3.card_matches); the latest one is returned.
        """
        names = set(_model_names(self._card_model).values())
        if not self._any_card_as and label not in names:
            raise ValueError(f"unknown card class {label!r}; trained: {sorted(names)}")
        tracker = self._tracker
        finder = _YoloCardFinder(self, label, conf)

        def select_edge(geometry, flange, hand_eye):
            reference = robot.tcp()[0]
            edge = tracker.nearest_grasp_point(geometry, flange, hand_eye, tcp_reference=reference)
            if edge is not None:
                return edge
            # Corner depth is often missing on a tilted card. The long center line still gives both ends.
            center = np.asarray(geometry.get("center_mm", ()), dtype=float)
            axis = np.asarray(geometry.get("long_axis", ()), dtype=float)
            if center.shape != (3,) or axis.shape != (3,) or not (np.isfinite(center).all() and np.isfinite(axis).all()):
                return None
            length = np.linalg.norm(axis)
            if length < 1e-6 or center[2] <= 0:
                return None
            ends = np.array([center + axis / length * CARD_LONG_MM / 2, center - axis / length * CARD_LONG_MM / 2])
            base_ends = tracker.transform_points(ends, flange, hand_eye)
            return ends[int(np.argmin(np.linalg.norm(np.asarray(base_ends) - np.asarray(reference[:3]), axis=1)))]

        import track_card_v3
        from unittest.mock import patch

        tablet = getattr(self, "_tablet", None)
        with (tablet.card_search() if tablet else nullcontext()), self._lock, patch.object(track_card_v3, "depth_status", _relaxed_depth_status):
            self._require_open()
            deadline = time.monotonic() + timeout
            previous, streak, status = None, 0, "NO FRAME"
            last_status, last_printed = None, 0.
            while time.monotonic() < deadline:
                try:
                    overlay, target, status = tracker.read_card(
                        self._source, finder, self._vision, label, robot, calibration,
                        require_lower_half=False, min_depth_mm=tracker.min_card_depth_mm,
                        select_grasp_point=select_edge,
                    )
                except RuntimeError as error:
                    raise LabVisionError(f"RealSense read failed: {error}") from error
                if target is not None and min_edge_z_mm is not None:
                    edge_z = float(target.edge[2])
                    if not math.isfinite(edge_z) or edge_z < min_edge_z_mm:
                        status = (f"CARD TOO LOW (grasp edge {edge_z:.0f} mm above BASE 0; needs {min_edge_z_mm:.0f} mm: "
                                  f"hold it higher)")
                        target = None
                if overlay is not None:
                    self._preview(overlay, [f"grasp point: {status}", f"stable frames {streak}/{confirm_frames}",
                                            *self._detection_lines(getattr(finder, "last", []))],
                                  overlay=overlay)
                category = status.split(" (")[0].split(":")[0]  # numbers in the text change every frame: report per cause
                if category != last_status or time.monotonic() - last_printed > 2.:
                    print(f"[카드 확인] {status}", flush=True)
                    last_status, last_printed = category, time.monotonic()
                if target is None or target.label != label:
                    previous, streak = None, 0
                    continue
                if previous is not None and _relaxed_match(previous, target):
                    streak += 1
                else:
                    streak = 1
                previous = target
                if streak >= confirm_frames:
                    return target
            raise LabVisionTimeout(f"stable {label} pose not seen within {timeout:.1f}s ({status})")

    # ------------------------------------------------------------ drawer floor
    def _still_frame(self, robot, *, attempts=30):
        """One color + aligned depth frame taken while the arm did not move (flange before == after)."""
        tracker = self._tracker
        for _ in range(attempts):
            before = robot.flange()
            image, depth = self._read()
            after = robot.flange()
            if depth is None:
                raise LabVisionError("aligned depth frame is missing")
            if (math.dist(before[:3], after[:3]) <= STATIONARY_MM
                    and tracker.angular_error(before, after) <= STATIONARY_DEG):
                return image, depth, after
        raise LabVisionTimeout("로봇이 멈춰 있는 프레임을 얻지 못했습니다.")

    def pick_floor_corners(self, robot, calibration, level, *, timeout=900.):
        """Live window: click the four floor corners of an opened drawer in perimeter order.

        Clicks only RECORD BASE coordinates (depth + flange hand-eye); nothing moves the robot.
        Keys: u undo, r reset, Enter/s save (needs 4 valid corners), q/Esc abort.
        Returns {"pixels", "corners", "flange", "image_size", "plane_rms_mm"}.
        """
        window = f"Drawer {level}F floor: click 4 corners in order (u undo, r reset, Enter save, q abort)"
        state = {"click": None}
        pixels, corners, anchor = [], [], [None]
        message = ["Click the first floor corner."]
        transform = self._tracker.transform_points

        def on_mouse(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN:
                state["click"] = (x, y)

        cv2.namedWindow(window)
        cv2.setMouseCallback(window, on_mouse)
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                with self._lock:
                    before = robot.flange()
                    image, depth = self._read()
                    after = robot.flange()
                moving = (math.dist(before[:3], after[:3]) > STATIONARY_MM
                          or self._tracker.angular_error(before, after) > STATIONARY_DEG)
                click, state["click"] = state["click"], None
                if click is not None:
                    try:
                        if moving:
                            raise ValueError("로봇이 움직이는 중입니다. 멈춘 뒤 다시 클릭하세요.")
                        if len(pixels) >= 4:
                            raise ValueError("이미 네 점입니다. u 로 지우거나 r 로 처음부터 하세요.")
                        if anchor[0] is not None and (math.dist(anchor[0][:3], after[:3]) > 1.
                                                      or self._tracker.angular_error(anchor[0], after) > 0.5):
                            raise ValueError("클릭 도중 팔 자세가 바뀌었습니다. r 로 처음부터 다시 클릭하세요.")
                        point, z = pixel_to_base(depth, self._source.intr, click, after, calibration, transform)
                        pixels.append(click)
                        corners.append(point)
                        anchor[0] = anchor[0] or list(after)
                        message = [f"corner {len(pixels)}: BASE ({point[0]:.0f}, {point[1]:.0f}, {point[2]:.0f}) mm, depth {z:.0f} mm"]
                    except ValueError as error:
                        message = [str(error)]
                    print(f"[바닥 클릭] {message[0]}", flush=True)
                verdict = None
                if len(corners) == 4:
                    try:
                        _, _, rms = drawer_space.validate_corners(corners)
                        verdict = f"OK plane rms {rms:.1f} mm - Enter to save"
                    except ValueError as error:
                        verdict = f"NG: {error}"
                self._draw_floor_clicks(image, window, pixels, [*message, *( [verdict] if verdict else [])], moving)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    raise FloorTeachAborted("바닥 교시를 취소했습니다.")
                if key == ord("u") and pixels:
                    pixels.pop(), corners.pop()
                    anchor[0] = anchor[0] if pixels else None
                elif key == ord("r"):
                    pixels.clear(), corners.clear()
                    anchor[0] = None
                    message = ["reset. Click the first floor corner."]
                elif key in (13, 10, ord("s")) and len(corners) == 4:
                    try:
                        _, _, rms = drawer_space.validate_corners(corners)
                    except ValueError as error:
                        message = [str(error)]
                        print(f"[바닥 저장 불가] {error}", flush=True)
                        continue
                    height, width = image.shape[:2]
                    return {"pixels": [list(p) for p in pixels], "corners": np.asarray(corners),
                            "flange": list(anchor[0]), "image_size": (width, height), "plane_rms_mm": rms}
            raise LabVisionTimeout("바닥 모서리 클릭 시간이 지났습니다.")
        finally:
            try:
                cv2.destroyWindow(window)
            except cv2.error:
                pass

    @staticmethod
    def _draw_floor_clicks(image, window, pixels, lines, moving):
        out = image.copy()
        points = np.array(pixels, dtype=np.int32).reshape(-1, 1, 2)
        if len(pixels) >= 2:
            cv2.polylines(out, [points], len(pixels) == 4, (0, 255, 255), 2)
        for index, (u, v) in enumerate(pixels, start=1):
            cv2.circle(out, (int(u), int(v)), 6, (0, 0, 255), -1)
            cv2.putText(out, str(index), (int(u) + 8, int(v) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        if moving:
            lines = ["ROBOT MOVING", *lines]
        y = 24
        for line in lines:
            cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
            cv2.putText(out, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            y += 22
        cv2.imshow(window, out)

    def observe_drawer(self, robot, calibration, floor, *, frames=3, conf=0.5, margin_mm=25., stride=2):
        """Stationary look into an opened drawer -> drawer_space.DrawerObservation (BASE mm).

        Depth is the per-pixel median of ``frames`` still frames. Points near the clicked floor are
        kept; the item model's silhouettes are projected onto their own measured top plane.
        """
        corners = np.asarray(floor["corners_base_mm"], dtype=float)
        low, high = corners[:, :2].min(axis=0) - margin_mm, corners[:, :2].max(axis=0) + margin_mm
        transform = self._tracker.transform_points
        # with self._lock:
        with self._tablet_scan("서랍 관측"), self._lock:
            self._require_open()
            intr = self._source.intr
            stack, image, flange = [], None, None
            for _ in range(frames):
                image, depth, flange = self._still_frame(robot)
                stack.append(depth.astype(np.float32))
            depth = np.median(np.stack(stack), axis=0)
            depth[np.min(np.stack(stack), axis=0) <= 0] = 0.  # a pixel must be valid in every frame
            rows, cols = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
            z = depth[rows, cols].astype(np.float64).ravel()
            good = (z >= 100.) & (z <= 1000.)
            u, v = cols.ravel()[good].astype(np.float64), rows.ravel()[good].astype(np.float64)
            z = z[good]
            camera = np.column_stack(((u - intr.cx) / intr.fx * z, (v - intr.cy) / intr.fy * z, z))
            base = np.asarray(transform(camera, flange, calibration), dtype=float).reshape(-1, 3)
            keep = ((base[:, 0] >= low[0]) & (base[:, 0] <= high[0])
                    & (base[:, 1] >= low[1]) & (base[:, 1] <= high[1]))
            base = base[keep]
            polygons, labels, unprojected, shown = [], [], 0, []
            floor_z = float(np.mean(corners[:, 2]))
            contour = corners[:, :2].astype(np.float32).reshape(-1, 1, 2)
            for item in _predict(self._item_model, image, conf=conf, imgsz=self._imgsz, device=self._device):
                mask = item["mask"]
                point = self._mask_point(mask, depth, intr, 100., 1000.)
                center = None if point is None else np.asarray(transform(point, flange, calibration), dtype=float)
                # Where is it? Only what is inside the drawer's floor square matters: a person's foot or anything else
                # the camera sees around the drawer is ignored (it used to make the whole level untrusted and stop the run).
                place = None if center is None else center[:2]
                if place is None:
                    seen_on_floor = self._mask_footprint(mask, intr, np.array([0., 0., floor_z]), flange, calibration)
                    if seen_on_floor is not None and len(seen_on_floor) >= 3:
                        place = np.asarray(seen_on_floor, dtype=float)[:, :2].mean(axis=0)
                if place is None:  # one ray through the mask's centre pixel, down to the drawer floor height
                    rows_, cols_ = np.nonzero(mask)
                    if len(rows_):
                        u0, v0 = float(cols_.mean()), float(rows_.mean())
                        ray = np.array([[(u0 - intr.cx) / intr.fx * z, (v0 - intr.cy) / intr.fy * z, z] for z in (100., 1000.)])
                        near, far = np.asarray(transform(ray, flange, calibration), dtype=float).reshape(-1, 3)
                        if abs(far[2] - near[2]) > 1e-6:
                            t = (floor_z - near[2]) / (far[2] - near[2])
                            if t > 0.:
                                place = (near + t * (far - near))[:2]
                if place is None:
                    shown.append((mask, f"{item['label']} {item['conf']:.2f} (위치 불명, 무시)"))
                    print(f"[서랍 관측] {item['label']} {item['conf']:.2f}: 위치를 알 수 없어(깊이·바닥 투영 모두 실패) 서랍 물품으로 "
                          "세지 않습니다.", flush=True)
                    continue
                if place is not None:
                    outside = -float(cv2.pointPolygonTest(contour, (float(place[0]), float(place[1])), True))
                    if outside > DRAWER_DETECT_MARGIN_MM:
                        shown.append((mask, f"{item['label']} {item['conf']:.2f} (서랍 밖, 무시)"))
                        print(f"[서랍 관측] {item['label']} {item['conf']:.2f}: 중심 ({place[0]:.0f}, {place[1]:.0f}) 이 서랍 바닥 "
                              f"네모에서 {outside:.0f} mm 밖이라 무시합니다.", flush=True)
                        continue
                shown.append((mask, f"{item['label']} {item['conf']:.2f}"))
                footprint = None
                if center is not None:
                    footprint = self._mask_footprint(mask, intr, center, flange, calibration)
                if footprint is not None and len(footprint) >= 3:
                    polygons.append(cv2.convexHull(footprint).reshape(-1, 2).astype(float))
                    labels.append(item["label"])
                    continue
                # 실루엣 투영이 안 되는 물품(화면 가장자리에 걸림 등): 마스크 안의 실제 깊이 점들의 BASE 위 껍질을 점유로 쓴다.
                mask_rows, mask_cols = np.nonzero(mask)
                mask_z = depth[mask_rows, mask_cols].astype(np.float64)
                usable = (mask_z >= 100.) & (mask_z <= 1000.)
                if usable.sum() >= 30 and usable.mean() >= 0.5:
                    mu, mv, mz = mask_cols[usable].astype(float), mask_rows[usable].astype(float), mask_z[usable]
                    cloud = np.asarray(transform(np.column_stack(((mu - intr.cx) / intr.fx * mz,
                                                                  (mv - intr.cy) / intr.fy * mz, mz)),
                                                 flange, calibration), dtype=float).reshape(-1, 3)
                    polygons.append(cv2.convexHull(cloud[:, :2].astype(np.float32)).reshape(-1, 2).astype(float))
                    labels.append(item["label"])
                else:
                    # 깊이가 거의 없는 물품(반짝이는 케이스·형광등 반사): 실루엣을 서랍 바닥 높이에 투영한다.
                    # 바닥 높이에 투영한 실루엣은 물품 전체(윗면·옆면)를 덮으므로 실제보다 크게(안전하게) 막힌다.
                    footprint = self._mask_footprint(mask, intr, np.array([0., 0., floor_z]), flange, calibration)
                    if footprint is not None and len(footprint) >= 3:
                        polygons.append(cv2.convexHull(footprint).reshape(-1, 2).astype(float))
                        labels.append(item["label"])
                        print(f"[서랍 관측] {item['label']}: 깊이가 없어 실루엣을 바닥 높이에 투영해 막힌 곳으로 둡니다.", flush=True)
                    else:
                        unprojected += 1  # 화면 가장자리에 걸리고 깊이도 없어 크기를 알 수 없음: 그 층은 신뢰하지 않는다
            self._preview(image, ["DRAWER OBSERVE", f"{len(base)} floor pts, {len(polygons)} items"], outlines=shown)
            self._tablet_scan_frame(image, shown)
            return drawer_space.DrawerObservation(base, polygons, int(good.sum()), unprojected, labels)

    # ------------------------------------------------------------------ items
    # def scan_items(self, robot, calibration, timeout=15.0, *, samples=8, min_fraction=0.6,
    #                conf=0.6, labels=None, min_depth_mm=150.0, max_depth_mm=1000.0,
    #                merge_mm=30.0, finger_opening_mm=None, max_base_z_mm=None):
    # require_axis=False: 트레이에 놓은 뒤 확인·빈자리 보기처럼 위치·윤곽만 필요할 때. 짧은 폭 방향이 프레임마다
    #   흔들려도 오류로 끝내지 않고 그 물품의 방향을 None 으로 돌려준다(집기용 스캔은 기본값 True 로 지금처럼 엄격).
    def scan_items(self, robot, calibration, timeout=15.0, *, samples=8, min_fraction=0.6,
                   conf=0.6, labels=None, min_depth_mm=150.0, max_depth_mm=1000.0,
                   merge_mm=30.0, finger_opening_mm=None, max_base_z_mm=None, require_axis=True):
        """Stable item detections in BASE mm, including a planar short axis when identifiable.

        `samples` frames are taken while the arm stands still (flange unchanged across each
        read). Detections are merged across frames by class and base position; one seen in
        at least `min_fraction` of the samples is stable. Position = mask centroid pixel with
        the median depth inside the mask, moved camera -> flange -> base with `calibration`.
        Camera/model failure, too few valid frames, or an item that is seen but never gets a
        usable depth raises instead of returning [].
        """
        tracker = self._tracker
        names = set(_model_names(self._item_model).values())
        wanted = names if labels is None else set(labels)
        if not wanted <= names:
            raise ValueError(f"unknown item classes {sorted(wanted - names)}; trained: {sorted(names)}")
        need = max(1, math.ceil(samples * min_fraction))

        # with self._lock:
        with self._tablet_scan("물품 스캔"), self._lock:
            self._require_open()
            intr = self._source.intr
            deadline = time.monotonic() + timeout
            clusters, depthless, taken = [], {}, 0
            finger_regions, excluded, high = None, Counter(), Counter()
            while taken < samples:
                if time.monotonic() >= deadline:
                    raise LabVisionTimeout(
                        f"only {taken}/{samples} still frames within {timeout:.1f}s")
                before = robot.flange()
                image, depth = self._read()
                after = robot.flange()
                if depth is None:
                    raise LabVisionError("aligned depth frame is missing")
                if (math.dist(before[:3], after[:3]) > STATIONARY_MM
                        or tracker.angular_error(before, after) > STATIONARY_DEG):
                    continue  # arm still moving: this frame is not a valid sample
                taken += 1
                if finger_opening_mm is not None and finger_regions is None:
                    tcp, _ = robot.tcp()
                    finger_regions = tray_finger_regions(depth.shape, intr, tcp, after, calibration, finger_opening_mm)
                finger_pixels = None
                if finger_regions:
                    finger_pixels = np.zeros(depth.shape, dtype=bool)
                    for region, far_depth in finger_regions:
                        finger_pixels |= region & (~np.isfinite(depth) | (depth <= far_depth))
                seen = set()
                shown = []
                for item in _predict(self._item_model, image, conf=conf, imgsz=self._imgsz,
                                     device=self._device):
                    if item["label"] not in wanted:
                        continue
                    mask = item["mask"]
                    mostly_finger = False
                    if finger_pixels is not None:
                        removed = (mask != 0) & finger_pixels
                        if removed.any():
                            mostly_finger = 2 * np.count_nonzero(removed) >= cv2.countNonZero(mask)
                            mask = mask.copy()
                            mask[removed] = 0
                    camera_point = self._mask_point(mask, depth, intr, min_depth_mm, max_depth_mm)
                    if camera_point is None:
                        if mostly_finger:
                            excluded[item["label"]] += 1
                            continue
                        shown.append((mask, f"{item['label']} {item['conf']:.2f} (no depth)"))
                        depthless[item["label"]] = depthless.get(item["label"], 0) + 1
                        continue
                    base = np.asarray(tracker.transform_points(camera_point, after, calibration),
                                      dtype=float)
                    if max_base_z_mm is not None and base[2] > max_base_z_mm:
                        # something in the air (the gripper's own fingers seen from the camera), not an item on the tray
                        high[item["label"]] += 1
                        shown.append((mask, f"{item['label']} {item['conf']:.2f} (Z {base[2]:.0f} mm: 공중, 제외)"))
                        continue
                    footprint = self._mask_footprint(mask, intr, base, after, calibration)
                    grasp = None if footprint is None else self._grasp_from_footprint(footprint, item["label"])
                    if grasp is None:
                        if mostly_finger:
                            excluded[item["label"]] += 1
                            continue
                        depthless[item["label"]] = depthless.get(item["label"], 0) + 1
                        continue
                    shown.append((mask, f"{item['label']} {item['conf']:.2f} w={grasp[0]:.0f}mm"))
                    match = self._nearest_cluster(clusters, item["label"], base, merge_mm, seen)
                    if match is None:
                        match = {"label": item["label"], "points": [], "grasps": [], "outlines": [], "hits": 0}
                        clusters.append(match)
                    match["points"].append(base)
                    match["grasps"].append(grasp)
                    hull = cv2.convexHull(footprint).reshape(-1, 2)
                    match["outlines"].append(hull - base[:2])
                    match["hits"] += 1
                    seen.add(id(match))
                self._preview(image, ["ITEM SCAN", f"sample {taken}/{samples}, items {len(shown)}"], outlines=shown)
                self._tablet_scan_frame(image, shown)

            if high:
                counts = ", ".join(f"{label} {count}건" for label, count in sorted(high.items()))
                print(f"[트레이 스캔] 트레이 위 {max_base_z_mm:.0f} mm 보다 높은 곳의 검출은 물품이 아니라 공중(그리퍼 손가락 등)이라 제외: "
                      f"{counts}", flush=True)
            if excluded:
                counts = ", ".join(f"{label} {count}건" for label, count in sorted(excluded.items()))
                print(f"[트레이 스캔] 그리퍼 손가락 위치의 오검출 제외: {counts}", flush=True)
            stable = [c for c in clusters if c["hits"] >= need]
            unstable = [c for c in clusters if c["hits"] < need]
            if unstable and not stable:
                raise LabVisionError("트레이 물품 관측이 안정되지 않았습니다. 물품을 고정하고 다시 확인하세요.")
            for cluster in unstable:  # 여러 물품 중 일부가 가끔만 보이면 그 물품만 제외하고 진행한다
                print(f"[스캔] {cluster['label']}는 {cluster['hits']}/{samples}프레임만 보여 이번에는 제외합니다.", flush=True)
            for label, count in depthless.items():
                if count >= need and not any(c["label"] == label for c in stable):
                    raise LabVisionError(f"{label} detected but depth is unusable ({count} frames)")
            result = []
            for cluster in stable:
                xyz = np.median(np.asarray(cluster["points"]), axis=0)
                # width, axis, period = self._stable_grasp(cluster["grasps"])
                try:
                    width, axis, period = self._stable_grasp(cluster["grasps"])
                except LabVisionError as error:
                    if require_axis:
                        raise
                    # 위치 확인용: 방향만 흔들리는 물품도 '트레이 위에 있음'으로 본다
                    width, axis, period = max(g[0] for g in cluster["grasps"]), None, 180.
                    print(f"[스캔] {cluster['label']}: {error} → 위치 확인용이라 방향 없이 진행합니다.", flush=True)
                outline = self._median_outline(cluster["outlines"])
                result.append(ItemDetection(cluster["label"], tuple(float(v) for v in xyz), width, axis, outline, period))
            result.sort(key=lambda entry: (entry.label, entry.xyz))
            return result

    def _mask_footprint(self, mask, intr, base_center, flange, calibration):
        """Silhouette rays intersected with the measured horizontal surface in BASE -> (N, 2) xy or None."""
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        outline = max(contours, key=cv2.contourArea).reshape(-1, 2)
        if len(outline) < 3:
            return None
        u, v = outline.T
        height, width = mask.shape
        if u.min() <= 1 or v.min() <= 1 or u.max() >= width - 2 or v.max() >= height - 2:
            return None
        rays = np.column_stack(((u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, np.ones(len(outline))))
        transform = self._tracker.transform_points
        origin = transform(np.zeros(3), flange, calibration)
        directions = transform(rays, flange, calibration) - origin
        if (not np.isfinite(directions).all() or np.any(directions[:, 2] >= -0.05)
                or base_center[2] >= origin[2]):
            return None
        distance = (base_center[2] - origin[2]) / directions[:, 2]
        xy = (origin + distance[:, None] * directions)[:, :2]
        if not np.isfinite(xy).all():
            return None
        return xy.astype(np.float32)

    @staticmethod
    def _grasp_from_footprint(footprint, label=None):
        """(grip width mm, closing axis deg or None, axis period deg) of a footprint outline.

        Elongated: the short side, period 180. Rounded square (the earphone case): the SIDE length and the angle of its
        sides, period 90 -- the pads close across a pair of sides, never across the diagonal. Round (a can seen from
        above): the diameter and no axis.
        """
        corners = cv2.boxPoints(cv2.minAreaRect(footprint))
        edges = np.roll(corners, -1, axis=0) - corners
        lengths = np.linalg.norm(edges, axis=1)
        width, length = float(lengths.min()), float(lengths.max())
        if width <= 0.:
            return None
        if length / width < SQUARE_RATIO:
            fill = cv2.contourArea(cv2.convexHull(footprint)) / max(width * length, 1e-6)
            if label in SQUARE_LABELS or fill >= SQUARE_FILL:
                x, y = edges[0]
                return (width + length) / 2., math.degrees(math.atan2(y, x)) % 90., 90.
            # Orientation is ambiguous. A bounded diameter leaves room for the taught closing direction.
            _, radius = cv2.minEnclosingCircle(footprint)
            return 2. * radius, None, 180.
        x, y = edges[int(np.argmin(lengths))]
        return width, math.degrees(math.atan2(y, x)) % 180., 180.

    def _mask_grasp(self, mask, intr, base_center, flange, calibration, label=None):
        """Intersect silhouette rays with the measured horizontal surface in BASE."""
        footprint = self._mask_footprint(mask, intr, base_center, flange, calibration)
        return None if footprint is None else self._grasp_from_footprint(footprint, label)

    @staticmethod
    def _median_outline(outlines):
        """The sample outline (relative to its own centre) whose area is the median of all samples."""
        if not outlines:
            return ()
        areas = [drawer_space.polygon_area(o) for o in outlines]
        chosen = outlines[int(np.argsort(areas)[len(areas) // 2])]
        return tuple((float(x), float(y)) for x, y in chosen)

    @staticmethod
    def _stable_grasp(samples):
        """(width, axis, period) over the frames; samples are (width, axis, period) or the older (width, axis)."""
        samples = [(*sample, 180.) if len(sample) == 2 else tuple(sample) for sample in samples]
        widths, angles, periods = zip(*samples)
        median = float(np.median(widths))
        if max(widths) - min(widths) > max(5., 0.2 * median):
            raise LabVisionError("물품의 파지 폭이 안정되지 않았습니다.")
        if all(angle is None for angle in angles):
            return max(widths), None, 180.
        if any(angle is None for angle in angles) or len(set(periods)) != 1:
            raise LabVisionError("물품의 짧은 폭 방향이 안정되지 않았습니다.")
        period = periods[0]
        # Opposite directions (and, for a square, quarter turns) are the same closing axis.
        scaled = np.radians(angles) * (360. / period)
        axis = math.degrees(math.atan2(np.sin(scaled).sum(), np.cos(scaled).sum())) * period / 360.
        if any(abs(math.remainder(angle - axis, period)) > 15. for angle in angles):
            raise LabVisionError("물품의 짧은 폭 방향이 안정되지 않았습니다.")
        return max(widths), axis % period, period

    @staticmethod
    def _nearest_cluster(clusters, label, point, merge_mm, taken_this_frame):
        best, best_distance = None, merge_mm
        for cluster in clusters:
            if cluster["label"] != label or id(cluster) in taken_this_frame:
                continue
            distance = float(np.linalg.norm(np.median(np.asarray(cluster["points"]), axis=0) - point))
            if distance <= best_distance:
                best, best_distance = cluster, distance
        return best

    @staticmethod
    def _mask_point(mask, depth_mm, intr, min_depth_mm, max_depth_mm):
        """Camera-frame (x, y, z) mm of the mask centroid using median mask depth, or None."""
        area = int(cv2.countNonZero(mask))
        if area < 50:
            return None
        inner = cv2.erode(mask, np.ones((5, 5), np.uint8))
        if cv2.countNonZero(inner) < 30:
            inner = mask
        rows, cols = np.nonzero(inner)
        z = depth_mm[rows, cols].astype(np.float64)
        good = (z >= min_depth_mm) & (z <= max_depth_mm)
        if good.sum() < 30 or good.sum() < 0.3 * z.size:
            return None
        z = z[good]
        median = float(np.median(z))
        z = z[np.abs(z - median) <= 30.0]
        if z.size < 20:
            return None
        median = float(np.median(z))
        moments = cv2.moments(mask, binaryImage=True)
        if moments["m00"] <= 0:
            return None
        u, v = moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]
        return np.array([(u - intr.cx) / intr.fx * median, (v - intr.cy) / intr.fy * median, median])
