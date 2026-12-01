"""카메라와 모델을 감싸는 작은 어댑터들.

모델을 바꾸고 싶으면 이 파일의 클래스만 바꾸면 됩니다. 노드/판단 로직(core.py)은
아래 모양만 알고 있어요.

  Frame                      : color(BGR), depth(m, 없으면 None), intr(없으면 None)
  카메라   .read() -> Frame | None , .close()
  카드/물품 검출기  .detect(frame) -> list[CardInfo]      (vendor.card_seg.CardInfo)
  얼굴 인식기      .recognize(frame) -> FaceHit | None   (core.FaceHit)

CardInfo 를 공통 형식으로 쓰는 이유: 팀 코드(realsense_card_test.py)의 analyze_mask 가
중심 XYZ, 회전각, 평면 법선, 크기를 이미 계산해 주기 때문입니다.
"""
from __future__ import annotations

import os
import time
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np

from .core import FaceHit
from .vendor import card_seg


@dataclass
class Frame:
    color: np.ndarray
    depth: np.ndarray | None
    intr: card_seg.Intrinsics | None
    stamp: float                 # UTC unix 초 (수신 시각)


# ---------------------------------------------------------------------------
# 카메라
# ---------------------------------------------------------------------------
class RealSenseCamera:
    """pyrealsense2 로 컬러 + 정렬된 깊이. 팀 코드의 RealSenseSource 를 그대로 씁니다."""

    def __init__(self, width=1280, height=720, fps=30, serial="", hole_fill=2):
        self.src = card_seg.RealSenseSource(width, height, fps, serial or None,
                                            None if hole_fill < 0 else hole_fill)
        self.intr = self.src.intr

    def read(self) -> Frame | None:
        color, depth = self.src.read()
        if color is None:
            return None
        return Frame(color, depth, self.intr, time.time())

    def close(self):
        self.src.release()


class ImageCamera:
    """사진 한 장을 계속 돌려주는 가짜 카메라 (깊이 없음). 모델만 먼저 확인할 때."""

    def __init__(self, path, fps=10):
        import cv2
        self.img = cv2.imread(path)
        if self.img is None:
            raise RuntimeError(f"사진을 열 수 없습니다: {path}")
        self.dt = 1.0 / max(1, fps)

    def read(self) -> Frame | None:
        time.sleep(self.dt)
        return Frame(self.img.copy(), None, None, time.time())

    def close(self):
        pass


class BlankCamera:
    """mock 모드용 검은 화면 + 0.5m 평면 깊이."""

    def __init__(self, width=640, height=480, fps=15):
        self.color = np.zeros((height, width, 3), np.uint8)
        self.depth = np.full((height, width), 0.5, np.float32)
        self.intr = card_seg.Intrinsics(fx=600.0, fy=600.0, ppx=width / 2, ppy=height / 2)
        self.dt = 1.0 / max(1, fps)

    def read(self) -> Frame | None:
        time.sleep(self.dt)
        return Frame(self.color, self.depth, self.intr, time.time())

    def close(self):
        pass


def make_camera(source: str, width: int, height: int, fps: int, serial: str = "", hole_fill: int = 2):
    """source: realsense | mock | image:/경로.jpg"""
    if source == "realsense":
        return RealSenseCamera(width, height, fps, serial, hole_fill)
    if source == "mock":
        return BlankCamera()
    if source.startswith("image:"):
        return ImageCamera(source[len("image:"):], fps)
    raise ValueError(f"알 수 없는 camera_source: {source}")


class FrameGrabber:
    """카메라를 혼자 여는 스레드. 액션 실행과 미리보기가 같은 최신 프레임을 나눠 씁니다.
    (카메라를 두 번 열지 않으려고 둔 것)"""

    def __init__(self, camera, max_none=30):
        import threading
        self.camera = camera
        self.max_none = max_none
        self._cond = threading.Condition()
        self._frame = None
        self._seq = 0
        self._dead = False
        self._stop = False
        self._thread = threading.Thread(target=self._loop, name="frame_grabber", daemon=True)
        self._thread.start()

    def _loop(self):
        misses = 0
        while not self._stop:
            try:
                f = self.camera.read()
            except Exception:
                f = None
            if f is None:
                misses += 1
                if misses > self.max_none:
                    with self._cond:
                        self._dead = True
                        self._cond.notify_all()
                    return
                time.sleep(0.01)
                continue
            misses = 0
            with self._cond:
                self._frame, self._seq = f, self._seq + 1
                self._cond.notify_all()

    def latest(self):
        """(seq, frame). 아직 없으면 (0, None)."""
        with self._cond:
            return self._seq, self._frame

    def wait_next(self, after_seq, timeout=1.0):
        """after_seq 보다 새 프레임을 기다림. 시간 안에 없으면 (after_seq, None)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq > after_seq or self._dead or self._stop, timeout)
            if self._seq > after_seq:
                return self._seq, self._frame
            return after_seq, None

    @property
    def alive(self):
        return not self._dead and not self._stop

    def stream(self, max_wait_s=2.0):
        """액션용 제너레이터: 새 프레임만 하나씩. 카메라가 멈추면 끝."""
        seq, _ = self.latest()
        waited = 0.0
        while self.alive:
            seq2, f = self.wait_next(seq, 0.2)
            if f is None:
                waited += 0.2
                if waited > max_wait_s:
                    return
                continue
            waited, seq = 0.0, seq2
            yield f

    def close(self):
        self._stop = True
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=2.0)
        self.camera.close()


# ---------------------------------------------------------------------------
# 디버그 그림 (이름 + conf 만 표시)
# ---------------------------------------------------------------------------
_PALETTE = [(0, 200, 255), (255, 120, 0), (0, 255, 120), (255, 0, 200), (120, 120, 255), (0, 255, 255)]
_text_drawer = None


def _drawer():
    global _text_drawer
    if _text_drawer is None:
        from .vendor import face_rec
        _text_drawer = face_rec.TextDrawer()      # 한글 이름도 보이게 (PIL + 나눔/Noto 폰트)
    return _text_drawer


def draw_debug(color, cards=(), faces=(), header=""):
    """cards: CardInfo 목록 (마스크·박스), faces: FaceHit 목록. 박스 글자는 '이름 conf' 만."""
    import cv2
    out = color.copy()
    texts = []
    if cards:
        overlay = out.copy()
        for i, c in enumerate(cards):
            col = _PALETTE[i % len(_PALETTE)]
            polys = c.extra.get("polys") or [np.asarray(c.rect_pts)]
            cv2.fillPoly(overlay, [np.round(np.asarray(p)).astype(np.int32) for p in polys], col)
        out = cv2.addWeighted(overlay, 0.35, out, 0.65, 0)
        for i, c in enumerate(cards):
            col = _PALETTE[i % len(_PALETTE)]
            x1, y1, x2, y2 = [int(v) for v in c.box_xyxy]
            cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
            texts.append((f"{c.extra.get('name', '?')} {c.conf:.2f}", (x1, max(0, y1 - 26)), col, 22))
    for f in faces:
        known = f.name and f.name != "Unknown"
        col = (0, 220, 0) if known else (0, 0, 255)
        x1, y1, x2, y2 = [int(v) for v in f.bbox]
        cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
        texts.append((f"{f.name or 'Unknown'} {f.score:.2f}", (x1, max(0, y1 - 26)), col, 22))
    if header:
        cv2.rectangle(out, (0, 0), (out.shape[1], 34), (0, 0, 0), -1)
        texts.append((header, (8, 5), (255, 255, 255), 22))
    try:
        _drawer().draw(out, texts)
    except Exception:
        for t, (x, y), col, size in texts:
            cv2.putText(out, t, (int(x), int(y + size)), cv2.FONT_HERSHEY_SIMPLEX, size / 32, col, 2, cv2.LINE_AA)
    return out


def frame_stream(camera, max_none=30):
    """카메라에서 프레임을 계속 꺼내는 제너레이터. 연속으로 못 받으면 멈춤."""
    misses = 0
    while True:
        f = camera.read()
        if f is None:
            misses += 1
            if misses > max_none:
                return
            continue
        misses = 0
        yield f


# ---------------------------------------------------------------------------
# 세그 검출기 (카드 best.pt / 물품 best.pt)
# ---------------------------------------------------------------------------
def seg_args(**kw) -> SimpleNamespace:
    """card_seg.run_model 이 받는 args 와 같은 이름/기본값."""
    base = dict(conf=0.70, track_conf=0.50, iou=0.5, imgsz=640, device=None, max_det=10,
                mask_far=False, max_distance=1.0, drop_no_depth=False, depth_min=0.1, depth_max=3.0,
                merge_gap=40.0, merge_depth=0.03, merge_max_scale=1.3)
    base.update({k: v for k, v in kw.items() if k in base})
    if base["device"] in ("", "auto"):
        base["device"] = None
    return SimpleNamespace(**base)


class YoloSegDetector:
    """학습한 YOLO-seg 가중치. 팀 코드 run_model(병합, 거리 필터, analyze_mask) 그대로."""

    def __init__(self, weights: str, args: SimpleNamespace):
        if not os.path.exists(weights):
            raise FileNotFoundError(f"모델 파일이 없습니다: {weights}")
        from ultralytics import YOLO
        self.model = YOLO(weights)
        self.args = args
        self.names = dict(getattr(self.model, "names", {}) or {})

    def detect(self, frame: Frame):
        cards, _n_far, _res = card_seg.run_model(self.model, frame.color, self.args, frame.depth, frame.intr)
        return cards


class YoloWorldDetector:
    """YOLO-World (학습 없이 글자 프롬프트). 마스크가 없어서 박스 안쪽 70% 사각형을 마스크로 씁니다.
    pose 는 대략값이라 FIND_ITEMS 위치 확인용, 집기에는 학습한 seg 모델을 권장합니다."""

    def __init__(self, weights: str, groups: dict, conf=0.15, iou=0.5, imgsz=640, device=None,
                 depth_min=0.1, depth_max=3.0, max_distance=1.0):
        from ultralytics import YOLOWorld
        self.model = YOLOWorld(weights)
        self.texts, self.owner = [], []
        for g, ps in groups.items():
            for p in ps:
                self.texts.append(p)
                self.owner.append(g)
        self.model.set_classes(self.texts)
        self.kw = dict(conf=conf, iou=iou, imgsz=imgsz, device=device or None, verbose=False)
        self.depth_min, self.depth_max, self.max_distance = depth_min, depth_max, max_distance

    def detect(self, frame: Frame):
        import cv2
        r = self.model.predict(frame.color, **self.kw)[0]
        out = []
        if r.boxes is None:
            return out
        h, w = frame.color.shape[:2]
        raw = sorted(((self.owner[k], b, float(c)) for b, c, k in zip(
            r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(), r.boxes.cls.cpu().numpy().astype(int))),
            key=lambda t: -t[2])
        keep = []
        for g, b, c in raw:          # 같은 그룹 프롬프트가 겹쳐 잡으면 점수 높은 것 하나만
            if all(not (kg == g and _iou(kb, b) > 0.5) for kg, kb, _ in keep):
                keep.append((g, b, c))
        for g, b, c in keep:
            x1, y1, x2, y2 = b
            cx, cy, bw, bh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) * 0.35, (y2 - y1) * 0.35
            mask = np.zeros((h, w), np.uint8)
            cv2.rectangle(mask, (int(cx - bw), int(cy - bh)), (int(cx + bw), int(cy + bh)), 1, -1)
            info = card_seg.analyze_mask(mask, c, [float(v) for v in b], frame.depth, frame.intr,
                                         self.depth_min, self.depth_max)
            if info is None:
                continue
            if self.max_distance > 0 and info.depth_m is not None and info.depth_m > self.max_distance:
                continue
            info.extra["name"] = g
            info.extra["merged_from"] = 1
            out.append(info)
        return out


def _iou(a, b):
    x1, y1, x2, y2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


class MockSegDetector:
    """모델 없이 노드 통신만 확인할 때. labels 마다 카드 크기 사각형 하나를 '검출'합니다."""

    def __init__(self, labels, depth_min=0.1, depth_max=3.0):
        self.labels = list(labels)
        self.depth_min, self.depth_max = depth_min, depth_max

    def detect(self, frame: Frame):
        import cv2
        h, w = frame.color.shape[:2]
        out = []
        for i, label in enumerate(self.labels):
            z = 0.5
            L = 0.086 * frame.intr.fx / z if frame.intr else 120
            S = 0.054 * frame.intr.fy / z if frame.intr else 75
            cx = w * (i + 1) / (len(self.labels) + 1)
            rect = ((cx, h / 2), (L, S), 10.0 * i)
            pts = cv2.boxPoints(rect).astype(np.int32)
            mask = np.zeros((h, w), np.uint8)
            cv2.fillPoly(mask, [pts], 1)
            x1, y1 = pts.min(axis=0)
            x2, y2 = pts.max(axis=0)
            info = card_seg.analyze_mask(mask, 0.95, [x1, y1, x2, y2], frame.depth, frame.intr,
                                         self.depth_min, self.depth_max)
            if info is not None:
                info.extra["name"] = label
                info.extra["merged_from"] = 1
                out.append(info)
        return out


# ---------------------------------------------------------------------------
# 얼굴 인식 (팀 코드 face_test.py)
# ---------------------------------------------------------------------------
class FaceRecognizer:
    def __init__(self, backend="insightface", db_path="", threshold=-1.0, margin=0.05,
                 model="buffalo_l", det_size=640, cpu=False, model_dir=""):
        from .vendor import face_rec
        self.fr = face_rec
        if backend == "insightface":
            self.backend = face_rec.InsightFaceBackend(model, det_size, cpu)
        elif backend == "sface":
            self.backend = face_rec.SFaceBackend(model_dir or os.path.expanduser("~/.lockerbot/face_models"))
        else:
            raise ValueError(f"알 수 없는 face_backend: {backend}")
        db = face_rec.FaceDB(db_path)
        if not db.names:
            raise RuntimeError(f"얼굴 DB 가 비어 있습니다: {db_path} (face_test.py enroll 로 먼저 등록)")
        if threshold < 0:
            threshold = face_rec.DEFAULT_THRESHOLD[backend]
        self.matcher = face_rec.Matcher(db, threshold, margin)

    def recognize(self, frame: Frame) -> FaceHit | None:
        faces = self.backend.detect(frame.color)
        if not faces:
            return None
        f = self.fr.largest(faces)
        name, _best, best_s, _second = self.matcher.decide(self.matcher.scores(f["emb"]))
        return FaceHit(name=name, score=float(best_s), bbox=list(f["bbox"]))


class MockFaceRecognizer:
    """항상 같은 얼굴 DB 이름을 돌려줌 (통신 확인용)."""

    def __init__(self, name):
        self.name = name

    def recognize(self, frame: Frame) -> FaceHit | None:
        return FaceHit(self.name, 0.9, [0, 0, 10, 10]) if self.name else None
