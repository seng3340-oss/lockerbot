#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
 realsense_card_test.py : 학습한 카드 세그 모델(best.pt)을 RealSense로 실시간 테스트
==============================================================================

[먼 물체 = 배경]  (--max-distance, 기본 1.0 m)
  카드 마스크 안쪽 깊이 중앙값이 이 거리보다 멀면 "배경"으로 보고 검출에서 뺍니다.
  --mask-far 를 켜면 추론 전에 먼 픽셀을 회색으로 지워서 모델이 아예 못 보게 할 수도 있어요.
  화면에는 먼 영역이 어둡게 보여서 어디까지가 "배경"인지 바로 확인할 수 있습니다.

[가려져서 둘로 쪼개진 카드 합치기]  (--merge-gap, 기본 40 px)
  손 등에 가려 카드 하나가 마스크 두 개로 나오면, 같은 클래스이고
    - 두 박스 사이 틈이 --merge-gap 픽셀 이하이고
    - (깊이가 있으면) 두 조각의 깊이 차이가 --merge-depth(기본 3cm) 이하이고
    - 합친 크기가 실제 카드(86x54mm)보다 많이 크지 않으면 (--merge-max-scale, 기본 1.3배)
  하나의 카드로 합칩니다. 거리 필터와 연속 검출 확인보다 먼저 합쳐요. --merge-gap -1 = 끔.

[오검출 완화]
  --conf 기본 0.70, --confirm-frames 기본 3입니다.
  같은 클래스와 위치가 연속 검출된 경우에 표시합니다.
  추론은 --track-conf(기본 0.5)로 받고, 표시하려면 한 번이라도 --conf 이상이어야 해요.
  → 0.68 / 0.72 를 오가는 카드도 카운트가 끊기지 않습니다. 1프레임 누락(--max-miss)도 봐줍니다.
  오래 유지되는 고신뢰도 오검출은 학습 데이터 보완이 필요합니다.

[하는 일]
  1) RealSense(D435/D435i 등)에서 컬러 + "컬러에 정렬된" 깊이를 받아옵니다.
     RealSense가 없으면 자동으로 웹캠으로 바꿉니다 (이때는 깊이/3D 좌표 없음).
  2) best.pt 로 매 프레임 세그멘테이션 → 마스크, 박스, conf 를 그립니다.
  3) 마스크마다:
       - minAreaRect 로 카드 중심(픽셀)과 화면 안에서의 회전각(°)을 구합니다.
       - 마스크 안쪽 깊이의 중앙값으로 중심의 3D 좌표 (X, Y, Z) [m, 카메라 기준]를 구합니다.
       - 마스크 안 깊이 점들로 평면을 맞춰서 카드 기울기(법선)도 대략 구합니다.
     → 나중에 BADGE_GRASP 에서 쓸 값들이에요.
  4) s 키로 스크린샷 + 그 순간의 값(json)을 저장합니다.

[사용법]
  python realsense_card_test.py --weights runs/segment/card/weights/best.pt
  python realsense_card_test.py --weights best.pt --conf 0.5 --width 848 --height 480
  python realsense_card_test.py --weights best.pt --source webcam --cam-index 0
  python realsense_card_test.py --weights best.pt --source test.mp4      # 동영상/사진으로도 가능

[키]
  q / ESC : 종료
  s       : 스크린샷 저장 (원본, 결과 그림, 값 json)
  d       : 깊이 화면 옆에 같이 보기 켜기/끄기
  m       : 마스크 칠하기 켜기/끄기
  p       : 일시정지 / 다시 재생

[좌표계] RealSense 컬러 카메라 기준 (오른손 좌표계)
  X: 화면 오른쪽 +,  Y: 화면 아래쪽 +,  Z: 카메라 앞쪽(멀어지는 방향) +   단위: m
[회전각] 카드 "긴 변"이 화면 가로축과 이루는 각도, -90° ~ +90°.
  0° = 카드 긴 변이 가로로 누움, +값 = 시계 방향으로 돌아감 (화면 기준, y가 아래라서)
==============================================================================
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, asdict, field
from pathlib import Path

import cv2
import numpy as np


# =============================================================================
# 1. 카메라 내부 파라미터 + 픽셀→3D 변환
# =============================================================================
@dataclass
class Intrinsics:
    """핀홀 카메라 내부 파라미터 (픽셀 단위). RealSense 에서 받아온 값을 그대로 넣습니다."""
    fx: float
    fy: float
    ppx: float
    ppy: float
    # RealSense 컬러 카메라는 왜곡 계수가 거의 0 이라 여기서는 왜곡 보정은 생략합니다.


def deproject(intr: Intrinsics, u: float, v: float, z_m: float) -> tuple[float, float, float]:
    """
    픽셀 (u, v) + 깊이 z[m] → 카메라 좌표 (X, Y, Z)[m].
    rs.rs2_deproject_pixel_to_point 와 같은 식입니다 (왜곡 없을 때).
    """
    x = (u - intr.ppx) / intr.fx * z_m
    y = (v - intr.ppy) / intr.fy * z_m
    return float(x), float(y), float(z_m)


# =============================================================================
# 2. 마스크 하나 분석 (중심, 회전각, 3D 좌표, 기울기)
# =============================================================================
@dataclass
class CardInfo:
    conf: float
    box_xyxy: list                       # [x1, y1, x2, y2] 픽셀
    center_px: list                      # [u, v] minAreaRect 중심
    angle_deg: float                     # 화면 안 회전각 (-90 ~ 90)
    size_px: list                        # [긴 변, 짧은 변] 픽셀
    rect_pts: list                       # minAreaRect 네 꼭짓점 (그리기용)
    area_px: int
    depth_m: float | None = None         # 중심 깊이 (마스크 안 깊이 중앙값)
    xyz_m: list | None = None            # 카메라 기준 3D 중심
    size_m: list | None = None           # [긴 변, 짧은 변] 실제 크기 추정 (m)
    normal: list | None = None           # 카드 평면 법선 (카메라 쪽을 향하게)
    tilt_deg: float | None = None        # 카메라 광축 대비 기울기 (0° = 카메라를 정면으로 봄)
    valid_depth_ratio: float | None = None  # 마스크 안에서 깊이가 잡힌 비율 (낮으면 믿지 마세요)
    extra: dict = field(default_factory=dict)


def rect_long_side_angle(rect) -> tuple[float, float, float]:
    """
    cv2.minAreaRect 결과 ((cx,cy),(w,h),angle) 는 OpenCV 버전마다 각도 기준이 달라서 헷갈려요.
    그래서 꼭짓점으로 "긴 변 방향"을 직접 계산합니다.
    반환: (각도[-90,90), 긴 변 길이, 짧은 변 길이)
    """
    pts = cv2.boxPoints(rect)            # 4 x 2, 순서대로 이어진 꼭짓점
    e1 = pts[1] - pts[0]
    e2 = pts[2] - pts[1]
    l1, l2 = float(np.hypot(*e1)), float(np.hypot(*e2))
    long_edge = e1 if l1 >= l2 else e2
    ang = math.degrees(math.atan2(float(long_edge[1]), float(long_edge[0])))
    # 선분 방향은 180° 주기 → [-90, 90) 로 맞춤
    while ang >= 90.0:
        ang -= 180.0
    while ang < -90.0:
        ang += 180.0
    return ang, max(l1, l2), min(l1, l2)


def fit_plane(points: np.ndarray):
    """
    3D 점들 (N x 3) 에 평면을 맞춥니다 (SVD). 반환: (중심점, 단위 법선) 또는 None.
    법선은 카메라 쪽(-Z)을 향하게 뒤집어 둡니다.
    """
    if points.shape[0] < 30:
        return None
    c = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - c, full_matrices=False)
    n = vt[2]
    if n[2] > 0:
        n = -n
    return c, n / (np.linalg.norm(n) + 1e-12)


def analyze_mask(mask: np.ndarray, conf: float, box_xyxy, depth_m: np.ndarray | None,
                 intr: Intrinsics | None, depth_min=0.1, depth_max=3.0) -> CardInfo | None:
    """
    mask    : HxW bool/uint8 (컬러 영상과 같은 크기)
    depth_m : HxW float32 [m] (컬러에 정렬된 깊이). 0 = 측정 실패. 웹캠이면 None.
    """
    m8 = (mask > 0).astype(np.uint8)
    cnts, _ = cv2.findContours(m8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    # 조각이 여러 개(합쳐진 카드)여도 전부 쓰도록, 모든 윤곽점의 볼록 껍질로 사각형을 구합니다.
    # (조각이 하나면 예전처럼 그 윤곽 하나의 minAreaRect 와 같아요)
    area = int(sum(cv2.contourArea(c) for c in cnts))
    if area < 50:
        return None
    hull = cv2.convexHull(np.vstack(cnts))

    rect = cv2.minAreaRect(hull)
    ang, long_px, short_px = rect_long_side_angle(rect)
    (cu, cv_), _, _ = rect
    info = CardInfo(
        conf=float(conf),
        box_xyxy=[float(x) for x in box_xyxy],
        center_px=[float(cu), float(cv_)],
        angle_deg=float(ang),
        size_px=[long_px, short_px],
        rect_pts=cv2.boxPoints(rect).tolist(),
        area_px=area,
    )

    if depth_m is None or intr is None:
        return info

    # --- 깊이: 테두리는 배경 깊이가 섞이기 쉬워서 마스크를 살짝 깎고(erode) 안쪽만 씁니다 ---
    k = max(3, int(round(short_px * 0.1)) | 1)       # 카드 짧은 변의 10% 정도
    inner = cv2.erode(m8, np.ones((k, k), np.uint8))
    if inner.sum() < 30:
        inner = m8
    vs, us = np.nonzero(inner)
    zs = depth_m[vs, us]
    ok = (zs > depth_min) & (zs < depth_max)
    info.valid_depth_ratio = float(ok.mean()) if ok.size else 0.0
    if ok.sum() < 20:
        return info                                   # 깊이가 거의 안 잡힘 (반사, 너무 가까움 등)

    us, vs, zs = us[ok], vs[ok], zs[ok]
    z_med = float(np.median(zs))
    # 중앙값에서 너무 먼 점(튀는 값)은 버립니다 (±3cm)
    keep = np.abs(zs - z_med) < 0.03
    if keep.sum() >= 20:
        us, vs, zs = us[keep], vs[keep], zs[keep]
        z_med = float(np.median(zs))

    info.depth_m = z_med
    info.xyz_m = list(deproject(intr, cu, cv_, z_med))
    # 실제 크기 추정 (카드를 거의 정면으로 볼 때 맞음): 픽셀 길이 * Z / f
    f = 0.5 * (intr.fx + intr.fy)
    info.size_m = [long_px * z_med / f, short_px * z_med / f]

    # --- 평면 맞추기: 점이 많으면 최대 3000개만 뽑아서 ---
    if us.size > 3000:
        idx = np.random.default_rng(0).choice(us.size, 3000, replace=False)
        us, vs, zs = us[idx], vs[idx], zs[idx]
    X = (us - intr.ppx) / intr.fx * zs
    Y = (vs - intr.ppy) / intr.fy * zs
    pl = fit_plane(np.stack([X, Y, zs], axis=1).astype(np.float64))
    if pl is not None:
        plane_center, n = pl
        # 카드 끝점도 같은 깊이 평면 위에서 복원할 수 있도록 보존합니다 (단위 m).
        info.extra["plane_center_m"] = [float(v) for v in plane_center]
        info.normal = [float(v) for v in n]
        info.tilt_deg = float(math.degrees(math.acos(min(1.0, abs(n[2])))))
    return info


# =============================================================================
# 3. 카메라 (RealSense / 웹캠 / 파일)
# =============================================================================
class RealSenseSource:
    """컬러(bgr8) + 컬러에 정렬된 깊이. read() → (color_bgr, depth_m 또는 None)"""
    name = "RealSense"

    def __init__(self, width=1280, height=720, fps=30, serial=None, hole_fill=2):
        import pyrealsense2 as rs                     # 없으면 ImportError → 웹캠으로 넘어감
        self.rs = rs
        ctx = rs.context()
        if len(ctx.query_devices()) == 0:
            raise RuntimeError("RealSense 장치가 연결되어 있지 않아요")
        self.pipe = rs.pipeline()
        cfg = rs.config()
        if serial:
            cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        prof = self.pipe.start(cfg)
        dev = prof.get_device()
        self.depth_scale = dev.first_depth_sensor().get_depth_scale()   # z16 값 * scale = m
        self.align = rs.align(rs.stream.color)        # 깊이를 컬러 화면 픽셀에 맞춤
        # 깊이 구멍 메우기: 2 = "주변에서 가장 가까운 값"으로 채움.
        # (1 = 가장 먼 값은 카드 반사 구멍을 배경 깊이로 채워서 Z가 뒤로 밀리고,
        #  먼 물체 필터에서 카드가 배경으로 잘못 빠질 수 있어요)
        self.hole_fill = rs.hole_filling_filter(hole_fill) if hole_fill is not None else None
        ci = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = Intrinsics(ci.fx, ci.fy, ci.ppx, ci.ppy)
        print(f"[RealSense] {dev.get_info(rs.camera_info.name)} "
              f"S/N {dev.get_info(rs.camera_info.serial_number)}  {width}x{height}@{fps}")
        print(f"[RealSense] fx={ci.fx:.1f} fy={ci.fy:.1f} ppx={ci.ppx:.1f} ppy={ci.ppy:.1f}")
        for _ in range(30):                           # 자동노출 안정화
            self.pipe.wait_for_frames()

    def read(self):
        fs = self.align.process(self.pipe.wait_for_frames())
        c, d = fs.get_color_frame(), fs.get_depth_frame()
        if not c:
            return None, None
        color = np.asanyarray(c.get_data()).copy()
        depth = None
        if d:
            if self.hole_fill is not None:
                d = self.hole_fill.process(d)
            depth = np.asanyarray(d.get_data()).astype(np.float32) * self.depth_scale
        return color, depth

    def release(self):
        self.pipe.stop()


class OpenCVSource:
    """웹캠 번호 또는 동영상/사진 파일. 깊이 없음."""

    def __init__(self, src, width=1280, height=720):
        self.image = None
        if isinstance(src, str) and Path(src).suffix.lower() in (".jpg", ".jpeg", ".png", ".bmp"):
            self.image = cv2.imread(src)
            if self.image is None:
                raise RuntimeError(f"사진을 못 읽었어요: {src}")
            self.name = f"사진 {Path(src).name}"
            return
        self.cap = cv2.VideoCapture(src)
        if isinstance(src, int):
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.name = f"웹캠 {src}"
        else:
            self.name = f"파일 {Path(str(src)).name}"
        if not self.cap.isOpened():
            raise RuntimeError(f"카메라/파일을 못 열었어요: {src}")
    intr = None

    def read(self):
        if self.image is not None:
            return self.image.copy(), None
        ok, frame = self.cap.read()
        return (frame if ok else None), None

    def release(self):
        if self.image is None:
            self.cap.release()


def open_source(args):
    """--source auto 면 RealSense 먼저 시도하고, 안 되면 웹캠으로."""
    s = args.source
    if s in ("auto", "realsense"):
        try:
            return RealSenseSource(args.width, args.height, args.fps, args.serial,
                                   None if args.hole_fill < 0 else args.hole_fill)
        except Exception as e:
            if s == "realsense":
                sys.exit(f"[오류] RealSense를 열지 못했어요: {e}\n"
                         "  - USB 3 포트(파란색)에 꽂았는지, realsense-viewer 에서 보이는지 확인하세요.\n"
                         "  - pip install pyrealsense2 가 됐는지 확인하세요.")
            print(f"[알림] RealSense 사용 불가 ({e}) → 웹캠 {args.cam_index} 으로 바꿉니다 (깊이 없음)")
            return OpenCVSource(args.cam_index, args.width, args.height)
    if s == "webcam":
        return OpenCVSource(args.cam_index, args.width, args.height)
    return OpenCVSource(s)                            # 파일 경로


# =============================================================================
# 4. 모델 추론 → CardInfo 목록
# =============================================================================
def far_mask(depth, max_distance):
    """깊이가 잡혔고(>0) max_distance 보다 먼 픽셀 = True. 구멍(0)은 '모름'이라 False."""
    if depth is None or max_distance is None or max_distance <= 0:
        return None
    return depth > max_distance


def blank_far(frame, far, fill=114):
    """먼 픽셀을 회색(YOLO 레터박스 색 114)으로 칠한 사본. 모델이 배경을 아예 못 보게 할 때."""
    out = frame.copy()
    out[far] = fill
    return out


def is_far(card: CardInfo, args) -> bool:
    """
    카드가 '배경(먼 물체)'인지 판단.
      - 깊이 중앙값이 --max-distance 보다 멀면 → 배경
      - 깊이를 못 잰 카드는 --drop-no-depth 일 때만 버림 (기본은 남겨 두고 'depth X' 표시)
    """
    if args.max_distance is None or args.max_distance <= 0:
        return False
    if card.depth_m is None:
        return args.drop_no_depth
    return card.depth_m > args.max_distance


CARD_SIZE_M = (0.086, 0.054)      # 실제 카드 크기 (긴 변, 짧은 변)


def box_gap(a, b) -> float:
    """두 박스 [x1,y1,x2,y2] 사이 빈틈(픽셀). 겹치거나 맞닿으면 0."""
    dx = max(0.0, max(a[0], b[0]) - min(a[2], b[2]))
    dy = max(0.0, max(a[1], b[1]) - min(a[3], b[3]))
    return math.hypot(dx, dy)


def mask_median_depth(mask, depth, depth_min, depth_max):
    """마스크 안 유효 깊이의 중앙값 (m). 못 재면 None."""
    if depth is None:
        return None
    z = depth[mask > 0]
    z = z[(z > depth_min) & (z < depth_max)]
    return float(np.median(z)) if z.size >= 20 else None


def merged_size_ok(mask, z, intr, max_scale):
    """
    합친 마스크가 진짜 카드 크기 근처인지 확인 (서로 다른 카드 두 장을 합치지 않도록).
    깊이/내부 파라미터가 없으면 크기를 알 수 없어서 통과시킵니다 (틈 조건만 사용).
    """
    if z is None or intr is None:
        return True
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    _, long_px, short_px = rect_long_side_angle(cv2.minAreaRect(cv2.convexHull(np.vstack(cnts))))
    f = 0.5 * (intr.fx + intr.fy)
    long_m, short_m = long_px * z / f, short_px * z / f
    return long_m <= CARD_SIZE_M[0] * max_scale and short_m <= CARD_SIZE_M[1] * max_scale


def merge_split_detections(dets, depth, intr, args):
    """
    dets: [{"mask","conf","box","cls","polys","z"}...]
    같은 클래스 + 가까운 박스 + 비슷한 깊이 + 합쳐도 카드 크기 → 하나로 합칩니다.
    합칠 게 없어질 때까지 반복 (3조각으로 쪼개진 경우도 처리).
    """
    if args.merge_gap < 0:
        return dets
    merged = True
    while merged:
        merged = False
        for i in range(len(dets)):
            for j in range(i + 1, len(dets)):
                a, b = dets[i], dets[j]
                if a["cls"] != b["cls"] or box_gap(a["box"], b["box"]) > args.merge_gap:
                    continue
                if a["z"] is not None and b["z"] is not None and abs(a["z"] - b["z"]) > args.merge_depth:
                    continue                          # 깊이가 다르면 다른 물체 (앞뒤로 겹친 카드 등)
                m = np.maximum(a["mask"], b["mask"])
                z = mask_median_depth(m, depth, args.depth_min, args.depth_max)
                if not merged_size_ok(m, z, intr, args.merge_max_scale):
                    continue                          # 합치면 카드보다 너무 큼 → 카드 두 장
                dets[i] = {
                    "mask": m,
                    "conf": max(a["conf"], b["conf"]),
                    "box": [min(a["box"][0], b["box"][0]), min(a["box"][1], b["box"][1]),
                            max(a["box"][2], b["box"][2]), max(a["box"][3], b["box"][3])],
                    "cls": a["cls"],
                    "polys": a["polys"] + b["polys"],
                    "z": z,
                }
                del dets[j]
                merged = True
                break
            if merged:
                break
    return dets


def run_model(model, frame, args, depth, intr):
    """
    YOLO 세그 추론. 마스크는 masks.xy (원본 크기 폴리곤)로 다시 칠해서 씁니다.
    → imgsz / 레터박스와 상관없이 항상 원본 프레임 크기와 맞아요.
    반환: (가까운 후보들, 먼 거리라서 뺀 후보 수, res)
    """
    infer_img = frame
    if args.mask_far and depth is not None:
        far = far_mask(depth, args.max_distance)
        if far is not None:
            infer_img = blank_far(frame, far)
    res = model.predict(infer_img, conf=min(args.track_conf, args.conf), iou=args.iou, imgsz=args.imgsz,
                        device=args.device, max_det=args.max_det, verbose=False)[0]
    cards = []
    n_far = 0
    if res.boxes is None or len(res.boxes) == 0 or res.masks is None:
        return cards, n_far, res
    h, w = frame.shape[:2]
    confs = res.boxes.conf.cpu().numpy()
    boxes = res.boxes.xyxy.cpu().numpy()
    cls_ids = res.boxes.cls.cpu().numpy().astype(int) if hasattr(res.boxes, "cls") else [0] * len(confs)
    names = getattr(model, "names", None) or {0: "soeun_card"}
    # 1) 검출마다 마스크 만들기
    dets = []
    for poly, conf, box, ci in zip(res.masks.xy, confs, boxes, cls_ids):
        if poly is None or len(poly) < 3:
            continue
        mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(mask, [np.round(poly).astype(np.int32)], 1)
        dets.append({"mask": mask, "conf": float(conf), "box": [float(x) for x in box], "cls": int(ci),
                     "polys": [poly], "z": mask_median_depth(mask, depth, args.depth_min, args.depth_max)})
    # 2) 가려져서 쪼개진 같은 카드 합치기 (거리 필터 / 연속 확인보다 먼저)
    dets = merge_split_detections(dets, depth, intr, args)
    # 3) 분석 + 거리 필터
    for d in dets:
        ci = d["cls"]
        info = analyze_mask(d["mask"], d["conf"], d["box"], depth, intr, args.depth_min, args.depth_max)
        if info is not None:
            info.extra["polys"] = d["polys"]
            info.extra["merged_from"] = len(d["polys"])
            info.extra["name"] = names.get(int(ci), str(ci)) if isinstance(names, dict) else str(ci)
            if is_far(info, args):
                n_far += 1                            # 멀리 있는 물체 → 배경 취급, 후보에서 뺌
                continue
            cards.append(info)
    cards.sort(key=lambda c: -c.conf)                 # conf 높은 순 (#0 이 잡을 후보)
    return cards, n_far, res


class DetectionConfirmation:
    """
    같은 클래스와 겹치는 박스가 연속 검출된 경우에 화면에 표시합니다.
      - required_frames 번 연속(누락 max_miss 프레임까지 허용) 잡혀야 하고,
      - 그동안 conf 가 한 번이라도 show_conf 이상이어야 표시합니다.
    """

    def __init__(self, required_frames: int, match_iou: float, show_conf: float, max_miss: int = 1):
        self.required_frames = required_frames
        self.match_iou = match_iou
        self.show_conf = show_conf
        self.max_miss = max_miss
        self.tracks = []          # dict(card, hits, misses, peak)

    @staticmethod
    def box_iou(first, second):
        x1 = max(first[0], second[0])
        y1 = max(first[1], second[1])
        x2 = min(first[2], second[2])
        y2 = min(first[3], second[3])
        intersection = max(0, x2 - x1) * max(0, y2 - y1)
        first_area = max(0, first[2] - first[0]) * max(0, first[3] - first[1])
        second_area = max(0, second[2] - second[0]) * max(0, second[3] - second[1])
        union = first_area + second_area - intersection
        return intersection / union if union > 0 else 0.0

    def update(self, candidates):
        new_tracks = []
        confirmed = []
        used = set()
        # 이전 트랙 하나는 현재 후보 하나에만 연결합니다 (conf 높은 후보부터).
        for cand in sorted(candidates, key=lambda c: -c.conf):
            name = cand.extra["name"]
            best_i, best_iou = None, self.match_iou
            for i, tr in enumerate(self.tracks):
                if i in used or tr["card"].extra["name"] != name:
                    continue
                ov = self.box_iou(cand.box_xyxy, tr["card"].box_xyxy)
                if ov >= best_iou:
                    best_i, best_iou = i, ov
            if best_i is None:
                tr = {"card": cand, "hits": 1, "misses": 0, "peak": cand.conf}
            else:
                used.add(best_i)
                old = self.tracks[best_i]
                tr = {"card": cand, "hits": min(self.required_frames, old["hits"] + 1),
                      "misses": 0, "peak": max(old["peak"], cand.conf)}
            new_tracks.append(tr)
            cand.extra["confirmation_frames"] = tr["hits"]
            cand.extra["peak_conf"] = tr["peak"]
            if tr["hits"] >= self.required_frames and tr["peak"] >= self.show_conf:
                confirmed.append(cand)
        # 이번 프레임에 못 찾은 트랙은 max_miss 프레임까지 기억 (화면엔 안 그림)
        for i, tr in enumerate(self.tracks):
            if i not in used and tr["misses"] < self.max_miss:
                new_tracks.append({**tr, "misses": tr["misses"] + 1})
        self.tracks = new_tracks
        return confirmed


# =============================================================================
# 5. 그리기
# =============================================================================
COLORS = [(0, 200, 255), (255, 120, 0), (0, 255, 120), (255, 0, 200), (120, 120, 255)]


def put_text(img, text, org, scale=0.55, color=(255, 255, 255)):
    """검은 테두리 있는 글씨 (배경이 밝아도 잘 보이게)"""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw(frame, cards, show_mask=True, intr=None, far=None):
    out = frame.copy()
    if far is not None:
        out[far] = (out[far] * 0.3).astype(np.uint8)          # 배경(먼 영역)은 어둡게
    if show_mask and cards:
        overlay = out.copy()
        for i, c in enumerate(cards):
            cv2.fillPoly(overlay, [np.round(p).astype(np.int32) for p in c.extra["polys"]], COLORS[i % len(COLORS)])
        out = cv2.addWeighted(overlay, 0.4, out, 0.6, 0)

    for i, c in enumerate(cards):
        col = COLORS[i % len(COLORS)]
        x1, y1, x2, y2 = map(int, c.box_xyxy)
        cv2.rectangle(out, (x1, y1), (x2, y2), col, 1)
        cv2.polylines(out, [np.int32(c.rect_pts)], True, col, 2)          # minAreaRect
        cu, cv_ = c.center_px
        cv2.circle(out, (int(cu), int(cv_)), 5, (0, 0, 255), -1)
        # 긴 변 방향 화살표
        L = 0.5 * c.size_px[0]
        a = math.radians(c.angle_deg)
        tip = (int(cu + L * math.cos(a)), int(cv_ + L * math.sin(a)))
        cv2.arrowedLine(out, (int(cu), int(cv_)), tip, (0, 0, 255), 2, tipLength=0.15)
        # 법선 방향을 화면에 투영해서 그림 (기울기 확인용)
        # if c.normal is not None and c.xyz_m is not None and intr is not None:
        #     X, Y, Z = c.xyz_m
        #     n = np.array(c.normal) * 0.05                                  # 5cm 길이
        #     P = np.array([X, Y, Z]) + n
        #     if P[2] > 0.01:
        #         pu = intr.fx * P[0] / P[2] + intr.ppx
        #         pv = intr.fy * P[1] / P[2] + intr.ppy
        #         cv2.arrowedLine(out, (int(cu), int(cv_)), (int(pu), int(pv)), (255, 255, 0), 2, tipLength=0.2)

        # lines = [f"#{i} {c.extra.get('name', 'card')} {c.conf:.2f}  rot {c.angle_deg:+.1f}deg"]
        # bounding box 텍스트
        # if c.xyz_m is not None:
        #     X, Y, Z = c.xyz_m
        #     lines.append(f"XYZ {X*100:+.1f} {Y*100:+.1f} {Z*100:.1f} cm")
        #     extra = f"size {c.size_m[0]*100:.1f}x{c.size_m[1]*100:.1f}cm"
        #     if c.tilt_deg is not None:
        #         extra += f"  tilt {c.tilt_deg:.0f}deg"
        #     lines.append(extra)
        # elif c.valid_depth_ratio is not None:
        #     lines.append(f"depth X (valid {c.valid_depth_ratio*100:.0f}%)")
        # ty = max(20, y1 - 8 - 20 * (len(lines) - 1))
        # for j, t in enumerate(lines):
        #     put_text(out, t, (x1, ty + 20 * j), color=col)
    return out


def depth_colormap(depth, dmax=1.5):
    if depth is None:
        return None
    d = np.clip(depth / dmax, 0, 1)
    vis = cv2.applyColorMap((d * 255).astype(np.uint8), cv2.COLORMAP_JET)
    vis[depth <= 0] = 0
    return vis


def card_to_json(c: CardInfo):
    d = asdict(c)
    d.pop("extra", None)
    d["name"] = c.extra.get("name", "unknown")
    d["confirmation_frames"] = c.extra.get("confirmation_frames", 1)
    d["peak_conf"] = c.extra.get("peak_conf", c.conf)
    d["merged_from"] = c.extra.get("merged_from", 1)
    return d


# =============================================================================
# 6. 메인 루프
# =============================================================================
def parse_args(argv=None):
    p = argparse.ArgumentParser(description="best.pt 카드 세그 모델 RealSense 실시간 테스트")
    p.add_argument("--weights", default="runs/segment/card/weights/best.pt", help="학습한 모델 (.pt)")
    # 0.70은 현장 사진을 보며 조정할 시작값입니다.
    p.add_argument("--conf", type=float, default=0.70, help="표시하려면 한 번은 넘어야 하는 신뢰도 (0~1)")
    p.add_argument("--track-conf", type=float, default=0.50,
                   help="추론에서 받는 최소 신뢰도. 연속 카운트는 이 값 기준이라 --conf 근처에서 깜빡여도 안 끊겨요")
    p.add_argument("--confirm-frames", type=int, default=3,
                   help="화면 표시까지 필요한 같은 물체의 연속 검출 횟수 (1이면 즉시 표시)")
    p.add_argument("--max-miss", type=int, default=1, help="연속 검출 중 봐줄 누락 프레임 수")
    p.add_argument("--match-iou", type=float, default=0.4,
                   help="같은 클래스 박스를 연결할 최소 IoU (0 초과~1)")
    p.add_argument("--merge-gap", type=float, default=40,
                   help="같은 클래스 두 박스 사이 틈이 이 픽셀 이하면 한 카드로 합침. -1 = 끔")
    p.add_argument("--merge-depth", type=float, default=0.03,
                   help="합칠 때 허용하는 두 조각의 깊이 차이 (m)")
    p.add_argument("--merge-max-scale", type=float, default=1.3,
                   help="합친 크기가 실제 카드(86x54mm)의 이 배수보다 크면 안 합침")
    p.add_argument("--max-distance", type=float, default=1.0,
                   help="이보다 먼 물체(m)는 배경으로 보고 검출 안 함. 0 = 끔")
    p.add_argument("--mask-far", action="store_true",
                   help="추론 전에 --max-distance 보다 먼 픽셀을 회색으로 지움 (모델이 배경을 아예 못 봄)")
    p.add_argument("--drop-no-depth", action="store_true",
                   help="깊이를 못 잰 검출도 버림 (기본: 남겨 두고 'depth X' 표시)")
    p.add_argument("--hole-fill", type=int, default=2, choices=[-1, 0, 1, 2],
                   help="RealSense 깊이 구멍 메우기: 2=가까운 값(기본), 1=먼 값, 0=왼쪽 값, -1=끔")
    p.add_argument("--iou", type=float, default=0.5, help="NMS IoU")
    p.add_argument("--imgsz", type=int, default=640, help="추론 크기 (학습 때와 같게, 기본 640)")
    p.add_argument("--max-det", type=int, default=10)
    p.add_argument("--device", default=None, help="0 = GPU, cpu = CPU, 비우면 자동")
    p.add_argument("--source", default="auto",
                   help="auto(RealSense→웹캠) | realsense | webcam | 동영상/사진 경로")
    p.add_argument("--cam-index", type=int, default=0, help="웹캠 번호")
    p.add_argument("--serial", default=None, help="RealSense 여러 대일 때 시리얼 번호")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--depth-min", type=float, default=0.1, help="이보다 가까운 깊이는 버림 (m)")
    p.add_argument("--depth-max", type=float, default=3.0, help="이보다 먼 깊이는 버림 (m)")
    p.add_argument("--save-dir", default="screenshots", help="s 키 저장 폴더")
    p.add_argument("--print-every", type=float, default=1.0, help="터미널에 값 출력 간격(초), 0 = 끔")
    p.add_argument("--no-show", action="store_true", help="창 없이 실행 (원격/테스트용)")
    p.add_argument("--max-frames", type=int, default=0, help="이 프레임 수 후 종료 (0 = 무한)")
    args = p.parse_args(argv)
    if not 0 <= args.conf <= 1 or not 0 <= args.track_conf <= 1 or not 0 < args.match_iou <= 1:
        p.error("--conf, --track-conf는 0~1이고 --match-iou는 0 초과~1이어야 합니다.")
    if args.confirm_frames < 1 or args.max_miss < 0:
        p.error("--confirm-frames는 1 이상, --max-miss는 0 이상이어야 합니다.")
    if args.max_distance > 0 and args.max_distance <= args.depth_min:
        p.error("--max-distance는 --depth-min 보다 커야 합니다.")
    return args


def main(argv=None):
    args = parse_args(argv)
    wpath = Path(args.weights)
    if not wpath.exists():
        sys.exit(f"[오류] 모델 파일이 없어요: {wpath}\n  --weights 로 best.pt 경로를 알려 주세요.")

    from ultralytics import YOLO
    model = YOLO(str(wpath))
    print(f"[모델] {wpath}  클래스: {model.names}")

    src = open_source(args)
    # 사진 파일은 한 장의 결과를 즉시 표시합니다.
    is_image = isinstance(src, OpenCVSource) and src.image is not None
    required_frames = 1 if is_image else args.confirm_frames
    confirmation = DetectionConfirmation(required_frames, args.match_iou, args.conf, args.max_miss)
    intr = getattr(src, "intr", None)
    print(f"[카메라] {src.name}  (깊이 {'있음' if intr is not None else '없음 → 3D 좌표 표시 안 함'})")
    print("[키] q/ESC 종료 · s 저장 · d 깊이화면 · m 마스크 · p 일시정지")
    dist_txt = (f"{args.max_distance:.2f} m 이내만 ({'먼 픽셀 지우고 추론' if args.mask_far else '검출 후 거리로 거름'})"
                if args.max_distance > 0 and intr is not None else "거리 필터 없음 (깊이 없음 또는 0)")
    print(f"[검출 조건] conf >= {args.conf:.2f} (추적 {min(args.track_conf, args.conf):.2f}) | "
          f"연속 {required_frames}프레임 | {dist_txt}")

    save_dir = Path(args.save_dir)
    show_depth, show_mask, paused = False, True, False
    t_prev, fps_ema, t_print, n = time.time(), 0.0, 0.0, 0
    frame = depth = vis = None
    cards = []
    n_far = 0
    try:
        while True:
            if not paused or frame is None:
                frame, depth = src.read()
                if frame is None:
                    print("[알림] 더 이상 프레임이 없어요. 종료합니다.")
                    break
                candidates, n_far, _ = run_model(model, frame, args, depth, intr)
                cards = confirmation.update(candidates)
                n += 1

                now = time.time()
                dt = now - t_prev
                t_prev = now
                fps_ema = (1 / dt) if fps_ema == 0 else 0.9 * fps_ema + 0.1 * (1 / max(dt, 1e-6))

                far = far_mask(depth, args.max_distance)
                vis = draw(frame, cards, show_mask, intr, far)
                hud = f"{src.name}  {fps_ema:.1f} FPS  cards {len(cards)}"
                if far is not None:
                    hud += f"  | >{args.max_distance:.2f}m = background (skipped {n_far})"
                put_text(vis, hud, (10, 25), 0.65, (0, 255, 0))
                if show_depth and depth is not None:
                    dv = depth_colormap(depth)
                    vis = np.hstack([vis, cv2.resize(dv, (vis.shape[1], vis.shape[0]))])

                if args.print_every > 0 and now - t_print >= args.print_every:
                    t_print = now
                    for i, c in enumerate(cards):
                        mf = c.extra.get("merged_from", 1)
                        s = f"  #{i} {c.extra.get('name', 'unknown')}{f' (merged {mf})' if mf > 1 else ''} conf {c.conf:.2f} rot {c.angle_deg:+6.1f}° center_px ({c.center_px[0]:.0f},{c.center_px[1]:.0f})"
                        if c.xyz_m is not None:
                            s += f"  XYZ[m] ({c.xyz_m[0]:+.3f}, {c.xyz_m[1]:+.3f}, {c.xyz_m[2]:.3f})"
                            if c.tilt_deg is not None:
                                s += f" tilt {c.tilt_deg:.0f}°"
                        print(s)

            key = -1
            if not args.no_show:
                cv2.imshow("soeun_card RealSense test", vis)
                key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("d"):
                show_depth = not show_depth
            elif key == ord("m"):
                show_mask = not show_mask
            elif key == ord("p"):
                paused = not paused
            elif key == ord("s"):
                save_dir.mkdir(parents=True, exist_ok=True)
                # 밀리초까지 붙여서 같은 초에 두 번 눌러도 안 덮어씀
                stamp = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}"
                cv2.imwrite(str(save_dir / f"{stamp}_raw.jpg"), frame)
                cv2.imwrite(str(save_dir / f"{stamp}_vis.jpg"), vis)
                if depth is not None:
                    np.save(save_dir / f"{stamp}_depth_m.npy", depth.astype(np.float32))
                with open(save_dir / f"{stamp}.json", "w", encoding="utf-8") as f:
                    json.dump({"intrinsics": asdict(intr) if intr else None,
                               "max_distance_m": args.max_distance,
                               "skipped_far": n_far,
                               "cards": [card_to_json(c) for c in cards]}, f, ensure_ascii=False, indent=2)
                print(f"[저장] {save_dir}/{stamp}_*  (카드 {len(cards)}개)")

            if args.max_frames and n >= args.max_frames:
                break
    finally:
        src.release()
        if not args.no_show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
