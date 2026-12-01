#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
 realsense_card_test.py : 학습한 카드 세그 모델(best.pt)을 RealSense로 실시간 테스트
==============================================================================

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
  python realsense_card_test.py --weights best.pt --no-ocr               # OCR 끄고 YOLO 클래스만

[카드 주인 분류 = OCR]  (card_ocr.py, pip install easyocr)
  YOLO 는 카드 위치(마스크)만 쓰고, 누구 카드인지는 카드에 적힌 이름을 OCR 로 읽어 정합니다.
  같은 카드를 여러 프레임 읽어서 투표 → 화면에 "OCR:이름 (표수/횟수)" 로 표시.
  이름 목록은 card_names.json 에서 바꿉니다.

[키]
  q / ESC : 종료
  s       : 스크린샷 저장 (원본, 결과 그림, 값 json)
  d       : 깊이 화면 옆에 같이 보기 켜기/끄기
  m       : 마스크 칠하기 켜기/끄기
  o       : OCR 에 들어가는 펴진 카드 이미지 창 켜기/끄기 (#0 카드)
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
    cnt = max(cnts, key=cv2.contourArea)             # 조각이 여러 개면 제일 큰 것만
    area = int(cv2.contourArea(cnt))
    if area < 50:
        return None

    rect = cv2.minAreaRect(cnt)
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
        _, n = pl
        info.normal = [float(v) for v in n]
        info.tilt_deg = float(math.degrees(math.acos(min(1.0, abs(n[2])))))
    return info


# =============================================================================
# 3. 카메라 (RealSense / 웹캠 / 파일)
# =============================================================================
class RealSenseSource:
    """컬러(bgr8) + 컬러에 정렬된 깊이. read() → (color_bgr, depth_m 또는 None)"""
    name = "RealSense"

    def __init__(self, width=1280, height=720, fps=30, serial=None):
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
        # 깊이 구멍을 조금 메워 주는 필터 (카드처럼 반짝이는 면에서 도움 됨)
        self.hole_fill = rs.hole_filling_filter(1)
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
            return RealSenseSource(args.width, args.height, args.fps, args.serial)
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
def run_model(model, frame, args, depth, intr):
    """
    YOLO 세그 추론. 마스크는 masks.xy (원본 크기 폴리곤)로 다시 칠해서 씁니다.
    → imgsz / 레터박스와 상관없이 항상 원본 프레임 크기와 맞아요.
    """
    res = model.predict(frame, conf=args.conf, iou=args.iou, imgsz=args.imgsz,
                        device=args.device, max_det=args.max_det, verbose=False)[0]
    cards = []
    if res.boxes is None or len(res.boxes) == 0 or res.masks is None:
        return cards, res
    h, w = frame.shape[:2]
    confs = res.boxes.conf.cpu().numpy()
    boxes = res.boxes.xyxy.cpu().numpy()
    cls_ids = res.boxes.cls.cpu().numpy().astype(int) if hasattr(res.boxes, "cls") else [0] * len(confs)
    names = getattr(model, "names", None) or {0: "soeun_card"}
    for poly, conf, box, ci in zip(res.masks.xy, confs, boxes, cls_ids):
        if poly is None or len(poly) < 3:
            continue
        mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(mask, [np.round(poly).astype(np.int32)], 1)
        info = analyze_mask(mask, conf, box, depth, intr, args.depth_min, args.depth_max)
        if info is not None:
            info.extra["poly"] = poly
            info.extra["name"] = names.get(int(ci), str(ci)) if isinstance(names, dict) else str(ci)
            cards.append(info)
    cards.sort(key=lambda c: -c.conf)                 # conf 높은 순 (#0 이 잡을 후보)
    return cards, res


# =============================================================================
# 5. 그리기
# =============================================================================
COLORS = [(0, 200, 255), (255, 120, 0), (0, 255, 120), (255, 0, 200), (120, 120, 255)]


def put_text(img, text, org, scale=0.55, color=(255, 255, 255)):
    """검은 테두리 있는 글씨 (배경이 밝아도 잘 보이게)"""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw(frame, cards, show_mask=True, intr=None):
    out = frame.copy()
    if show_mask and cards:
        overlay = out.copy()
        for i, c in enumerate(cards):
            cv2.fillPoly(overlay, [np.round(c.extra["poly"]).astype(np.int32)], COLORS[i % len(COLORS)])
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
        if c.normal is not None and c.xyz_m is not None and intr is not None:
            X, Y, Z = c.xyz_m
            n = np.array(c.normal) * 0.05                                  # 5cm 길이
            P = np.array([X, Y, Z]) + n
            if P[2] > 0.01:
                pu = intr.fx * P[0] / P[2] + intr.ppx
                pv = intr.fy * P[1] / P[2] + intr.ppy
                cv2.arrowedLine(out, (int(cu), int(cv_)), (int(pu), int(pv)), (255, 255, 0), 2, tipLength=0.2)

        name = c.extra.get("name", "card")
        if "ocr" in c.extra:                                               # OCR 켜져 있으면 OCR 결과 우선
            lbl, votes, total = c.extra["ocr"]
            name = f"OCR:{lbl} ({votes}/{total})" if lbl else f"OCR:? ({total}) yolo:{name}"
        lines = [f"#{i} {name} {c.conf:.2f}  rot {c.angle_deg:+.1f}deg"]
        if c.xyz_m is not None:
            X, Y, Z = c.xyz_m
            lines.append(f"XYZ {X*100:+.1f} {Y*100:+.1f} {Z*100:.1f} cm")
            extra = f"size {c.size_m[0]*100:.1f}x{c.size_m[1]*100:.1f}cm"
            if c.tilt_deg is not None:
                extra += f"  tilt {c.tilt_deg:.0f}deg"
            lines.append(extra)
        elif c.valid_depth_ratio is not None:
            lines.append(f"depth X (valid {c.valid_depth_ratio*100:.0f}%)")
        ty = max(20, y1 - 8 - 20 * (len(lines) - 1))
        for j, t in enumerate(lines):
            put_text(out, t, (x1, ty + 20 * j), color=col)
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
    return d


# =============================================================================
# 6. 메인 루프
# =============================================================================
def parse_args(argv=None):
    p = argparse.ArgumentParser(description="best.pt 카드 세그 모델 RealSense 실시간 테스트")
    p.add_argument("--weights", default="runs/segment/card/weights/best.pt", help="학습한 모델 (.pt)")
    p.add_argument("--conf", type=float, default=0.5, help="이 점수 이상만 표시")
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
    # --- OCR ---
    p.add_argument("--no-ocr", action="store_true", help="OCR 끄기 (YOLO 클래스로만 표시)")
    p.add_argument("--names", default=None, help="클래스→이름 json (기본: card_names.json)")
    p.add_argument("--ocr-every", type=int, default=3, help="카드마다 몇 프레임에 한 번 OCR 할지")
    p.add_argument("--ocr-min-score", type=float, default=0.6, help="이름 유사도 최소 점수")
    p.add_argument("--ocr-votes", type=int, default=2, help="이만큼 같은 결과가 나와야 확정")
    p.add_argument("--ocr-cpu", action="store_true", help="OCR 을 CPU 로 (GPU 메모리 부족할 때)")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    wpath = Path(args.weights)
    if not wpath.exists():
        sys.exit(f"[오류] 모델 파일이 없어요: {wpath}\n  --weights 로 best.pt 경로를 알려 주세요.")

    from ultralytics import YOLO
    model = YOLO(str(wpath))
    print(f"[모델] {wpath}  클래스: {model.names}")

    ocr = voter = None
    if not args.no_ocr:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from card_ocr import CardOCR, OCRVoter
        ocr = CardOCR(args.names, gpu=False if args.ocr_cpu else None, min_score=args.ocr_min_score)
        voter = OCRVoter(min_votes=args.ocr_votes)

    src = open_source(args)
    intr = getattr(src, "intr", None)
    print(f"[카메라] {src.name}  (깊이 {'있음' if intr is not None else '없음 → 3D 좌표 표시 안 함'})")
    print("[키] q/ESC 종료 · s 저장 · d 깊이화면 · m 마스크 · o OCR크롭 · p 일시정지")

    save_dir = Path(args.save_dir)
    show_depth, show_mask, paused, show_crop = False, True, False, False
    t_prev, fps_ema, t_print, n = time.time(), 0.0, 0.0, 0
    frame = depth = vis = None
    cards = []
    try:
        while True:
            if not paused or frame is None:
                frame, depth = src.read()
                if frame is None:
                    print("[알림] 더 이상 프레임이 없어요. 종료합니다.")
                    break
                cards, _ = run_model(model, frame, args, depth, intr)
                if ocr is not None:
                    ids = voter.step([c.box_xyxy for c in cards])
                    for c, tid in zip(cards, ids):
                        if voter.due(tid, args.ocr_every):
                            voter.add(tid, ocr.classify(frame, c.extra["poly"]))
                        c.extra["ocr"] = voter.decision(tid)
                        c.extra["ocr_last"] = voter.last(tid)
                n += 1

                now = time.time()
                dt = now - t_prev
                t_prev = now
                fps_ema = (1 / dt) if fps_ema == 0 else 0.9 * fps_ema + 0.1 * (1 / max(dt, 1e-6))

                vis = draw(frame, cards, show_mask, intr)
                put_text(vis, f"{src.name}  {fps_ema:.1f} FPS  cards {len(cards)}", (10, 25), 0.65, (0, 255, 0))
                if show_depth and depth is not None:
                    dv = depth_colormap(depth)
                    vis = np.hstack([vis, cv2.resize(dv, (vis.shape[1], vis.shape[0]))])

                if args.print_every > 0 and now - t_print >= args.print_every:
                    t_print = now
                    for i, c in enumerate(cards):
                        s = f"  #{i} conf {c.conf:.2f} rot {c.angle_deg:+6.1f}° center_px ({c.center_px[0]:.0f},{c.center_px[1]:.0f})"
                        if "ocr" in c.extra:
                            lbl, votes, total = c.extra["ocr"]
                            last = c.extra.get("ocr_last")
                            s += f"  OCR {lbl or '?'} ({votes}/{total})"
                            if last is not None:
                                s += f" last: {last.short()} {last.ms:.0f}ms"
                        if c.xyz_m is not None:
                            s += f"  XYZ[m] ({c.xyz_m[0]:+.3f}, {c.xyz_m[1]:+.3f}, {c.xyz_m[2]:.3f})"
                            if c.tilt_deg is not None:
                                s += f" tilt {c.tilt_deg:.0f}°"
                        print(s)

            key = -1
            if not args.no_show:
                cv2.imshow("soeun_card RealSense test", vis)
                if show_crop:
                    last = cards[0].extra.get("ocr_last") if cards else None
                    if last is not None and last.crop is not None:
                        cv2.imshow("OCR crop (#0)", last.crop)
                key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("d"):
                show_depth = not show_depth
            elif key == ord("m"):
                show_mask = not show_mask
            elif key == ord("p"):
                paused = not paused
            elif key == ord("o"):
                show_crop = not show_crop
                if not show_crop:
                    try:
                        cv2.destroyWindow("OCR crop (#0)")
                    except cv2.error:
                        pass
            elif key == ord("s"):
                save_dir.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                cv2.imwrite(str(save_dir / f"{stamp}_raw.jpg"), frame)
                cv2.imwrite(str(save_dir / f"{stamp}_vis.jpg"), vis)
                if depth is not None:
                    np.save(save_dir / f"{stamp}_depth_m.npy", depth.astype(np.float32))
                with open(save_dir / f"{stamp}.json", "w", encoding="utf-8") as f:
                    json.dump({"intrinsics": asdict(intr) if intr else None,
                               "cards": [dict(card_to_json(c),
                                              yolo_name=c.extra.get("name"),
                                              ocr_label=(c.extra.get("ocr") or (None,))[0],
                                              ocr_text=[t for t, _ in c.extra["ocr_last"].texts]
                                              if c.extra.get("ocr_last") else None)
                                         for c in cards]}, f, ensure_ascii=False, indent=2)
                print(f"[저장] {save_dir}/{stamp}_*  (카드 {len(cards)}개)")

            if args.max_frames and n >= args.max_frames:
                break
    finally:
        src.release()
        if not args.no_show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
