#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
 card_ocr.py : 카드에 인쇄된 이름을 OCR로 읽어서 누구 카드인지 분류
==============================================================================

[왜?]
  YOLO 클래스 4개(hojin/jihwan/seungmuk/soeun)는 카드 생김새가 거의 같아서
  "사진/글자 몇 픽셀 차이"로 구분해야 하므로 인식률이 낮습니다.
  → YOLO-seg 는 "카드가 어디 있는지(마스크)"만 맡기고,
    "누구 카드인지"는 카드에 적힌 이름을 OCR로 읽어서 정합니다.

[흐름]
  1) 마스크/폴리곤 → 카드 꼭짓점 4개(approxPolyDP, 안 되면 minAreaRect) → 원근 보정(warp)
     해서 카드를 반듯하게 폄. 홀더가 거의 정사각형이라 글자 방향은 모름(0/90/180/270°).
  2) EasyOCR(ko+en)로 글자 읽기. 글자 박스가 돌아가 있으면 rotation_info 로 처리하고,
     그래도 이름이 안 나오면 이미지를 90° 돌려서 한 번 더 읽음.
     allowlist(등록된 이름의 글자 + DOOSAN)로 제한해서 오인식을 줄임.
  3) 읽은 글자와 card_names.json 의 이름들을 부분 유사도로 비교 → 점수 1등 클래스
     (점수가 낮거나 1·2등 차이가 작으면 unknown)
  4) (실시간) OCRVoter 가 같은 카드의 여러 프레임 결과를 투표해서 확정

[설치]  pip install easyocr      (처음 실행 때 ko/en 모델을 자동 다운로드합니다)

[사용법]
  # 데이터셋의 정답 폴리곤으로 카드를 잘라 OCR 정확도 측정
  python card_ocr.py --eval team_card/test
  python card_ocr.py --eval team_card/valid --dump ocr_dump      # 펴진 카드 이미지 저장 (디버그)

  # 카드만 찍힌 사진 한 장 (이미 잘린 카드 사진)
  python card_ocr.py --image my_card.jpg

  # 코드에서
  from card_ocr import CardOCR
  ocr = CardOCR("card_names.json")
  res = ocr.classify(frame_bgr, mask_polygon)   # res.label, res.score, res.texts
==============================================================================
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from difflib import SequenceMatcher
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_NAMES = HERE / "card_names.json"


# =============================================================================
# 1. 카드 펴기 (원근 보정)
# =============================================================================
def _signed_area(pts: np.ndarray) -> float:
    x, y = pts[:, 0], pts[:, 1]
    return float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def order_quad(pts) -> np.ndarray:
    """
    사각형 꼭짓점 4개를 (y가 아래인 화면 기준) 시계 방향으로 맞추고(뒤집힌 거울상 방지),
    첫 변(0→1)이 긴 변이 되도록 돌립니다. → 펴면 가로가 더 긴 카드가 나옴.
    """
    pts = np.asarray(pts, np.float32).reshape(4, 2)
    if _signed_area(pts) < 0:
        pts = pts[::-1].copy()
    if np.linalg.norm(pts[1] - pts[0]) < np.linalg.norm(pts[2] - pts[1]):
        pts = np.roll(pts, -1, axis=0)
    return pts


def quad_from_poly(poly) -> np.ndarray | None:
    """
    마스크 폴리곤(Nx2 픽셀) → 카드 꼭짓점 4개 (정렬됨).
    카드가 기울어져 있으면 화면에서 사다리꼴로 보이므로, 먼저 볼록 껍질을 단순화해서
    "진짜 꼭짓점 4개"를 찾고(원근 보정이 정확), 안 되면 minAreaRect 로 대신합니다.
    """
    poly = np.asarray(poly, np.float32).reshape(-1, 2)
    if len(poly) < 3:
        return None
    rect = cv2.minAreaRect(poly)
    if min(rect[1]) < 4:
        return None
    hull = cv2.convexHull(poly)
    peri = cv2.arcLength(hull, True)
    rect_area = rect[1][0] * rect[1][1]
    for eps in (0.02, 0.03, 0.04, 0.06, 0.08):
        ap = cv2.approxPolyDP(hull, eps * peri, True)
        if len(ap) == 4:
            if cv2.contourArea(ap) > 0.8 * rect_area:      # 이상한 모양(마스크 깨짐)이면 버림
                return order_quad(ap.reshape(4, 2))
            break
        if len(ap) < 4:
            break
    return order_quad(cv2.boxPoints(rect))


def rectify(img: np.ndarray, quad, out_w: int = 640, pad: float = 1.06) -> np.ndarray:
    """
    quad(정렬된 꼭짓점 4개) 영역을 out_w 너비의 가로 카드 이미지로 폅니다.
    pad: 마스크가 카드 가장자리를 살짝 덜 덮어도 글자가 안 잘리게 조금 넓혀서 자름.
    """
    q = np.asarray(quad, np.float32)
    c = q.mean(axis=0)
    q = c + (q - c) * pad
    long_px = 0.5 * (np.linalg.norm(q[1] - q[0]) + np.linalg.norm(q[3] - q[2]))
    short_px = 0.5 * (np.linalg.norm(q[2] - q[1]) + np.linalg.norm(q[0] - q[3]))
    out_h = max(16, int(round(out_w * short_px / max(long_px, 1e-6))))
    dst = np.float32([[0, 0], [out_w - 1, 0], [out_w - 1, out_h - 1], [0, out_h - 1]])
    M = cv2.getPerspectiveTransform(q, dst)
    return cv2.warpPerspective(img, M, (out_w, out_h), flags=cv2.INTER_CUBIC,
                               borderMode=cv2.BORDER_REPLICATE)


def enhance(crop_bgr: np.ndarray) -> np.ndarray:
    """흑백 + CLAHE(대비 보정) + 살짝 샤픈. 카드 반사/어두운 조명에서 글자가 잘 보이게."""
    g = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY) if crop_bgr.ndim == 3 else crop_bgr
    g = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(g)
    blur = cv2.GaussianBlur(g, (0, 0), 1.0)
    return cv2.addWeighted(g, 1.5, blur, -0.5, 0)


# =============================================================================
# 2. 이름 매칭
# =============================================================================
def norm_text(s: str) -> str:
    """공백/기호 제거, 영문은 대문자로."""
    return re.sub(r"[^가-힣A-Za-z0-9]", "", s).upper()


def partial_sim(text: str, alias: str) -> float:
    """
    text 안에 alias 와 가장 비슷한 부분이 얼마나 비슷한지 (0~1).
    예) text="이소은DOOSAN", alias="이소은" → 1.0 / text="이소운" → 0.67
    """
    if not text or not alias:
        return 0.0
    if alias in text:
        return 1.0
    L = len(alias)
    best = SequenceMatcher(None, text, alias).ratio()
    for w in (L - 1, L, L + 1):
        if w < 1 or w > len(text):
            continue
        for i in range(len(text) - w + 1):
            best = max(best, SequenceMatcher(None, text[i:i + w], alias).ratio())
    return best


def load_names(path_or_dict=None) -> dict[str, list[str]]:
    if isinstance(path_or_dict, dict):
        raw = path_or_dict
    else:
        p = Path(path_or_dict) if path_or_dict else DEFAULT_NAMES
        raw = json.loads(p.read_text(encoding="utf-8"))
    names = {}
    for k, v in raw.items():
        if k.startswith("_"):
            continue
        aliases = [v] if isinstance(v, str) else list(v)
        names[k] = [norm_text(a) for a in aliases if norm_text(a)]
    if not names:
        raise ValueError("card_names 에 등록된 이름이 없어요")
    return names


def score_labels(texts: list[tuple[str, float]], names: dict[str, list[str]],
                 min_tok_conf: float = 0.05) -> dict[str, float]:
    """
    OCR 결과 [(글자, conf)] → {클래스: 점수 0~1}.
    조각조각 읽힌 경우("이소" + "은")를 위해 전부 이어붙인 문자열도 같이 봅니다.
    전체 이름(첫 별칭)이 맞으면 1.0, 짧은 별칭(성 뺀 이름)만 맞으면 최대 0.9.
    """
    toks = [norm_text(t) for t, c in texts if c >= min_tok_conf]
    toks = [t for t in toks if t]
    if not toks:
        return {k: 0.0 for k in names}
    cands = toks + ["".join(toks)]
    out = {}
    for label, aliases in names.items():
        best = 0.0
        for j, a in enumerate(aliases):
            w = 1.0 if j == 0 else 0.9
            for t in cands:
                best = max(best, w * partial_sim(t, a))
        out[label] = best
    return out


# =============================================================================
# 3. OCR 분류기
# =============================================================================
@dataclass
class OCRResult:
    label: str | None                    # 확정 클래스 (None = 모르겠음)
    score: float                         # 1등 점수
    margin: float                        # 1등 - 2등
    scores: dict = field(default_factory=dict)
    texts: list = field(default_factory=list)   # [(읽은 글자, conf)]
    crop: np.ndarray | None = None       # 펴진 카드 이미지 (디버그용)
    ms: float = 0.0                      # OCR 걸린 시간

    def short(self) -> str:
        t = " ".join(s for s, _ in self.texts) or "-"
        return f"{self.label or 'unknown'} ({self.score:.2f}, m{self.margin:.2f}) ocr='{t}'"


class CardOCR:
    def __init__(self, names=None, langs=("ko", "en"), gpu: bool | None = None,
                 use_allowlist: bool = True, min_score: float = 0.6, min_margin: float = 0.15,
                 out_w: int = 640, rotations=(90, 180, 270)):
        try:
            import easyocr
        except ImportError:
            sys.exit("[오류] easyocr 가 없어요 →  pip install easyocr")
        if gpu is None:
            try:
                import torch
                gpu = torch.cuda.is_available()
            except ImportError:
                gpu = False
        self.names = load_names(names)
        self.min_score, self.min_margin = min_score, min_margin
        self.out_w = out_w
        self.rotations = list(rotations) if rotations else None
        chars = sorted(set("".join(a for al in self.names.values() for a in al)) | set("DOOSAN"))
        self.allowlist = "".join(chars) if use_allowlist else None
        t0 = time.time()
        self.reader = easyocr.Reader(list(langs), gpu=gpu, verbose=False)
        print(f"[OCR] EasyOCR {list(langs)} gpu={gpu} 준비 {time.time() - t0:.1f}s  "
              f"클래스 {list(self.names)}  allowlist={'on' if self.allowlist else 'off'}")

    # --- 글자 읽기 ---------------------------------------------------------
    def read(self, img: np.ndarray) -> list[tuple[str, float]]:
        res = self.reader.readtext(
            img, detail=1, paragraph=False,
            allowlist=self.allowlist,
            rotation_info=self.rotations,      # 박스마다 90/180/270° 돌려 보고 제일 확신 높은 것
            mag_ratio=1.5, text_threshold=0.6, low_text=0.3,
        )
        return [(str(t), float(c)) for _, t, c in res]

    def decide(self, texts) -> OCRResult:
        scores = score_labels(texts, self.names)
        ranked = sorted(scores.items(), key=lambda kv: -kv[1])
        top_l, top_s = ranked[0]
        second = ranked[1][1] if len(ranked) > 1 else 0.0
        margin = top_s - second
        ok = top_s >= self.min_score and margin >= self.min_margin
        return OCRResult(top_l if ok else None, top_s, margin, scores, texts)

    # --- 진입점 ------------------------------------------------------------
    def classify_crop(self, crop_bgr: np.ndarray) -> OCRResult:
        """이미 잘린(펴진) 카드 이미지 한 장 분류."""
        t0 = time.time()
        h, w = crop_bgr.shape[:2]
        if w < self.out_w:                     # 작은 카드는 키워야 한글이 읽힘
            s = self.out_w / w
            crop_bgr = cv2.resize(crop_bgr, (self.out_w, int(round(h * s))), interpolation=cv2.INTER_CUBIC)
        g = enhance(crop_bgr)
        texts = self.read(g)
        res = self.decide(texts)
        if res.label is None:
            # 카드 홀더가 거의 정사각형이라 글자가 세로로 놓였을 수 있음 → 90° 돌려서 한 번 더
            texts = texts + self.read(cv2.rotate(g, cv2.ROTATE_90_CLOCKWISE))
            res = self.decide(texts)
        res.crop, res.ms = crop_bgr, (time.time() - t0) * 1000
        return res

    def classify(self, frame_bgr: np.ndarray, poly) -> OCRResult:
        """전체 프레임 + 카드 마스크 폴리곤(Nx2 픽셀) → 분류."""
        quad = quad_from_poly(poly)
        if quad is None:
            return OCRResult(None, 0.0, 0.0)
        return self.classify_crop(rectify(frame_bgr, quad, self.out_w))


# =============================================================================
# 4. 실시간용 투표 (같은 카드의 여러 프레임 결과 모으기)
# =============================================================================
def box_iou(a, b) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


class OCRVoter:
    """
    박스 IoU로 프레임 간 같은 카드를 이어 붙이고(간단 트래커), OCR 결과를 투표합니다.
      - OCR 은 느리니까 트랙마다 every 프레임에 한 번만 돌림
      - 확정(confirm_votes 표) 후에는 recheck 프레임마다 한 번씩만 다시 확인
    """

    def __init__(self, window=10, min_votes=2, min_ratio=0.6, confirm_votes=5,
                 iou_thr=0.3, max_missed=15):
        self.window, self.min_votes, self.min_ratio = window, min_votes, min_ratio
        self.confirm_votes, self.iou_thr, self.max_missed = confirm_votes, iou_thr, max_missed
        self.tracks: dict[int, dict] = {}
        self._next = 0
        self.frame = 0

    def step(self, boxes) -> list[int]:
        """이번 프레임 박스들 → 트랙 id 목록 (같은 순서)."""
        self.frame += 1
        ids, used = [], set()
        for b in boxes:
            best, best_iou = None, self.iou_thr
            for tid, t in self.tracks.items():
                if tid in used:
                    continue
                v = box_iou(b, t["box"])
                if v > best_iou:
                    best, best_iou = tid, v
            if best is None:
                best = self._next
                self._next += 1
                self.tracks[best] = {"box": b, "hist": deque(maxlen=self.window),
                                     "last_ocr": -10 ** 9, "seen": self.frame, "last": None}
            t = self.tracks[best]
            t["box"], t["seen"] = list(b), self.frame
            used.add(best)
            ids.append(best)
        for tid in [k for k, t in self.tracks.items() if self.frame - t["seen"] > self.max_missed]:
            del self.tracks[tid]
        return ids

    def due(self, tid: int, every: int = 3, recheck: int = 30) -> bool:
        t = self.tracks[tid]
        label, votes, _ = self.decision(tid)
        gap = recheck if (label and votes >= self.confirm_votes) else every
        return self.frame - t["last_ocr"] >= gap

    def add(self, tid: int, res: OCRResult):
        t = self.tracks[tid]
        t["hist"].append((res.label, res.score))
        t["last_ocr"], t["last"] = self.frame, res

    def decision(self, tid: int) -> tuple[str | None, int, int]:
        """(확정 라벨 또는 None, 그 라벨 표 수, 전체 OCR 횟수)"""
        h = self.tracks[tid]["hist"]
        cnt = Counter(l for l, _ in h if l)
        if not cnt:
            return None, 0, len(h)
        label, n = cnt.most_common(1)[0]
        labeled = sum(cnt.values())
        if n >= self.min_votes and n / labeled >= self.min_ratio:
            return label, n, len(h)
        return None, n, len(h)

    def last(self, tid: int) -> OCRResult | None:
        return self.tracks[tid]["last"]


# =============================================================================
# 5. 평가 / 단일 이미지 CLI
# =============================================================================
def _read_class_names(split_dir: Path) -> list[str]:
    for y in (split_dir.parent / "data.yaml", split_dir / "data.yaml"):
        if y.exists():
            import yaml
            n = yaml.safe_load(y.read_text(encoding="utf-8")).get("names")
            return list(n.values()) if isinstance(n, dict) else list(n)
    sys.exit(f"[오류] data.yaml 을 못 찾았어요 ({split_dir.parent})")


def evaluate(ocr: CardOCR, split_dir: Path, dump: Path | None, limit: int = 0):
    """YOLO-seg 라벨 폴더(images/ + labels/)의 정답 폴리곤으로 카드를 잘라 OCR 정확도 측정."""
    cls_names = _read_class_names(split_dir)
    imgs = sorted((split_dir / "images").glob("*.*"))
    if limit:
        imgs = imgs[:limit]
    if dump:
        dump.mkdir(parents=True, exist_ok=True)
    stat = {n: Counter() for n in cls_names}
    confusion = Counter()
    times = []
    for ip in imgs:
        lp = split_dir / "labels" / (ip.stem + ".txt")
        img = cv2.imread(str(ip))
        if img is None or not lp.exists():
            continue
        h, w = img.shape[:2]
        for k, line in enumerate(lp.read_text().split("\n")):
            v = line.split()
            if len(v) < 7:
                continue
            gt = cls_names[int(v[0])]
            xy = np.array(v[1:], np.float32).reshape(-1, 2) * [w, h]
            res = ocr.classify(img, xy)
            times.append(res.ms)
            pred = res.label or "unknown"
            confusion[(gt, pred)] += 1
            stat[gt]["n"] += 1
            stat[gt]["ok" if pred == gt else ("unk" if pred == "unknown" else "bad")] += 1
            mark = "O" if pred == gt else ("?" if pred == "unknown" else "X")
            print(f"[{mark}] {ip.name[:50]:50s} 정답 {gt:14s} → {res.short()}")
            if dump and res.crop is not None:
                cv2.imwrite(str(dump / f"{mark}_{gt}_{ip.stem[:40]}_{k}.jpg"), res.crop)

    print("\n================ 결과 ================")
    tot = Counter()
    for n, s in stat.items():
        if s["n"]:
            print(f"{n:14s}  {s['ok']:3d}/{s['n']:3d} 정답 ({100 * s['ok'] / s['n']:5.1f}%)  "
                  f"오답 {s['bad']}  모름 {s['unk']}")
        tot.update(s)
    if tot["n"]:
        print(f"{'전체':14s}  {tot['ok']:3d}/{tot['n']:3d} 정답 ({100 * tot['ok'] / tot['n']:5.1f}%)  "
              f"오답 {tot['bad']}  모름 {tot['unk']}   평균 {np.mean(times):.0f} ms/카드")
        wrong = [(k, v) for k, v in confusion.items() if k[0] != k[1]]
        if wrong:
            print("헷갈린 것:", ", ".join(f"{g}→{p} x{c}" for (g, p), c in sorted(wrong, key=lambda x: -x[1])))
    print("※ 데이터셋 이미지는 432px 로 작아서 실제 카메라(1280x720)보다 OCR 이 불리합니다.")


def main(argv=None):
    ap = argparse.ArgumentParser(description="카드 이름 OCR 분류 (평가/단일 이미지)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--eval", help="YOLO 데이터 폴더 (예: team_card/test) — 정답 폴리곤으로 정확도 측정")
    g.add_argument("--image", help="이미 잘린 카드 사진 한 장")
    ap.add_argument("--names", default=str(DEFAULT_NAMES), help="클래스→이름 json")
    ap.add_argument("--min-score", type=float, default=0.6)
    ap.add_argument("--min-margin", type=float, default=0.15)
    ap.add_argument("--no-allowlist", action="store_true", help="글자 제한 끄기 (비교용)")
    ap.add_argument("--cpu", action="store_true")
    ap.add_argument("--dump", default=None, help="펴진 카드 이미지 저장 폴더")
    ap.add_argument("--limit", type=int, default=0, help="이미지 수 제한 (빠른 확인용)")
    a = ap.parse_args(argv)

    ocr = CardOCR(a.names, gpu=False if a.cpu else None, use_allowlist=not a.no_allowlist,
                  min_score=a.min_score, min_margin=a.min_margin)
    if a.eval:
        evaluate(ocr, Path(a.eval), Path(a.dump) if a.dump else None, a.limit)
    else:
        img = cv2.imread(a.image)
        if img is None:
            sys.exit(f"[오류] 사진을 못 읽었어요: {a.image}")
        if img.shape[0] > img.shape[1]:                 # 세로 사진이면 가로로 눕혀서
            img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        res = ocr.classify_crop(img)
        print(res.short(), f"{res.ms:.0f} ms")
        print("점수:", {k: round(v, 2) for k, v in res.scores.items()})


if __name__ == "__main__":
    main()
