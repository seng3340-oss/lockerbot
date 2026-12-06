#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
 카드 세그멘테이션 데이터셋 "적당한" 증강 스크립트 (YOLOv11 용)
==============================================================================

[이 스크립트가 하는 일]
  1) 데이터셋 폴더(train / valid / test)를 통째로 새 폴더에 복사합니다.
     → 원본 폴더는 절대 건드리지 않아요.
  2) train 사진 1장마다 살짝 변형한 사진을 N장(기본 5장) 더 만듭니다.
  3) 사진이 돌아가거나 비스듬해지면, 라벨(폴리곤 좌표)도 똑같이 돌려서 저장합니다.
  4) valid / test 는 복사만 하고 증강하지 않습니다.
     (평가용 데이터까지 늘리면 점수가 실제보다 좋게 나와서 믿을 수 없게 돼요.)

[왜 "약하게" 하나요?]
  원본이 86장으로 적어요. 증강을 세게 하면 실제로는 안 나오는 이상한 사진
  (심하게 기울거나, 색이 바뀌거나, 너무 흐린 사진)이 많아져서 모델이 헷갈립니다.
  그래서 "실제로 카메라로 찍을 때 생길 법한 정도"까지만 바꿉니다.

  또 YOLO는 학습할 때 스스로도 증강을 합니다 (좌우 뒤집기, 크기 조절, 밝기/색,
  mosaic 등). 여기서는 YOLO가 "안 해 주는 것"(회전, 원근, 블러, 노이즈, 반사광)
  위주로 넣고, YOLO와 겹치는 밝기/색은 아주 약하게만 넣었어요.

[과적합 줄이기 (2026-11 추가)]
  - 같은 장면(__dupN)이 train/valid/test 에 섞여 있으면 valid 점수가 가짜로 높게 나와요.
    → 기본으로 "장면 단위"로 다시 나눕니다. (원래 나눔을 쓰려면 --keep-split)
  - 흰 종이 위 사진만 있으면 "흰 바탕 위 덩어리 = 물체"로 외워서 아무 물건이나 잡아요.
    → --bg-dir 로 배경 사진(찾을 물체 없음)을 넣으면 라벨 없는 음성 샘플로 추가되고,
      물체를 오려서 그 배경들 위에 붙인 사진(--paste)도 만듭니다.
      배경 폴더가 없으면 가짜 배경(단색/질감+도형)에 붙여요.

[사용법]
  python augment_mild.py --data ./dummy_object --out ./dummy_object_aug_v2 --bg-dir ./bg_images --preview
  python augment_mild.py --data ./card_merged --n 5 --preview

  결과: ./card_merged_aug 폴더가 생기고, 그 안의 data.yaml 로 바로 학습하면 됩니다.
==============================================================================
"""
from __future__ import annotations

import argparse
import random
import re
import shutil
import sys
from collections import defaultdict
from pathlib import Path

import albumentations as A   # 사진 증강 라이브러리
import cv2                   # 사진 읽기/쓰기 (OpenCV)
import numpy as np           # 좌표 계산
import yaml                  # data.yaml 읽기/쓰기

# 사진으로 인정할 확장자
IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


# =============================================================================
# 1. 증강 목록 (여기 숫자만 바꾸면 강도를 조절할 수 있어요)
# =============================================================================
def build_augmentation(img_w: int, img_h: int, seed: int, gray_prob: float = 0.0) -> A.Compose:
    """
    사진 1장에 적용할 변환들을 순서대로 적어 둔 "레시피"입니다.

    p = 그 변환이 적용될 확률이에요. (p=0.5 → 두 장 중 한 장꼴로 적용)
    모든 변환이 매번 다 들어가는 게 아니라, 각자 확률대로 골라서 들어가기 때문에
    만들어지는 사진마다 조합이 달라집니다.
    """
    short_side = min(img_w, img_h)

    transforms = [
        # ---------------------------------------------------------------
        # (1) 위치가 바뀌는 변환 → 폴리곤 좌표도 같이 바뀌어요
        # ---------------------------------------------------------------

        # 회전: -10도 ~ +10도 사이로 살짝 돌립니다.
        #   사진을 돌리면 모서리에 빈 공간이 생기는데, 그곳은 검은색(0)으로 채워요.
        #   (거울처럼 반사해서 채우면 라벨 없는 가짜 카드가 생길 수 있어서 안 씀)
        A.Rotate(limit=10, border_mode=cv2.BORDER_CONSTANT, fill=0, p=0.5),

        # 원근: 카드를 살짝 비스듬한 각도에서 찍은 것처럼 만듭니다.
        #   scale 숫자가 클수록 더 많이 찌그러져요. 0.02~0.04 는 아주 약한 편.
        A.Perspective(scale=(0.02, 0.04), border_mode=cv2.BORDER_CONSTANT, fill=0, p=0.3),

        # ---------------------------------------------------------------
        # (2) 픽셀만 바뀌는 변환 → 좌표는 그대로
        # ---------------------------------------------------------------

        # 흐림: 초점이 살짝 안 맞거나(GaussianBlur), 손이 흔들린 것(MotionBlur) 중 하나.
        #   blur_limit 는 흐림 커널 크기(홀수). 3~5 는 살짝 흐린 정도.
        A.OneOf([
            A.GaussianBlur(blur_limit=(3, 5)),
            A.MotionBlur(blur_limit=(3, 5)),
        ], p=0.2),

        # 밝기/대비: ±10% 정도. YOLO도 밝기를 바꾸기 때문에 여기선 약하게.
        A.RandomBrightnessContrast(brightness_limit=0.1, contrast_limit=0.1, p=0.4),

        # 색조/채도: 카드 색이 바뀌면 다른 카드로 착각할 수 있으니 아주 조금만.
        #   hue_shift_limit=2 → 색상이 거의 안 바뀌는 수준
        #   val_shift_limit=0 → 밝기는 위에서 이미 했으니 여기선 안 바꿈
        A.HueSaturationValue(hue_shift_limit=2, sat_shift_limit=8, val_shift_limit=0, p=0.2),

        # 노이즈: 어두운 곳에서 찍을 때 생기는 자글자글한 점. std 0.01~0.04 는 약한 편.
        A.GaussNoise(std_range=(0.01, 0.04), p=0.2),

        # 반사광: 조명이 카드 코팅면에 비쳐서 하얗게 번지는 효과.
        #   flare_roi=(0,0,1,1) → 사진 어디에나 생길 수 있음
        #   src_radius → 빛 덩어리 크기 (사진 짧은 변의 10%)
        A.RandomSunFlare(
            flare_roi=(0, 0, 1, 1),
            src_radius=max(15, int(short_side * 0.10)),
            num_flare_circles_range=(1, 3),
            p=0.1,
        ),
    ]
    if gray_prob > 0.0:
        transforms.append(A.ToGray(p=gray_prob))

    return A.Compose(
        transforms,
        # 폴리곤의 각 꼭짓점을 "keypoint(점)"로 넘겨서 사진과 똑같이 변환시킵니다.
        keypoint_params=A.KeypointParams(
            format="xy",                  # 점 형식: (x픽셀, y픽셀)
            remove_invisible=False,       # 화면 밖으로 나간 점도 버리지 말 것 (직접 잘라낼 거라서)
            check_each_transform=False,
        ),
        seed=seed,                        # 같은 seed → 매번 같은 결과 (재현 가능)
    )


# =============================================================================
# 2. 라벨 읽기 / 쓰기
# =============================================================================
# YOLO 세그멘테이션 라벨 한 줄 예시:
#   0 0.31 0.42 0.55 0.40 0.57 0.70 0.33 0.72
#   ↑ 클래스 번호, 그 뒤로 (x, y) 쌍이 계속 이어짐
#   좌표는 사진 크기로 나눈 0~1 사이 값(정규화 좌표)이에요.
#   증강은 픽셀 단위로 하기 때문에 읽을 때 픽셀로 바꾸고, 저장할 때 다시 0~1로 바꿉니다.

def read_labels(txt_path: Path, img_w: int, img_h: int):
    """라벨 파일 → [(클래스번호, 픽셀좌표 배열), ...]"""
    objects = []
    if not txt_path.exists():           # 라벨이 없는 사진(배경 사진)이면 빈 목록
        return objects

    for line in txt_path.read_text().splitlines():
        values = line.split()
        if len(values) < 7:             # 클래스 1개 + 점 3개(6개 숫자) 미만이면 폴리곤이 아님
            continue
        cls = int(float(values[0]))
        pts = np.array(values[1:], dtype=np.float64).reshape(-1, 2)  # [[x,y], [x,y], ...]
        pts[:, 0] *= img_w              # 0~1 → 픽셀 (가로)
        pts[:, 1] *= img_h              # 0~1 → 픽셀 (세로)
        objects.append((cls, pts))
    return objects


def write_labels(txt_path: Path, objects, img_w: int, img_h: int):
    """[(클래스번호, 픽셀좌표), ...] → 라벨 파일 (0~1 좌표)"""
    lines = []
    for cls, pts in objects:
        norm = pts.copy()
        norm[:, 0] /= img_w             # 픽셀 → 0~1
        norm[:, 1] /= img_h
        norm = np.clip(norm, 0.0, 1.0)  # 혹시 모를 아주 작은 오차로 0~1을 벗어나지 않게
        coords = " ".join(f"{v:.6f}" for v in norm.reshape(-1))
        lines.append(f"{cls} {coords}")
    txt_path.write_text("\n".join(lines) + ("\n" if lines else ""))


# =============================================================================
# 3. 폴리곤 정리: 화면 밖 부분 잘라내기 + 너무 작은 것 버리기
# =============================================================================
def polygon_area(pts: np.ndarray) -> float:
    """폴리곤 넓이 (신발끈 공식). 점이 3개 미만이면 0."""
    if len(pts) < 3:
        return 0.0
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def clip_polygon_to_image(pts: np.ndarray, img_w: int, img_h: int) -> np.ndarray:
    """
    회전 등으로 카드 일부가 사진 밖으로 나가면, 폴리곤을 사진 테두리에 맞춰 잘라냅니다.
    (Sutherland–Hodgman 알고리즘: 왼쪽/오른쪽/위/아래 테두리로 한 번씩 잘라냄)

    점을 그냥 테두리로 끌어당기면 모양이 일그러지지만,
    이 방법은 테두리와 만나는 지점을 정확히 계산해서 모양이 그대로 유지돼요.
    """
    def cut(poly, is_inside, cross_point):
        result = []
        for i in range(len(poly)):
            cur, prev = poly[i], poly[i - 1]
            if is_inside(cur):
                if not is_inside(prev):              # 밖 → 안 으로 들어올 때: 교차점 추가
                    result.append(cross_point(prev, cur))
                result.append(cur)
            elif is_inside(prev):                    # 안 → 밖 으로 나갈 때: 교차점만 추가
                result.append(cross_point(prev, cur))
        return result

    def cross_x(p, q, x):   # 선분 p-q 가 세로선 x 와 만나는 점
        t = (x - p[0]) / (q[0] - p[0])
        return (x, p[1] + t * (q[1] - p[1]))

    def cross_y(p, q, y):   # 선분 p-q 가 가로선 y 와 만나는 점
        t = (y - p[1]) / (q[1] - p[1])
        return (p[0] + t * (q[0] - p[0]), y)

    poly = [tuple(p) for p in pts]
    edges = [
        (lambda p: p[0] >= 0,     lambda p, q: cross_x(p, q, 0)),      # 왼쪽 테두리
        (lambda p: p[0] <= img_w, lambda p, q: cross_x(p, q, img_w)),  # 오른쪽 테두리
        (lambda p: p[1] >= 0,     lambda p, q: cross_y(p, q, 0)),      # 위 테두리
        (lambda p: p[1] <= img_h, lambda p, q: cross_y(p, q, img_h)),  # 아래 테두리
    ]
    for is_inside, cross_point in edges:
        if not poly:
            break
        poly = cut(poly, is_inside, cross_point)

    if not poly:
        return np.zeros((0, 2))
    arr = np.array(poly, dtype=np.float64)
    # 같은 자리에 겹친 점 정리
    keep = np.ones(len(arr), dtype=bool)
    keep[1:] = np.any(np.abs(np.diff(arr, axis=0)) > 1e-6, axis=1)
    arr = arr[keep]
    if len(arr) > 1 and np.allclose(arr[0], arr[-1]):
        arr = arr[:-1]
    return arr


# =============================================================================
# 4. 사진 1장 증강
# =============================================================================
def augment_one(image_rgb, objects, aug, min_area_ratio, min_visible_ratio):
    """
    사진 1장 + 그 사진의 폴리곤들을 한 번 변형합니다.

    요령: 폴리곤이 여러 개여도 모든 꼭짓점을 한 줄로 이어 붙여서 albumentations에 넘기고,
          돌려받은 뒤 "몇 번째 점부터 몇 번째 점까지가 어느 폴리곤인지"로 다시 나눕니다.
    """
    if objects:
        all_points = np.concatenate([pts for _, pts in objects])
    else:
        all_points = np.zeros((0, 2))
    counts = [len(pts) for _, pts in objects]          # 폴리곤별 점 개수 기억

    result = aug(image=image_rgb, keypoints=all_points)  # ← 실제 변환
    new_image = result["image"]
    new_points = np.asarray(result["keypoints"], dtype=np.float64).reshape(-1, 2)[:, :2]

    h, w = new_image.shape[:2]
    new_objects, removed = [], 0
    start = 0
    for (cls, _), n in zip(objects, counts):
        poly = new_points[start:start + n]             # 이 폴리곤의 점들만 꺼냄
        start += n

        area_before_clip = polygon_area(poly)
        poly = clip_polygon_to_image(poly, w, h)       # 사진 밖으로 나간 부분 잘라냄
        area = polygon_area(poly)

        # 버리는 조건:
        #  - 점이 3개 미만 (폴리곤이 아님)
        #  - 너무 작음 (사진 넓이의 min_area_ratio 미만)
        #  - 대부분 화면 밖으로 나감 (원래 넓이의 min_visible_ratio 미만만 보임)
        too_small = area < min_area_ratio * w * h
        mostly_outside = area_before_clip > 0 and area / area_before_clip < min_visible_ratio
        if len(poly) < 3 or too_small or mostly_outside:
            removed += 1
            continue
        new_objects.append((cls, poly))

    return new_image, new_objects, removed


# =============================================================================
# 5. 확인용 그림 (--preview)
# =============================================================================
def draw_polygons(img_bgr, objects, names):
    """사진 위에 폴리곤을 초록색으로 그립니다."""
    vis = img_bgr.copy()
    overlay = vis.copy()
    for cls, pts in objects:
        ip = np.round(pts).astype(np.int32)
        cv2.fillPoly(overlay, [ip], (0, 255, 0))            # 안쪽 반투명 채우기
        cv2.polylines(vis, [ip], True, (0, 255, 0), 2)      # 테두리
        x, y = int(ip[:, 0].min()), int(max(15, ip[:, 1].min() - 5))
        cv2.putText(vis, names.get(cls, str(cls)), (x, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return cv2.addWeighted(overlay, 0.25, vis, 0.75, 0)


def side_by_side(left, right):
    """왼쪽 원본 | 오른쪽 변형 으로 붙이기"""
    h = max(left.shape[0], right.shape[0])
    pad = lambda im: cv2.copyMakeBorder(im, 0, h - im.shape[0], 0, 0, cv2.BORDER_CONSTANT)
    gap = np.full((h, 8, 3), 255, np.uint8)
    return np.hstack([pad(left), gap, pad(right)])


# =============================================================================
# 6. data.yaml
# =============================================================================
def read_class_names(yaml_path: Path) -> dict:
    """data.yaml 의 names 를 {0: 'soeun_card', ...} 형태로 읽기"""
    if not yaml_path.exists():
        return {}
    cfg = yaml.safe_load(yaml_path.read_text()) or {}
    names = cfg.get("names", {})
    if isinstance(names, list):
        names = dict(enumerate(names))
    return {int(k): v for k, v in names.items()}


def write_data_yaml(out_dir: Path, names: dict):
    """
    학습용 data.yaml 을 새로 씁니다.
    path 를 절대경로로 적어 두면 어느 폴더에서 yolo 명령을 실행해도 경로가 안 꼬여요.
    (다른 컴퓨터로 폴더를 옮기면 path 한 줄만 그 컴퓨터 경로로 고치면 됩니다.)
    """
    cfg = {"path": str(out_dir.resolve()), "train": "train/images"}
    if (out_dir / "valid" / "images").exists():
        cfg["val"] = "valid/images"
    if (out_dir / "test" / "images").exists():
        cfg["test"] = "test/images"
    cfg["names"] = names or {0: "card"}
    (out_dir / "data.yaml").write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))


# =============================================================================
# 7. split 다시 나누기 (데이터 누수 방지)
# =============================================================================
# Roboflow 내보내기에서는 같은 장면(예: object_D10_T15_A0_01)을 여러 번 찍은
# "__dup1, __dup2 ..." 사진이 train / valid / test 에 흩어져 들어가 있어요.
# 그러면 valid 점수가 "이미 본 사진"으로 매겨져서 0.98 처럼 높게 나오지만,
# 실제 카메라에서는 성능이 안 나옵니다 (과적합이 안 보이게 됨).
# 그래서 같은 장면 묶음은 반드시 한 split 에만 들어가도록 다시 나눕니다.

def scene_key(stem: str) -> str:
    """파일 이름에서 Roboflow 해시와 __dupN 을 떼어 '같은 장면' 이름만 남김"""
    stem = re.sub(r"_(png|jpg|jpeg)\.rf\.[0-9a-f]+$", "", stem)
    return re.sub(r"__dup\d+", "", stem)


def group_key(stem: str) -> str:
    """class 별로 고르게 나누기 위한 묶음 (예: candy_can, car_key, object ...)"""
    return re.split(r"_D\d+_", scene_key(stem))[0]


def collect_all(data_dir: Path):
    """train/valid/test 의 (사진, 라벨) 쌍을 전부 모읍니다."""
    pairs = []
    for split in ("train", "valid", "test"):
        img_dir = data_dir / split / "images"
        if not img_dir.exists():
            continue
        for p in sorted(img_dir.iterdir()):
            if p.suffix.lower() in IMG_EXTS:
                pairs.append((p, data_dir / split / "labels" / f"{p.stem}.txt", split))
    return pairs


def resplit(pairs, ratios, seed):
    """장면 단위로 묶어서 train/valid/test 로 나눔. 묶음 종류(group_key)별로 비율을 맞춤."""
    rng = random.Random(seed)
    by_group = defaultdict(lambda: defaultdict(list))
    for img, lbl, _ in pairs:
        by_group[group_key(img.stem)][scene_key(img.stem)].append((img, lbl))

    out = {"train": [], "valid": [], "test": []}
    for g in sorted(by_group):
        scenes = sorted(by_group[g])
        rng.shuffle(scenes)
        n = len(scenes)
        n_val = max(1, round(n * ratios[1])) if n >= 3 else 0
        n_test = max(1, round(n * ratios[2])) if n >= 3 else 0
        for i, s in enumerate(scenes):
            split = "valid" if i < n_val else "test" if i < n_val + n_test else "train"
            out[split].extend(by_group[g][s])
    return out


def keep_split(pairs):
    out = {"train": [], "valid": [], "test": []}
    for img, lbl, split in pairs:
        out[split].append((img, lbl))
    return out


# =============================================================================
# 8. 배경 사진 + 물체 붙이기 (copy-paste)
# =============================================================================
# 원본은 전부 "흰 종이 위 물체" 사진이라 모델이 "흰 바탕 위에 있는 덩어리 = 물체"
# 라고 외워 버리기 쉬워요. 그래서 실제 환경에서 다른 물건도 다 잡아 버립니다.
#  (1) 배경 사진(찾을 물체가 없는 사진)을 라벨 없이 넣어서 "이건 아니야"를 가르치고
#  (2) 물체만 오려서 다양한 배경 위에 붙인 사진을 만들어 흰 종이 의존을 줄입니다.

def load_backgrounds(bg_dirs):
    files = []
    for d in bg_dirs or []:
        d = Path(d)
        if not d.exists():
            sys.exit(f"[오류] 배경 폴더 {d} 가 없어요.")
        # realsense_card_test.py 의 s 키 저장 결과(*_vis.jpg)는 그림이 그려져 있으니 제외
        files += [p for p in sorted(d.rglob("*"))
                  if p.suffix.lower() in IMG_EXTS and not p.stem.endswith("_vis")]
    return files


def _draw_distractors(img: np.ndarray, rng: np.random.Generator, min_n: int = 1, max_n: int = 6):
    """레고형 블록/그림자/다각형 등 등록 물품과 헷갈리기 쉬운 방해물(라벨 없음)을 그림."""
    h, w = img.shape[:2]
    palette = [
        (30, 210, 240),   # 노랑 (듀플로/레고)
        (35, 35, 200),    # 빨강 (이클립스/레고 유사)
        (185, 70, 25),    # 파랑 (립밤 유사)
        (28, 28, 32),     # 검정 (차키/이어폰 유사)
        (120, 120, 125),  # 회색
        (60, 175, 60),    # 초록
        (35, 130, 235),   # 주황
    ]
    for _ in range(int(rng.integers(min_n, max_n + 1))):
        if rng.random() < 0.7:
            base = np.array(palette[int(rng.integers(len(palette)))], dtype=np.int32)
            jitter = rng.integers(-25, 26, 3)
            color = tuple(int(c) for c in np.clip(base + jitter, 0, 255))
        else:
            color = tuple(int(c) for c in rng.integers(0, 256, 3))
        cx, cy = int(rng.integers(w // 8, w - w // 8)), int(rng.integers(h // 8, h - h // 8))
        a, b = int(rng.integers(14, max(18, w // 6))), int(rng.integers(14, max(18, h // 6)))
        angle = float(rng.uniform(0, 180))
        shape_kind = int(rng.integers(4))
        shadow_dx, shadow_dy = int(rng.integers(-10, 11)), int(rng.integers(4, 14))
        shadow_layer = img.copy()
        if shape_kind in (0, 1):
            box = cv2.boxPoints(((cx + shadow_dx, cy + shadow_dy), (2 * a, 2 * b), angle)).astype(np.int32)
            cv2.fillConvexPoly(shadow_layer, box, (30, 30, 30))
            cv2.addWeighted(shadow_layer, 0.25, img, 0.75, 0, img)
            box = cv2.boxPoints(((cx, cy), (2 * a, 2 * b), angle)).astype(np.int32)
            cv2.fillConvexPoly(img, box, color)
            border_c = tuple(max(0, c - 40) for c in color)
            cv2.polylines(img, [box], True, border_c, 2)
            if shape_kind == 1:
                stud_c = tuple(min(255, c + 25) for c in color)
                for sx in (-a // 2, a // 2):
                    for sy in (-b // 3, b // 3):
                        rad = max(4, min(a, b) // 4)
                        px = int(cx + sx * np.cos(np.radians(angle)) - sy * np.sin(np.radians(angle)))
                        py = int(cy + sx * np.sin(np.radians(angle)) + sy * np.cos(np.radians(angle)))
                        cv2.circle(img, (px, py), rad, stud_c, -1)
                        cv2.circle(img, (px, py), rad, border_c, 1)
        elif shape_kind == 2:
            cv2.ellipse(shadow_layer, (cx + shadow_dx, cy + shadow_dy), (a, b), angle, 0, 360, (30, 30, 30), -1)
            cv2.addWeighted(shadow_layer, 0.25, img, 0.75, 0, img)
            cv2.ellipse(img, (cx, cy), (a, b), angle, 0, 360, color, -1)
        else:
            n_pts = int(rng.integers(5, 8))
            ang = np.sort(rng.uniform(0, 2 * np.pi, n_pts))
            rad = rng.uniform(0.6, 1.1, n_pts)
            pts = np.stack([cx + a * rad * np.cos(ang), cy + b * rad * np.sin(ang)], axis=-1).astype(np.int32)
            cv2.fillPoly(shadow_layer, [pts + [shadow_dx, shadow_dy]], (30, 30, 30))
            cv2.addWeighted(shadow_layer, 0.25, img, 0.75, 0, img)
            cv2.fillPoly(img, [pts], color)


def synthetic_background(w, h, rng: np.random.Generator, force_distractors: bool = False):
    """가짜 배경: 단색/그라데이션/질감/체크/흰 트레이/나무 책상 + 레고형·다색 방해 블록"""
    kind = int(rng.integers(6))
    base = rng.integers(0, 256, 3).astype(np.float32)
    if kind == 0:
        img = np.ones((h, w, 3), np.float32) * base
    elif kind == 1:
        other = rng.integers(0, 256, 3).astype(np.float32)
        t = np.linspace(0, 1, w if rng.random() < 0.5 else h, dtype=np.float32)
        t = t[None, :, None] if len(t) == w else t[:, None, None]
        img = np.broadcast_to(base * (1 - t) + other * t, (h, w, 3)).copy()
    elif kind == 2:
        small = rng.integers(0, 256, (h // 16 + 1, w // 16 + 1, 3)).astype(np.uint8)
        img = cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC).astype(np.float32)
        img = img * 0.5 + base * 0.5
    elif kind == 3:  # 흰 스티로폼 트레이 + 검은 테두리 선 모방
        tone = float(rng.uniform(215, 248))
        img = np.ones((h, w, 3), np.float32) * tone
        img = img + rng.normal(0, 5, img.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        m = int(rng.integers(w // 12, w // 4))
        cv2.rectangle(img, (m, m), (w - m, h - m), (40, 40, 40), int(rng.integers(1, 4)))
        img = img.astype(np.float32)
    elif kind == 4:  # 나무 책상 톤
        wood = np.array([rng.uniform(135, 165), rng.uniform(165, 195), rng.uniform(180, 215)], np.float32)
        streaks = rng.normal(0, 8, (1, w, 1)).astype(np.float32)
        img = np.ones((h, w, 3), np.float32) * wood + streaks
    else:  # 체크/줄무늬 이상한 패턴
        c1 = rng.integers(0, 256, 3).astype(np.float32)
        c2 = rng.integers(0, 256, 3).astype(np.float32)
        cell = int(rng.integers(24, 72))
        yy, xx = np.mgrid[0:h, 0:w]
        mask = ((xx // cell) + (yy // cell)) % 2 == 0
        img = np.where(mask[:, :, None], c1, c2)
    img = img + rng.normal(0, 6, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    min_n = 1 if force_distractors else 0
    _draw_distractors(img, rng, min_n=min_n, max_n=5)
    return img


def fit_background(bg_bgr, w, h, rng: np.random.Generator):
    """배경 사진을 (w,h) 크기로 랜덤하게 잘라/늘려 맞춤"""
    bh, bw = bg_bgr.shape[:2]
    s = max(w / bw, h / bh) * rng.uniform(1.0, 1.4)
    bg = cv2.resize(bg_bgr, (int(np.ceil(bw * s)), int(np.ceil(bh * s))))
    y0 = int(rng.integers(0, bg.shape[0] - h + 1))
    x0 = int(rng.integers(0, bg.shape[1] - w + 1))
    bg = bg[y0:y0 + h, x0:x0 + w]
    if rng.random() < 0.5:
        bg = bg[:, ::-1]
    return np.ascontiguousarray(bg)


def paste_objects(src_bgr, objects, bg_bgr, rng: np.random.Generator):
    """
    src 사진의 물체들(폴리곤 영역)만 오려서 bg 위에 붙입니다.
    여러 물체는 서로의 배치를 유지한 채 한 덩어리로 옮겨요 (겹침 관계가 안 깨지게).
    """
    h, w = bg_bgr.shape[:2]
    sh, sw = src_bgr.shape[:2]
    if (sw, sh) != (w, h):
        bg_bgr = cv2.resize(bg_bgr, (sw, sh))
        h, w = sh, sw

    mask = np.zeros((h, w), np.uint8)
    for _, pts in objects:
        cv2.fillPoly(mask, [np.round(pts).astype(np.int32)], 255)
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
    cw, ch = x1 - x0, y1 - y0

    # 크기: 0.6~1.4배 (카메라 거리 변화). 화면을 넘지 않게 제한
    s = rng.uniform(0.6, 1.4)
    s = min(s, 0.95 * w / cw, 0.95 * h / ch)
    nw, nh = max(2, int(cw * s)), max(2, int(ch * s))
    crop = cv2.resize(src_bgr[y0:y1, x0:x1], (nw, nh), interpolation=cv2.INTER_LINEAR)
    cmask = cv2.resize(mask[y0:y1, x0:x1], (nw, nh), interpolation=cv2.INTER_LINEAR)

    # 경계를 살짝 부드럽게 (오려 붙인 티가 덜 나게; 너무 크면 마스크 경계가 흐려짐)
    alpha = cv2.GaussianBlur(cmask, (3, 3), 0).astype(np.float32)[..., None] / 255.0

    px = int(rng.integers(0, w - nw + 1))
    py = int(rng.integers(0, h - nh + 1))
    out = bg_bgr.copy()
    roi = out[py:py + nh, px:px + nw].astype(np.float32)
    out[py:py + nh, px:px + nw] = (crop * alpha + roi * (1 - alpha)).astype(np.uint8)

    new_objs = []
    for cls, pts in objects:
        q = pts.copy()
        q[:, 0] = (q[:, 0] - x0) * (nw / cw) + px
        q[:, 1] = (q[:, 1] - y0) * (nh / ch) + py
        new_objs.append((cls, q))
    return out, new_objs


# =============================================================================
# 9. 메인
# =============================================================================
def to_gray3(bgr: np.ndarray) -> np.ndarray:
    """3채널 BGR 이미지를 3채널 Grayscale(BGR)로 변환합니다."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def copy_pair(img: Path, lbl: Path, out_dir: Path, split: str, gray: bool = False):
    (out_dir / split / "images").mkdir(parents=True, exist_ok=True)
    (out_dir / split / "labels").mkdir(parents=True, exist_ok=True)
    dst_img = out_dir / split / "images" / img.name
    if gray:
        bgr = cv2.imread(str(img))
        if bgr is not None:
            cv2.imwrite(str(dst_img), to_gray3(bgr))
        else:
            shutil.copy2(img, dst_img)
    else:
        shutil.copy2(img, dst_img)
    dst = out_dir / split / "labels" / f"{img.stem}.txt"
    if lbl.exists():
        shutil.copy2(lbl, dst)
    else:
        dst.write_text("")


def main():
    ap = argparse.ArgumentParser(description="세그멘테이션 데이터셋 증강 (과적합 줄이기 버전)")
    ap.add_argument("--data", required=True, help="데이터셋 폴더 (train/ valid/ test/ 가 있는 곳)")
    ap.add_argument("--out", default=None, help="결과 폴더 (기본: <data>_aug)")
    ap.add_argument("--n", type=int, default=2,
                    help="train 원본 1장당 만들 '살짝 변형' 사진 수 (기본 2; 많으면 같은 사진을 외워요)")
    ap.add_argument("--bg-dir", action="append", default=[],
                    help="찾을 물체가 없는 배경 사진 폴더 (여러 번 지정 가능). "
                         "실제 RealSense 로 사물함/책상/다른 물건을 찍은 사진을 강력 추천")
    ap.add_argument("--paste", type=int, default=2,
                    help="train 원본 1장당 '물체를 다른 배경에 붙인' 사진 수 (기본 2, 0 = 끔)")
    ap.add_argument("--bg-val-ratio", type=float, default=0.2,
                    help="배경 사진 중 valid 로 보낼 비율 (잘못 잡는지 점수에 반영됨, 기본 0.2)")
    ap.add_argument("--keep-split", action="store_true",
                    help="원래 train/valid/test 나눔을 그대로 사용 (기본은 장면 단위로 다시 나눔)")
    ap.add_argument("--split", type=float, nargs=3, default=(0.75, 0.15, 0.10),
                    metavar=("TRAIN", "VAL", "TEST"), help="다시 나눌 비율 (기본 0.75 0.15 0.10)")
    ap.add_argument("--min-area", type=float, default=0.002,
                    help="사진 넓이 대비 이 비율보다 작아진 폴리곤은 버림 (기본 0.002 = 0.2%%)")
    ap.add_argument("--min-visible", type=float, default=0.5,
                    help="원래 넓이의 이 비율보다 적게 보이면 버림 (기본 0.5 = 절반)")
    ap.add_argument("--preview", action="store_true", help="확인용 그림을 preview/ 폴더에 저장")
    ap.add_argument("--gray", action="store_true", help="모든 이미지를 3채널 Grayscale(흑백)로 변환")
    ap.add_argument("--gray-prob", type=float, default=0.0,
                    help="증강 시 확률적으로 흑백(ToGray) 변환할 비율 (추천 0.2, --gray 미사용 시)")
    ap.add_argument("--synth-neg", type=int, default=0,
                    help="합성 Hard Negative(이상한 배경 + 레고형/다색 방해 블록, 빈 라벨) 생성 장수 (추천 250)")
    ap.add_argument("--collage", type=int, default=0,
                    help="서로 다른 사진의 물체 2~4개를 한 장의 배경(+방해물) 위에 합친 멀티-오브젝트 이미지 장수 (추천 300)")
    ap.add_argument("--seed", type=int, default=42, help="랜덤 시드 (같으면 같은 결과)")
    args = ap.parse_args()

    data_dir = Path(args.data).resolve()
    if not (data_dir / "train" / "images").exists():
        sys.exit(f"[오류] {data_dir}/train/images 폴더가 없어요. --data 경로를 확인하세요.")
    out_dir = Path(args.out).resolve() if args.out else data_dir.with_name(data_dir.name + "_aug")
    if out_dir.exists():
        sys.exit(f"[오류] {out_dir} 가 이미 있어요. 지우거나 --out 으로 다른 이름을 주세요.")

    rng = np.random.default_rng(args.seed)
    names = read_class_names(data_dir / "data.yaml")
    backgrounds = load_backgrounds(args.bg_dir)

    # --- (1) split 정하기 + 원본 복사 (원본 폴더는 건드리지 않음) ---
    pairs = collect_all(data_dir)
    splits = keep_split(pairs) if args.keep_split else resplit(pairs, args.split, args.seed)
    for split, items in splits.items():
        for img, lbl in items:
            copy_pair(img, lbl, out_dir, split, gray=args.gray)
    if not args.keep_split:
        tr = {scene_key(i.stem) for i, _ in splits["train"]}
        leak = sum(scene_key(i.stem) in tr for s in ("valid", "test") for i, _ in splits[s])
        print(f"장면 단위로 다시 나눔 → train {len(splits['train'])} / valid {len(splits['valid'])} "
              f"/ test {len(splits['test'])}  (train 과 겹치는 valid/test 장면: {leak}개)")

    # --- (2) 배경 사진: 라벨 없는 음성 샘플로 추가 ---
    bg_order = list(rng.permutation(len(backgrounds))) if backgrounds else []
    n_bg_val = int(len(bg_order) * args.bg_val_ratio)
    bg_train = [backgrounds[i] for i in bg_order[n_bg_val:]]
    for k, i in enumerate(bg_order):
        split = "valid" if k < n_bg_val else "train"
        p = backgrounds[i]
        stem = f"bg{k:04d}_{p.stem}"      # 다른 폴더의 같은 이름과 안 겹치게
        dst_bg = out_dir / split / "images" / f"{stem}{p.suffix}"
        if args.gray:
            bg_img = cv2.imread(str(p))
            if bg_img is not None:
                cv2.imwrite(str(dst_bg), to_gray3(bg_img))
            else:
                shutil.copy2(p, dst_bg)
        else:
            shutil.copy2(p, dst_bg)
        (out_dir / split / "labels" / f"{stem}.txt").write_text("")   # 빈 라벨 = 물체 없음
    if backgrounds:
        print(f"배경 사진 {len(backgrounds)}장 추가 (train {len(bg_train)} / valid {n_bg_val})")
    elif args.paste:
        print("[알림] --bg-dir 이 없어서 붙여넣기는 가짜 배경(단색/질감+도형)으로 합니다.\n"
              "       실제 RealSense 배경 사진을 넣으면 '쓸데없는 물건 인식'이 훨씬 줄어요.")

    # --- (2-2) 합성 Hard Negative (이상한 배경 + 레고형/다색 방해 블록, 빈 라벨) ---
    if args.synth_neg > 0:
        n_sn_val = int(args.synth_neg * args.bg_val_ratio)
        for k in range(args.synth_neg):
            split = "valid" if k < n_sn_val else "train"
            neg_img = synthetic_background(640, 640, rng, force_distractors=True)
            if args.gray or (args.gray_prob > 0 and rng.random() < args.gray_prob):
                neg_img = to_gray3(neg_img)
            stem = f"synthneg_{k:04d}"
            cv2.imwrite(str(out_dir / split / "images" / f"{stem}.jpg"), neg_img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            (out_dir / split / "labels" / f"{stem}.txt").write_text("")
        print(f"합성 Hard Negative {args.synth_neg}장 생성 (train {args.synth_neg - n_sn_val} / valid {n_sn_val})")

    # --- (3) train 원본마다 증강 + 붙여넣기 ---
    img_dir = out_dir / "train" / "images"
    lbl_dir = out_dir / "train" / "labels"
    preview_dir = out_dir / "preview"
    if args.preview:
        preview_dir.mkdir()

    originals = [img_dir / i.name for i, _ in splits["train"]]
    print(f"train 원본 {len(originals)}장 × (변형 {args.n} + 붙여넣기 {args.paste})장을 새로 만듭니다.")

    augs = {}
    made = pasted = removed_total = 0

    def save(stem, bgr, objs, src_bgr, src_objs):
        if args.gray:
            bgr = to_gray3(bgr)
        nh, nw = bgr.shape[:2]
        cv2.imwrite(str(img_dir / f"{stem}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        write_labels(lbl_dir / f"{stem}.txt", objs, nw, nh)
        if args.preview:
            saved = read_labels(lbl_dir / f"{stem}.txt", nw, nh)
            vis = side_by_side(draw_polygons(src_bgr, src_objs, names),
                               draw_polygons(bgr, saved, names))
            cv2.imwrite(str(preview_dir / f"{stem}.jpg"), vis)

    for i, img_path in enumerate(originals, 1):
        img_bgr = cv2.imread(str(img_path))
        if img_bgr is None:
            print(f"  [건너뜀] 읽을 수 없는 사진: {img_path.name}")
            continue
        h, w = img_bgr.shape[:2]
        objects = read_labels(lbl_dir / f"{img_path.stem}.txt", w, h)
        if (w, h) not in augs:
            augs[(w, h)] = build_augmentation(w, h, args.seed + len(augs), gray_prob=0.0 if args.gray else args.gray_prob)
        aug = augs[(w, h)]

        def augment(bgr, objs):
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            for _ in range(5):      # 물체가 전부 화면 밖으로 나가면 다시 뽑기
                new_rgb, new_objs, removed = augment_one(
                    rgb, objs, aug, args.min_area, args.min_visible)
                if not objs or new_objs:
                    break
            return cv2.cvtColor(new_rgb, cv2.COLOR_RGB2BGR), new_objs, removed

        # (3-1) 살짝 변형
        for k in range(1, args.n + 1):
            new_bgr, new_objs, removed = augment(img_bgr, objects)
            removed_total += removed
            save(f"{img_path.stem}_aug{k}", new_bgr, new_objs, img_bgr, objects)
            made += 1

        # (3-2) 다른 배경에 붙이기 → 그 위에 살짝 변형까지
        if objects:
            for k in range(1, args.paste + 1):
                if bg_train and rng.random() < 0.55:
                    bg = cv2.imread(str(bg_train[int(rng.integers(len(bg_train)))]))
                    bg = fit_background(bg, w, h, rng) if bg is not None else None
                    if bg is not None and rng.random() < 0.4:
                        _draw_distractors(bg, rng, min_n=1, max_n=3)
                else:
                    bg = None
                if bg is None:
                    bg = synthetic_background(w, h, rng, force_distractors=(rng.random() < 0.7))
                res = paste_objects(img_bgr, objects, bg, rng)
                if res is None:
                    continue
                new_bgr, new_objs, removed = augment(*res)
                removed_total += removed
                save(f"{img_path.stem}_paste{k}", new_bgr, new_objs, img_bgr, objects)
                pasted += 1

        if i % 50 == 0 or i == len(originals):
            print(f"  진행 {i}/{len(originals)}")

    # --- (4) 여러 사진에서 물체 2~4개를 뽑아 한 장의 배경(+방해물)에 합치기 (멀티-오브젝트 콜라주) ---
    collaged = 0
    if args.collage > 0:
        pool = []
        for img_path in originals:
            im = cv2.imread(str(img_path))
            if im is None:
                continue
            ih, iw = im.shape[:2]
            objs = read_labels(lbl_dir / f"{img_path.stem}.txt", iw, ih)
            for cls, pts in objs:
                pool.append((img_path, cls, pts, iw, ih))
        if pool:
            print(f"멀티-오브젝트 콜라주 {args.collage}장을 생성합니다 (후보 인스턴스 {len(pool)}개).")
            cw, ch = 640, 640
            aug_c = build_augmentation(cw, ch, args.seed + 999, gray_prob=0.0 if args.gray else args.gray_prob)
            img_cache = {}

            def get_img(p):
                if p not in img_cache:
                    if len(img_cache) > 64:
                        img_cache.clear()
                    img_cache[p] = cv2.imread(str(p))
                return img_cache[p]

            for k in range(args.collage):
                if bg_train and rng.random() < 0.5:
                    bg = cv2.imread(str(bg_train[int(rng.integers(len(bg_train)))]))
                    bg = fit_background(bg, cw, ch, rng) if bg is not None else None
                    if bg is not None and rng.random() < 0.45:
                        _draw_distractors(bg, rng, min_n=1, max_n=3)
                else:
                    bg = None
                if bg is None:
                    bg = synthetic_background(cw, ch, rng, force_distractors=(rng.random() < 0.7))
                canvas = bg.copy()
                occupied = np.zeros((ch, cw), np.uint8)
                placed_objs = []
                n_pick = int(rng.integers(2, 5))
                for _ in range(n_pick):
                    src_p, cls, pts, sw, sh = pool[int(rng.integers(len(pool)))]
                    src_im = get_img(src_p)
                    if src_im is None:
                        continue
                    xs, ys = pts[:, 0], pts[:, 1]
                    x0, y0 = max(0, int(xs.min()) - 2), max(0, int(ys.min()) - 2)
                    x1, y1 = min(sw, int(xs.max()) + 3), min(sh, int(ys.max()) + 3)
                    bw, bh = x1 - x0, y1 - y0
                    if bw < 12 or bh < 12:
                        continue
                    crop = src_im[y0:y1, x0:x1]
                    local = pts - np.array([x0, y0], dtype=np.float32)
                    mask = np.zeros((bh, bw), np.uint8)
                    cv2.fillPoly(mask, [np.round(local).astype(np.int32)], 255)
                    # 크기·각도 랜덤 변환
                    sc = float(rng.uniform(0.55, 1.15))
                    max_sc = min((cw * 0.42) / max(1, bw), (ch * 0.42) / max(1, bh))
                    sc = min(sc, max_sc)
                    nw, nh = max(12, int(round(bw * sc))), max(12, int(round(bh * sc)))
                    if nw >= cw - 10 or nh >= ch - 10:
                        continue
                    crop_r = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_AREA)
                    mask_r = cv2.resize(mask, (nw, nh), interpolation=cv2.INTER_NEAREST)
                    local_r = local * np.array([nw / bw, nh / bh], dtype=np.float32)
                    # 겹치지 않는 위치 최대 15회 시도
                    placed = False
                    for _try in range(15):
                        px = int(rng.integers(4, cw - nw - 4))
                        py = int(rng.integers(4, ch - nh - 4))
                        if np.any((occupied[py:py + nh, px:px + nw] > 0) & (mask_r > 0)):
                            continue
                        alpha = cv2.GaussianBlur(mask_r, (3, 3), 0).astype(np.float32)[..., None] / 255.0
                        roi = canvas[py:py + nh, px:px + nw].astype(np.float32)
                        canvas[py:py + nh, px:px + nw] = (crop_r * alpha + roi * (1 - alpha)).astype(np.uint8)
                        occupied[py:py + nh, px:px + nw] = np.maximum(occupied[py:py + nh, px:px + nw], mask_r)
                        q = local_r + np.array([px, py], dtype=np.float32)
                        placed_objs.append((cls, q))
                        placed = True
                        break
                    if not placed:
                        continue
                if not placed_objs:
                    continue
                rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
                new_rgb, new_objs, removed = augment_one(rgb, placed_objs, aug_c, args.min_area, args.min_visible)
                if not new_objs:
                    continue
                removed_total += removed
                new_bgr = cv2.cvtColor(new_rgb, cv2.COLOR_RGB2BGR)
                if args.gray:
                    new_bgr = to_gray3(new_bgr)
                stem = f"collage_{k:04d}"
                cv2.imwrite(str(img_dir / f"{stem}.jpg"), new_bgr, [cv2.IMWRITE_JPEG_QUALITY, 94])
                write_labels(lbl_dir / f"{stem}.txt", new_objs, cw, ch)
                collaged += 1
            print(f"  콜라주 완료: {collaged}장")

    write_data_yaml(out_dir, names)

    def count(split):
        d = out_dir / split / "images"
        return len(list(d.iterdir())) if d.exists() else 0

    print("\n========== 완료 ==========")
    print(f"새로 만든 사진: 변형 {made}장 + 붙여넣기 {pasted}장")
    print(f"화면 밖으로 나가거나 너무 작아서 뺀 폴리곤: {removed_total}개")
    print(f"train {count('train')}장 / valid {count('valid')}장 / test {count('test')}장")
    print(f"학습할 때 쓸 파일: {out_dir / 'data.yaml'}")
    if args.preview:
        print(f"확인용 그림: {preview_dir}  (왼쪽 원본 | 오른쪽 증강)")


if __name__ == "__main__":
    main()
