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

[사용법]
  python augment_mild.py --data ./card_merged --n 5 --preview

  결과: ./card_merged_aug 폴더가 생기고, 그 안의 data.yaml 로 바로 학습하면 됩니다.
==============================================================================
"""
from __future__ import annotations

import argparse
import shutil
import sys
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
def build_augmentation(img_w: int, img_h: int, seed: int) -> A.Compose:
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
# 7. 메인
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description="카드 세그멘테이션 데이터셋 적당한 증강")
    ap.add_argument("--data", required=True, help="데이터셋 폴더 (train/ valid/ test/ 가 있는 곳)")
    ap.add_argument("--out", default=None, help="결과 폴더 (기본: <data>_aug)")
    ap.add_argument("--n", type=int, default=5, help="train 원본 1장당 만들 증강 사진 수 (기본 5)")
    ap.add_argument("--min-area", type=float, default=0.002,
                    help="사진 넓이 대비 이 비율보다 작아진 폴리곤은 버림 (기본 0.002 = 0.2%%)")
    ap.add_argument("--min-visible", type=float, default=0.5,
                    help="원래 넓이의 이 비율보다 적게 보이면 버림 (기본 0.5 = 절반)")
    ap.add_argument("--preview", action="store_true", help="확인용 그림을 preview/ 폴더에 저장")
    ap.add_argument("--seed", type=int, default=42, help="랜덤 시드 (같으면 같은 결과)")
    args = ap.parse_args()

    data_dir = Path(args.data).resolve()
    if not (data_dir / "train" / "images").exists():
        sys.exit(f"[오류] {data_dir}/train/images 폴더가 없어요. --data 경로를 확인하세요.")

    # --- (1) 원본을 통째로 새 폴더에 복사 (원본 보호) ---
    out_dir = Path(args.out).resolve() if args.out else data_dir.with_name(data_dir.name + "_aug")
    if out_dir.exists():
        sys.exit(f"[오류] {out_dir} 가 이미 있어요. 지우거나 --out 으로 다른 이름을 주세요.")
    shutil.copytree(data_dir, out_dir)
    print(f"원본 복사 완료 → {out_dir}")

    names = read_class_names(data_dir / "data.yaml")
    img_dir = out_dir / "train" / "images"
    lbl_dir = out_dir / "train" / "labels"
    lbl_dir.mkdir(parents=True, exist_ok=True)
    preview_dir = out_dir / "preview"
    if args.preview:
        preview_dir.mkdir()

    originals = sorted(p for p in img_dir.iterdir() if p.suffix.lower() in IMG_EXTS)
    print(f"train 원본 {len(originals)}장 × {args.n} = {len(originals) * args.n}장을 새로 만듭니다.")

    augs = {}           # 사진 크기별로 증강 레시피를 하나씩 만들어 재사용
    made = removed_total = 0

    for i, img_path in enumerate(originals, 1):
        img_bgr = cv2.imread(str(img_path))          # OpenCV는 BGR 순서로 읽어요
        if img_bgr is None:
            print(f"  [건너뜀] 읽을 수 없는 사진: {img_path.name}")
            continue
        h, w = img_bgr.shape[:2]
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)   # albumentations는 RGB 기준
        objects = read_labels(lbl_dir / f"{img_path.stem}.txt", w, h)

        if (w, h) not in augs:
            augs[(w, h)] = build_augmentation(w, h, args.seed + len(augs))
        aug = augs[(w, h)]

        for k in range(1, args.n + 1):
            # 카드가 전부 화면 밖으로 나가 버린 결과면 최대 5번까지 다시 뽑기
            for _ in range(5):
                new_rgb, new_objs, removed = augment_one(
                    img_rgb, objects, aug, args.min_area, args.min_visible)
                if not objects or new_objs:
                    break
            removed_total += removed

            # 저장: 원본이름_aug1.jpg, 원본이름_aug1.txt ...
            stem = f"{img_path.stem}_aug{k}"
            new_bgr = cv2.cvtColor(new_rgb, cv2.COLOR_RGB2BGR)
            nh, nw = new_bgr.shape[:2]
            cv2.imwrite(str(img_dir / f"{stem}.jpg"), new_bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            write_labels(lbl_dir / f"{stem}.txt", new_objs, nw, nh)
            made += 1

            if args.preview:
                # 방금 저장한 txt 를 다시 읽어서 그림 → 파일 내용이 진짜 맞는지 확인하는 효과
                saved = read_labels(lbl_dir / f"{stem}.txt", nw, nh)
                vis = side_by_side(draw_polygons(img_bgr, objects, names),
                                   draw_polygons(new_bgr, saved, names))
                cv2.imwrite(str(preview_dir / f"{stem}.jpg"), vis)

        if i % 10 == 0 or i == len(originals):
            print(f"  진행 {i}/{len(originals)}")

    write_data_yaml(out_dir, names)

    # --- 결과 요약 ---
    def count(split):
        d = out_dir / split / "images"
        return len(list(d.iterdir())) if d.exists() else 0

    print("\n========== 완료 ==========")
    print(f"새로 만든 사진: {made}장")
    print(f"화면 밖으로 나가거나 너무 작아서 뺀 폴리곤: {removed_total}개")
    print(f"train {count('train')}장 / valid {count('valid')}장 / test {count('test')}장")
    print(f"학습할 때 쓸 파일: {out_dir / 'data.yaml'}")
    if args.preview:
        print(f"확인용 그림: {preview_dir}  (왼쪽 원본 | 오른쪽 증강)")


if __name__ == "__main__":
    main()
