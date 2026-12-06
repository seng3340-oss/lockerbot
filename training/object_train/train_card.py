#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
 train_card.py : 증강한 카드 데이터셋(soeun_card_aug)으로 YOLOv11 세그멘테이션 학습
==============================================================================

[하는 일]
  1) GPU가 잡히는지 확인합니다.
  2) data.yaml 경로를 정리합니다 (zip을 어디에 풀어도 동작하게).
  3) yolo11n-seg.pt 로 100 epoch 학습합니다.
  4) 학습이 끝나면 best.pt 로 test 데이터를 평가합니다 (박스 + 마스크 점수).
  5) train_visualize/train_viz.py 가 있으면 학습 곡선, PR 곡선 등 그림까지 만듭니다.

[사용법]  (soeun_card_aug 폴더가 있는 곳에서)
  python train_card.py
  python train_card.py --data ./soeun_card_aug/data.yaml --epochs 100 --batch 16

[결과 위치]
  runs/segment/<name>/weights/best.pt   ← 가장 성능 좋았던 모델 (RealSense 테스트에 이것을 사용)
  runs/segment/<name>/results.csv       ← epoch 별 loss / 점수 기록
  runs/segment/<name>/test_metrics.json ← test 점수
  runs/segment/<name>/viz/              ← 시각화 그림 (train_viz.py 가 있을 때)

[물체(dummy_object) 학습 추천]
  python augment_mild.py --data ./dummy_object --out ./dummy_object_aug_v2 --bg-dir ./bg_images
  python train_card.py --data ./dummy_object_aug_v2/data.yaml --name dummy_object_v2 \
      --epochs 80 --patience 20 --fliplr 0.5 --degrees 10 --scale 0.5 --mosaic 1.0 --copy-paste 0.3

[증강 관련 중요 포인트]
  데이터는 이미 augment_mild.py 로 회전/원근/블러/노이즈/반사광을 넣어 둔 상태예요.
  그래서 YOLO가 학습 중에 추가로 하는 증강은 "약하게" 맞췄습니다.
  (두 번 세게 증강하면 실제와 너무 다른 사진이 돼서, 원본이 적은 지금은 오히려 손해예요.)
==============================================================================
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent


# =============================================================================
# 1. GPU 확인
# =============================================================================
def check_gpu(device: str, allow_cpu: bool) -> str:
    """
    GPU를 쓸 수 있는지 확인하고, YOLO에 넘길 device 값을 돌려줍니다.
      - GPU 있음 → "0" (첫 번째 GPU)
      - GPU 없음 → allow_cpu 면 "cpu", 아니면 멈춤 (CPU로 100 epoch는 몇 시간 걸려요)
    """
    import torch

    if device != "cpu" and torch.cuda.is_available():
        name = torch.cuda.get_device_name(0)
        mem = torch.cuda.get_device_properties(0).total_memory / 1024 ** 3
        print(f"[GPU] {name} ({mem:.1f} GB) 사용")
        return device

    if device == "cpu" or allow_cpu:
        print("[경고] GPU 없이 CPU로 학습합니다. 아주 느려요.")
        return "cpu"

    sys.exit(
        "[오류] GPU를 찾지 못했어요.\n"
        "  - 터미널에서 nvidia-smi 가 GPU를 보여 주는지 확인하세요.\n"
        "  - 도커라면 docker run 에 --gpus all 을 붙였는지 확인하세요.\n"
        "  - python -c \"import torch; print(torch.cuda.is_available())\" 가 True 여야 해요.\n"
        "  그래도 CPU로 돌리고 싶으면 --allow-cpu 를 붙이세요."
    )


# =============================================================================
# 2. data.yaml 정리
# =============================================================================
def prepare_data_yaml(data_yaml: Path) -> Path:
    """
    YOLO는 data.yaml 의 path 가 없거나 상대경로면 엉뚱한 폴더(~/datasets 등)에서 사진을 찾기도 해요.
    그래서 data.yaml 이 있는 폴더의 "절대경로"를 path 로 넣은 사본(data_abs.yaml)을 만들어 씁니다.
    원래 data.yaml 은 건드리지 않아요.
    """
    data_yaml = data_yaml.resolve()
    if not data_yaml.exists():
        sys.exit(f"[오류] {data_yaml} 이 없어요. --data 경로를 확인하세요.")

    cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8")) or {}
    root = data_yaml.parent
    cfg["path"] = str(root)          # 이 폴더 기준으로 train/images 등을 찾게 함

    # 폴더가 실제로 있는지 미리 확인 (학습 시작 후에 에러 나는 것보다 친절하게)
    for key in ("train", "val"):
        if not cfg.get(key) or not (root / cfg[key]).exists():
            sys.exit(f"[오류] data.yaml 의 {key}: {cfg.get(key)} 폴더를 {root} 안에서 찾지 못했어요.")
    if cfg.get("test") and not (root / cfg["test"]).exists():
        print(f"[알림] test 폴더({cfg['test']})가 없어서 test 평가는 건너뜁니다.")
        cfg.pop("test")

    out = root / "data_abs.yaml"
    out.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")

    def n_imgs(rel):
        return sum(1 for p in (root / rel).iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"})

    print(f"[데이터] train {n_imgs(cfg['train'])}장 / val {n_imgs(cfg['val'])}장"
          + (f" / test {n_imgs(cfg['test'])}장" if cfg.get("test") else ""))
    print(f"[데이터] 클래스: {cfg.get('names')}")
    return out


# =============================================================================
# 3. 학습
# =============================================================================
def train(args, data_yaml: Path, device: str):
    from ultralytics import YOLO

    # 사전학습(COCO) 가중치에서 시작 → 사진이 적어도 빨리, 잘 배웁니다.
    # 파일이 없으면 ultralytics가 자동으로 다운로드해요.
    model = YOLO(args.model)

    results = model.train(
        data=str(data_yaml),
        epochs=args.epochs,        # 전체 데이터를 몇 바퀴 볼지 (100)
        imgsz=args.imgsz,          # 학습 사진 크기. 원본이 432px 이라 640이면 충분
        batch=args.batch,          # 한 번에 보는 사진 수. GPU 메모리 부족하면 8로 줄이기
        device=device,
        project=str(Path(args.project).resolve()),  # 절대경로로 (상대경로면 runs/segment 가 두 번 붙는 문제 방지)
        name=args.name,
        exist_ok=False,            # 같은 이름이 있으면 name2, name3 ... 으로 새로 만듦
        patience=args.patience,    # val 점수가 이만큼 epoch 동안 안 오르면 조기 종료
        seed=0,
        workers=args.workers,      # 사진 읽는 일꾼 수. 도커에서 에러 나면 0~2로
        plots=True,                # 학습 곡선, 예측 예시 그림 저장

        # ---- YOLO 자체 증강 ----
        hsv_h=0.0 if args.gray else args.hsv_h,
        hsv_s=0.0 if args.gray else args.hsv_s,
        hsv_v=0.4 if args.gray else args.hsv_v,
        degrees=args.degrees,
        translate=args.translate,
        scale=args.scale,
        shear=0.0,
        perspective=0.0,
        fliplr=args.fliplr,
        flipud=args.flipud,
        mosaic=args.mosaic,
        close_mosaic=args.close_mosaic,
        mixup=args.mixup,
        copy_paste=args.copy_paste,
        erasing=args.erasing,
        cos_lr=args.cos_lr,
        weight_decay=args.weight_decay,
    )
    save_dir = Path(results.save_dir) if results is not None else Path(model.trainer.save_dir)
    return save_dir


# =============================================================================
# 4. test 평가
# =============================================================================
def evaluate_test(best_pt: Path, data_yaml: Path, device: str, imgsz: int, save_dir: Path):
    """best.pt 로 test 를 평가합니다. 세그멘테이션은 박스(box) 점수와 마스크(mask) 점수가 따로 나와요."""
    from ultralytics import YOLO

    cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    if not cfg.get("test"):
        return None

    model = YOLO(str(best_pt))
    r = model.val(data=str(data_yaml), split="test", imgsz=imgsz, device=device,
                  project=str(save_dir), name="test_eval", exist_ok=True, plots=True)
    metrics = {
        "box":  {"mAP50": float(r.box.map50), "mAP50-95": float(r.box.map),
                 "precision": float(r.box.mp), "recall": float(r.box.mr)},
        "mask": {"mAP50": float(r.seg.map50), "mAP50-95": float(r.seg.map),
                 "precision": float(r.seg.mp), "recall": float(r.seg.mr)},
    }
    (save_dir / "test_metrics.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")

    print("\n========== test 결과 ==========")
    for kind, label in (("box", "박스"), ("mask", "마스크(세그멘테이션)")):
        m = metrics[kind]
        print(f"  {label:14s} mAP50={m['mAP50']:.3f}  mAP50-95={m['mAP50-95']:.3f}  "
              f"P={m['precision']:.3f}  R={m['recall']:.3f}")
    print("  * mAP50 이 1에 가까울수록 좋아요. 마스크 mAP50-95 는 카드 테두리를 얼마나 정확히 따는지 보여 줘요.")
    return metrics


# =============================================================================
# 5. 시각화 (train_visualize/train_viz.py 연동, 없으면 건너뜀)
# =============================================================================
def find_train_viz(viz_dir: str | None):
    """train_viz.py 를 찾아서 import 합니다. 위치 후보: --viz-dir, 같은 폴더, ../train_visualize"""
    candidates = [Path(viz_dir)] if viz_dir else []
    candidates += [HERE, HERE.parent / "train_visualize", Path.cwd() / "train_visualize"]
    for c in candidates:
        if (c / "train_viz.py").exists():
            sys.path.insert(0, str(c.resolve()))
            import train_viz  # noqa: E402
            return train_viz
    return None


def make_visual_report(save_dir: Path, best_pt: Path, data_yaml: Path, device: str, imgsz: int, viz_dir):
    tv = find_train_viz(viz_dir)
    if tv is None:
        print("\n[시각화] train_viz.py 를 못 찾아서 건너뜁니다. "
              "(--viz-dir 로 train_visualize 폴더를 알려 주면 그림을 만들어요)")
        return

    cfg = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    root = Path(cfg["path"])
    out = save_dir / "viz"
    print(f"\n[시각화] 그림을 만드는 중... → {out}")

    try:
        # train / val / test 점수 비교 (train 만 높으면 오버피팅 신호)
        split_metrics = tv.evaluate_splits_ultralytics(
            str(best_pt), str(data_yaml), splits=("train", "val", "test"), imgsz=imgsz, device=device)

        gt_dir = pred_dir = None
        if cfg.get("test"):
            # test 사진을 conf 0.001 로 예측해서 PR 곡선 / confusion matrix 용 txt 를 만듦
            gt_dir = root / Path(cfg["test"]).parent / "labels"
            pred_dir = tv.predict_to_label_dir(str(best_pt), str(root / cfg["test"]),
                                               out / "test_pred_labels", imgsz=imgsz, device=device)

        tv.make_report(out, results_csv=str(save_dir / "results.csv"),
                       gt_dir=str(gt_dir) if gt_dir else None, pred_dir=pred_dir,
                       names=str(data_yaml), split_metrics=split_metrics)
    except Exception as e:  # 시각화가 실패해도 학습 결과(best.pt)는 그대로 남아 있어요
        print(f"[시각화] 실패해서 건너뜁니다: {e}")


# =============================================================================
# 6. 메인
# =============================================================================
def main():
    ap = argparse.ArgumentParser(description="카드 세그멘테이션 YOLOv11 학습")
    ap.add_argument("--data", default="./soeun_card_aug/data.yaml", help="data.yaml 경로")
    ap.add_argument("--model", default="yolo11n-seg.pt",
                    help="시작 모델 (n: 가볍고 빠름 / s: 조금 더 정확, 느림)")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16, help="GPU 메모리 부족(CUDA out of memory)하면 8 또는 4")
    ap.add_argument("--patience", type=int, default=30, help="이만큼 epoch 동안 개선 없으면 조기 종료")
    ap.add_argument("--workers", type=int, default=4, help="도커에서 DataLoader 에러 나면 0~2")
    ap.add_argument("--device", default="0", help="GPU 번호 (기본 0). cpu 로 하려면 cpu")
    ap.add_argument("--allow-cpu", action="store_true", help="GPU가 없어도 CPU로 진행")
    ap.add_argument("--project", default="runs/segment", help="결과 저장 상위 폴더")
    ap.add_argument("--name", default="card", help="이번 학습 이름 (runs/segment/card)")
    # --- YOLO 학습 중 증강 (기본값은 카드 학습용. 물체 학습은 docstring 의 추천값 참고) ---
    ap.add_argument("--fliplr", type=float, default=0.0, help="좌우 뒤집기 확률 (물체 추천 0.5)")
    ap.add_argument("--flipud", type=float, default=0.0, help="상하 뒤집기 확률 (탑뷰 물체 추천 0.5)")
    ap.add_argument("--degrees", type=float, default=0.0, help="회전 각도 범위 (물체 추천 15)")
    ap.add_argument("--translate", type=float, default=0.1, help="위치 이동 범위 (추천 0.2)")
    ap.add_argument("--scale", type=float, default=0.3, help="크기 변화 범위 (물체 추천 0.5)")
    ap.add_argument("--mosaic", type=float, default=0.5, help="mosaic 확률 (물체 추천 1.0)")
    ap.add_argument("--close-mosaic", type=int, default=10, help="마지막 N epoch mosaic 끄기 (추천 15)")
    ap.add_argument("--mixup", type=float, default=0.0, help="mixup 확률 (과신/과적합 방지 추천 0.1)")
    ap.add_argument("--copy-paste", type=float, default=0.0, help="copy-paste 확률 (물체 추천 0.4)")
    ap.add_argument("--erasing", type=float, default=0.0, help="Random Erasing 부분 가림 확률 (과적합 방지 추천 0.25)")
    ap.add_argument("--cos-lr", action="store_true", help="Cosine LR 스케줄러 사용 (추천)")
    ap.add_argument("--weight-decay", type=float, default=0.0005, help="L2 정규화 (추천 0.001)")
    ap.add_argument("--hsv-h", type=float, default=0.005, help="색조 변화 (물체 추천 0.04)")
    ap.add_argument("--hsv-s", type=float, default=0.3, help="채도 변화 (추천 0.4)")
    ap.add_argument("--hsv-v", type=float, default=0.3, help="밝기 변화 (추천 0.4)")
    ap.add_argument("--viz-dir", default=None, help="train_viz.py 가 있는 폴더")
    ap.add_argument("--no-viz", action="store_true", help="시각화 건너뛰기")
    ap.add_argument("--gray", action="store_true", help="Grayscale 데이터셋 학습용 (hsv_h=0, hsv_s=0 적용)")
    args = ap.parse_args()

    device = check_gpu(args.device, args.allow_cpu)
    data_yaml = prepare_data_yaml(Path(args.data))

    print(f"\n[학습 시작] {args.model}, {args.epochs} epoch, imgsz {args.imgsz}, batch {args.batch}\n")
    save_dir = train(args, data_yaml, device)
    best_pt = save_dir / "weights" / "best.pt"
    if not best_pt.exists():
        sys.exit(f"[오류] {best_pt} 가 없어요. 학습 로그를 확인하세요.")

    evaluate_test(best_pt, data_yaml, device, args.imgsz, save_dir)
    if not args.no_viz:
        make_visual_report(save_dir, best_pt, data_yaml, device, args.imgsz, args.viz_dir)

    print("\n========== 끝 ==========")
    print(f"모델: {best_pt}")
    print(f"결과 폴더: {save_dir}")
    print("RealSense 테스트에는 best.pt 를 쓰세요.")


if __name__ == "__main__":
    main()
