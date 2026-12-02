"""반환 관측의 RGB·깊이·물품/바닥 비교 자료를 저장한다. 동작 목표에는 영향을 주지 않는다."""

from datetime import datetime, timezone
import json
from pathlib import Path

import cv2
import numpy as np


CAPTURE_ROOT = Path(__file__).resolve().parents[1] / "runtime/tests/depth_captures"


def depth_stats(mask, depth, intr, flange, calibration, transform):
    selected = mask.astype(bool)
    valid = selected & np.isfinite(depth) & (depth > 0)
    count = int(valid.sum())
    result = dict(pixels=int(selected.sum()), valid_pixels=count,
                  valid_fraction=count / max(1, int(selected.sum())))
    if not count:
        return result
    rows, cols = np.nonzero(valid)
    z = depth[valid].astype(float)
    camera = np.column_stack(((cols - intr.cx) / intr.fx * z, (rows - intr.cy) / intr.fy * z, z))
    base = np.asarray(transform(camera, flange, calibration), dtype=float)
    usable = np.isfinite(base).all(axis=1)
    if not usable.any():
        return result
    result.update(camera_depth_p10_p50_p90_mm=np.percentile(z, [10, 50, 90]).tolist(),
                  base_z_p10_p50_p90_mm=np.percentile(base[usable, 2], [10, 50, 90]).tolist())
    return result


def save_depth_capture(captures, items, floor, calibration, transform, *, error=None, tcp=None, root=None):
    if not captures:
        print("[깊이 자료] 확보한 프레임이 없어 저장하지 못했습니다.", flush=True)
        return None
    folder = Path(root if root is not None else CAPTURE_ROOT) / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder.mkdir(parents=True, exist_ok=False)
    metadata = dict(reference_frame="BASE", position_unit="mm", error=error, actual_tcp_after_scan=tcp,
                    floor=floor, calibration=np.asarray(calibration).tolist(), frames=[],
                    stable_items=[dict(label=d.label, base_xyz_mm=list(d.xyz), width_mm=d.width_mm,
                                       short_axis_deg=d.short_axis_deg, axis_period_deg=d.axis_period_deg) for d in items],
                    note="주변 바닥 통계는 물품 마스크 바깥 고리의 깊이입니다. 바닥 판정이나 이동 보정에 자동 적용하지 않습니다.")
    for index, capture in enumerate(captures, 1):
        image, depth, intr = capture["image"], capture["depth"], capture["intr"]
        detections = capture.get("detections", [])
        roi = np.zeros(depth.shape, np.uint8)
        if np.asarray(floor.get("pixels", [])).shape == (4, 2):
            cv2.fillPoly(roi, [np.asarray(floor["pixels"], dtype=np.int32)], 1)
        else:
            roi[:] = 1
        all_items = np.zeros_like(roi)
        for detected in detections:
            all_items[detected["mask"] > 0] = 1
        background = roi.astype(bool) & ~(cv2.dilate(all_items, np.ones((11, 11), np.uint8)) > 0)
        frame = dict(index=index, flange_base_mm_deg=list(capture["flange"]),
                     read_completed_unix_s=capture.get("read_completed_unix_s"),
                     intrinsics=dict(fx=intr.fx, fy=intr.fy, cx=intr.cx, cy=intr.cy),
                     floor_roi=depth_stats(background, depth, intr, capture["flange"], calibration, transform), items=[])
        overlay = image.copy()
        roi_contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(overlay, roi_contours, -1, (255, 255, 0), 2)
        arrays = dict(depth_mm=np.asarray(depth, dtype=np.float32), roi=roi, flange=np.asarray(capture["flange"]),
                      intrinsics=np.array([intr.fx, intr.fy, intr.cx, intr.cy]))
        for number, detected in enumerate(detections):
            mask = (detected["mask"] > 0).astype(np.uint8)
            inner = cv2.erode(mask, np.ones((5, 5), np.uint8))
            if not inner.any():
                inner = mask
            # Git의 depth_grasp_sequence.estimate_floor_z와 같은 45/11픽셀 고리.
            ring = ((cv2.dilate(mask, np.ones((45, 45), np.uint8)) > 0)
                    & ~(cv2.dilate(mask, np.ones((11, 11), np.uint8)) > 0)
                    & background)
            surface = depth_stats(inner, depth, intr, capture["flange"], calibration, transform)
            surrounding = depth_stats(ring, depth, intr, capture["flange"], calibration, transform)
            item = {key: value for key, value in detected.items() if key != "mask"}
            item.update(surface=surface, surrounding_floor=surrounding)
            if "base_z_p10_p50_p90_mm" in surface and "base_z_p10_p50_p90_mm" in surrounding:
                item["surface_minus_ring_median_mm"] = surface["base_z_p10_p50_p90_mm"][1] - surrounding["base_z_p10_p50_p90_mm"][1]
            frame["items"].append(item)
            arrays[f"mask_{number}"] = mask
            arrays[f"floor_ring_{number}"] = ring.astype(np.uint8)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            color = (0, 255, 0) if detected.get("status") == "usable" else (0, 0, 255)
            cv2.drawContours(overlay, contours, -1, color, 2)
            rings, _ = cv2.findContours(ring.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(overlay, rings, -1, (255, 100, 0), 1)
            if contours:
                x, y, _, _ = cv2.boundingRect(max(contours, key=cv2.contourArea))
                text = f"{detected['label']} {detected.get('confidence', 0):.2f}"
                if "base_z_p10_p50_p90_mm" in surface:
                    text += f" Z={surface['base_z_p10_p50_p90_mm'][1]:.1f}mm"
                cv2.putText(overlay, text, (x, max(15, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1)
        for name, pixels in (("rgb", image), ("annotated", overlay)):
            if not cv2.imwrite(str(folder / f"frame_{index:02d}_{name}.png"), pixels):
                raise OSError("카메라 이미지 저장에 실패했습니다.")
        np.savez_compressed(folder / f"frame_{index:02d}_depth.npz", **arrays)
        metadata["frames"].append(frame)
    (folder / "summary.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[깊이 자료 저장] {folder} · RGB/마스크/원시 깊이/물품·주변 바닥 통계 {len(captures)}프레임", flush=True)
    return folder
