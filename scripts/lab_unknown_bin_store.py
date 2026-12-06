"""Lightweight JSON metadata store for unknown objects placed in the unknown-object bin.

Stored alongside the SQLite attendance/item database (``unknown_bin_items.json``) so the strict v1
SQLite schema stays untouched while storing 2D outlines, 3D point clouds, and grasp/placement plans
needed by the admin HMI viewer and future Phase-2 hand-gesture inspection.
"""

from __future__ import annotations

from datetime import datetime
import json
import os
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np


SCHEMA_VERSION = 1
DEFAULT_UNKNOWN_BIN_STORE = Path.home() / ".local/share/lockerbot/unknown_bin_items.json"


def unknown_bin_store_path(db_path=None):
    """Return the unknown-object bin store path next to the SQLite records DB."""
    if db_path is None:
        return DEFAULT_UNKNOWN_BIN_STORE
    return Path(db_path).expanduser().with_name("unknown_bin_items.json")


def extract_outline_and_cloud(points_base, floor_plane, *, max_cloud_points=900):
    """Build object-centred 2D XY outline (mm), downsampled 3D cloud (mm), and dimensions (mm)."""
    pts = np.asarray(points_base, float).reshape(-1, 3)
    if len(pts) == 0:
        return [], [], [0.0, 0.0, 0.0]

    normal, offset = floor_plane
    normal = np.asarray(normal, float)
    xy_center = pts[:, :2].mean(axis=0)
    floor_z = float(-(normal[:2] @ xy_center + float(offset)) / normal[2])

    rel_mm = np.column_stack((
        (pts[:, 0] - xy_center[0]) * 1000.0,
        (pts[:, 1] - xy_center[1]) * 1000.0,
        (pts[:, 2] - floor_z) * 1000.0,
    ))
    dims = [round(float(v), 1) for v in np.ptp(rel_mm, axis=0)]

    # Downsample 3D cloud deterministically so HMI JSON stays fast and responsive.
    if len(rel_mm) > max_cloud_points:
        indices = np.linspace(0, len(rel_mm) - 1, max_cloud_points, dtype=int)
        sampled = rel_mm[indices]
    else:
        sampled = rel_mm
    cloud_mm = np.round(sampled, 1).tolist()

    # Extract 2D XY outline (rasterised contour preserves non-convex shapes, with convex-hull fallback).
    outline_mm = _extract_xy_outline_mm(rel_mm[:, :2])
    return outline_mm, cloud_mm, dims


def _extract_xy_outline_mm(xy_mm):
    xy_mm = np.asarray(xy_mm, float).reshape(-1, 2)
    if len(xy_mm) < 3:
        return np.round(xy_mm, 1).tolist()

    lo = xy_mm.min(axis=0)
    hi = xy_mm.max(axis=0)
    span = hi - lo
    if float(span.max()) < 2.0:
        return np.round(xy_mm, 1).tolist()

    step = 2.0  # 2 mm grid resolution
    pad = 4
    w = int(np.ceil(span[0] / step)) + 2 * pad + 1
    h = int(np.ceil(span[1] / step)) + 2 * pad + 1
    if 8 <= w <= 512 and 8 <= h <= 512:
        grid = np.zeros((h, w), dtype=np.uint8)
        cols = np.clip(np.round((xy_mm[:, 0] - lo[0]) / step).astype(int) + pad, 0, w - 1)
        rows = np.clip(np.round((xy_mm[:, 1] - lo[1]) / step).astype(int) + pad, 0, h - 1)
        grid[rows, cols] = 255
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        closed = cv2.morphologyEx(grid, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) >= 4.0:
                peri = cv2.arcLength(largest, True)
                approx = cv2.approxPolyDP(largest, max(0.8, 0.008 * peri), True).reshape(-1, 2)
                if len(approx) >= 3:
                    pts_mm = np.column_stack((
                        (approx[:, 0] - pad) * step + lo[0],
                        (approx[:, 1] - pad) * step + lo[1],
                    ))
                    return np.round(pts_mm, 1).tolist()

    hull = cv2.convexHull(xy_mm.astype(np.float32)).reshape(-1, 2)
    return np.round(hull, 1).tolist()


def _format_stored_time(iso_text):
    try:
        dt = datetime.fromisoformat(iso_text).astimezone()
    except (TypeError, ValueError):
        return str(iso_text or "")
    return dt.strftime("%Y-%m-%d %H:%M:%S")


class UnknownBinStore:
    """Atomic JSON store for items deposited in the unknown-object bin."""

    def __init__(self, path=None):
        self.path = Path(path).expanduser() if path is not None else DEFAULT_UNKNOWN_BIN_STORE

    def load(self):
        if not self.path.is_file():
            return {"schema_version": SCHEMA_VERSION, "items": []}
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            raise RuntimeError(f"미인증 보관함 기록을 읽지 못했습니다: {self.path}") from error
        items = data.get("items") if isinstance(data, dict) else None
        if not isinstance(items, list):
            raise RuntimeError(f"미인증 보관함 기록 형식이 올바르지 않습니다: {self.path}")
        return {"schema_version": int(data.get("schema_version", SCHEMA_VERSION)), "items": items}

    def save(self, data):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(self.path.suffix + f".{os.getpid()}.tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, self.path)

    def add_item(
        self,
        *,
        owner_id,
        owner_name,
        task,
        classification="미확인 물체",
        crop_jpeg=None,
        outline_mm=(),
        cloud_mm=(),
        dimensions_mm=(),
        grasp_plan=None,
        stored_at=None,
    ):
        now = stored_at if isinstance(stored_at, datetime) else datetime.now().astimezone()
        if now.tzinfo is None:
            now = now.astimezone()
        item_id = f"unk_{now.strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:6]}"
        record = {
            "item_id": item_id,
            "owner_id": str(owner_id),
            "owner_name": str(owner_name),
            "task": str(task),
            "stored_at": now.isoformat(timespec="seconds"),
            "status": "STORED",
            "classification": str(classification or "미확인 물체"),
            "crop_jpeg": crop_jpeg,
            "outline_mm": list(outline_mm or ()),
            "cloud_mm": list(cloud_mm or ()),
            "dimensions_mm": list(dimensions_mm or ()),
            "grasp_plan": grasp_plan,
        }
        data = self.load()
        data["items"].append(record)
        self.save(data)
        return record

    def list_items(self, *, status="STORED", include_crop=False):
        data = self.load()
        out = []
        for item in reversed(data["items"]):
            if status is not None and item.get("status", "STORED") != status:
                continue
            entry = {
                "item_id": item.get("item_id", ""),
                "owner_id": item.get("owner_id", ""),
                "owner_name": item.get("owner_name", item.get("owner_id", "")),
                "task": item.get("task", ""),
                "stored_at": item.get("stored_at", ""),
                "stored_at_text": _format_stored_time(item.get("stored_at")),
                "status": item.get("status", "STORED"),
                "classification": item.get("classification", "미확인 물체"),
                "outline_mm": item.get("outline_mm") or [],
                "cloud_mm": item.get("cloud_mm") or [],
                "dimensions_mm": item.get("dimensions_mm") or [],
                "has_grasp_plan": bool(item.get("grasp_plan")),
            }
            if include_crop:
                entry["crop_jpeg"] = item.get("crop_jpeg")
            out.append(entry)
        return out

    def get_item(self, item_id):
        """Return the full stored record (including grasp_plan) for ``item_id``, or None."""
        data = self.load()
        for item in data["items"]:
            if item.get("item_id") == item_id:
                return dict(item)
        return None

    def set_status(self, item_id, status):
        """Update item status (e.g. STORED <-> INSPECTING) atomically."""
        data = self.load()
        updated = None
        for item in data["items"]:
            if item.get("item_id") == item_id:
                item["status"] = str(status)
                updated = dict(item)
                break
        if updated is not None:
            self.save(data)
        return updated
