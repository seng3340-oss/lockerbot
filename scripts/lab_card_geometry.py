"""Card geometry and RealSense access for the lab entry, with no colour logic.

Adapted from the team's ``color_card_test/card_vision.py`` (the red/green card test). Only the parts the lab
flow really uses are kept: D435i colour+aligned-depth access, the card outline from a YOLO mask, the 3D card pose
from depth, and the overlay drawing. Everything about reference colours (colors.json, red/green classification)
was dropped, so the lab flow no longer needs that folder or ``colors.json``.

The module object is passed to ``track_card_v3.read_card(..., vision, ...)`` as its ``vision`` argument, which only
calls ``card_3d`` and ``draw_detections``.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

CARD_LONG_MM = 85.6
CARD_SHORT_MM = 53.98
CARD_ASPECT = CARD_LONG_MM / CARD_SHORT_MM  # 1.586
ASPECT_TOLERANCE = 0.25  # long/short ratio within +/-25 percent of a card
FILL_MIN = 0.80  # blob area / rotated rectangle area (squareness)
MIN_AREA_PX = 50


class Intrinsics:
    def __init__(self, fx, fy, cx, cy):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy

    def ray(self, u, v):
        return np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])

    def project(self, p):
        return (self.fx * p[0] / p[2] + self.cx, self.fy * p[1] / p[2] + self.cy)


# ----------------------------------------------------------------------------- outline from a mask
def _order_box(box):
    """Rotated rectangle corners with box[0]->box[1] along the long side."""
    box = np.asarray(box, dtype=np.float32)
    if np.linalg.norm(box[2] - box[1]) > np.linalg.norm(box[1] - box[0]):
        box = np.roll(box, -1, axis=0)
    return box


def _shape_info(cnt):
    area = cv2.contourArea(cnt)
    rect = cv2.minAreaRect(cnt)
    (cx, cy), (w, h), _ = rect
    long_px, short_px = max(w, h), max(1e-6, min(w, h))
    box = _order_box(cv2.boxPoints(rect))
    v = box[1] - box[0]
    ang = math.degrees(math.atan2(v[1], v[0]))
    ang = (ang + 90.0) % 180.0 - 90.0  # a card is symmetric by 180 degrees
    return {
        "area_px": float(area), "center_px": (float(cx), float(cy)),
        "long_px": float(long_px), "short_px": float(short_px),
        "aspect": float(long_px / short_px), "fill": float(area / max(1.0, long_px * short_px)),
        "angle_img_deg": float(ang), "box": box,
    }


def order_tl_clockwise(pts):
    """Four corners as [top-left, top-right, bottom-right, bottom-left] on screen."""
    pts = np.asarray(pts, dtype=np.float32).reshape(4, 2)
    c = pts.mean(axis=0)
    pts = pts[np.argsort(np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0]))]
    return np.roll(pts, -int(np.argmin(pts.sum(axis=1))), axis=0)


def quad_corners(cnt, box, shape):
    """Card corners from a mask contour: a simplified 4-point polygon (follows perspective) or, failing that,
    the minimum rotated rectangle. Returns (corners 4x2, method, IoU between mask and quad)."""
    peri = cv2.arcLength(cnt, True)
    hull = cv2.convexHull(cnt)
    quad, how = None, "min_rect"
    for eps in (0.02, 0.03, 0.04, 0.05):
        approx = cv2.approxPolyDP(hull, eps * peri, True)
        if len(approx) == 4 and cv2.isContourConvex(approx):
            quad, how = approx.reshape(4, 2).astype(np.float32), "polygon"
            break
    if quad is None:
        quad = np.asarray(box, np.float32)
    quad = order_tl_clockwise(quad)
    height, width = shape[:2]
    a = np.zeros((height, width), np.uint8)
    b = np.zeros((height, width), np.uint8)
    cv2.drawContours(a, [cnt], -1, 255, -1)
    cv2.fillPoly(b, [quad.astype(np.int32)], 255)
    union = cv2.countNonZero(a | b)
    return quad, how, float(cv2.countNonZero(a & b) / union) if union else 0.0


def detection_from_mask(frame_shape, mask, extra=None):
    """One 0/255 segmentation mask -> the detection dict the card tracker expects (no colour fields).

    ``class`` is left to the caller (the trained YOLO label); ``ambiguous`` is always False.
    """
    m = (mask > 0).astype(np.uint8) * 255
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < MIN_AREA_PX:
        return None
    height, width = frame_shape[:2]
    info = _shape_info(c)
    info["corners"], info["corner_method"], info["corner_iou"] = quad_corners(c, info["box"], frame_shape)
    cmask = np.zeros((height, width), np.uint8)
    cv2.drawContours(cmask, [c], -1, 255, -1)
    inner = cv2.erode(cmask, np.ones((5, 5), np.uint8), iterations=2)
    if cv2.countNonZero(inner) < 50:
        inner = cmask
    aspect_ok = abs(info["aspect"] - CARD_ASPECT) <= CARD_ASPECT * ASPECT_TOLERANCE
    fill_ok = info["fill"] >= FILL_MIN
    info.update({
        "ambiguous": False, "aspect_ok": bool(aspect_ok), "fill_ok": bool(fill_ok),
        "shape_ok": bool(aspect_ok and fill_ok), "mask": cmask, "inner_mask": inner, "contour": c,
        "touches_border": bool(info["box"][:, 0].min() < 2 or info["box"][:, 1].min() < 2
                               or info["box"][:, 0].max() > width - 3 or info["box"][:, 1].max() > height - 3),
    })
    if extra:
        info.update(extra)
    return info


# ----------------------------------------------------------------------------- 3D from depth
def _fit_plane(pts):
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[2]
    if n[2] > 0:  # normal toward the camera (-z)
        n = -n
    return c, n


def _ray_plane(ray, c, n):
    return ray * (np.dot(c, n) / np.dot(ray, n))


def card_3d(det, depth_mm, intr: Intrinsics, ring_in_px=10, ring_out_px=35, max_pts=3000):
    """Attach 3D information to one detection. depth_mm is aligned to colour (mm, 0 = no value)."""
    out = {"ok3d": False}
    if depth_mm is None or intr is None:
        out["why3d"] = "깊이 없음"
        return out
    vs, us = np.nonzero(det["inner_mask"] > 0)
    z = depth_mm[vs, us].astype(np.float64)
    good = z > 0
    out["depth_valid_pct"] = 100.0 * good.sum() / max(1, len(z))
    if good.sum() < 30:
        out["why3d"] = "카드 위 깊이값이 거의 없음"
        return out
    out["depth_median_mm"] = float(np.median(z[good]))

    def raw_at(u, v, r=3):
        height, width = depth_mm.shape
        u, v = int(round(u)), int(round(v))
        win = depth_mm[max(0, v - r):min(height, v + r + 1), max(0, u - r):min(width, u + r + 1)]
        win = win[win > 0]
        return float(np.median(win)) if win.size else float("nan")

    cu, cv0 = det["center_px"]
    out["center_depth_raw_mm"] = raw_at(cu, cv0)
    craw = []
    for qu, qv in det["corners"]:  # measure 8 px inside the corner: right on it the background mixes in
        d = np.array([cu - qu, cv0 - qv])
        d = d / (np.linalg.norm(d) + 1e-9) * 8.0
        craw.append(raw_at(qu + d[0], qv + d[1]))
    out["corners_depth_raw_mm"] = craw
    us, vs, z = us[good], vs[good], z[good]
    med = np.median(z)
    mad = np.median(np.abs(z - med)) + 1e-6
    keep = np.abs(z - med) < max(6.0, 4 * 1.4826 * mad)
    us, vs, z = us[keep], vs[keep], z[keep]
    if len(z) > max_pts:
        idx = np.random.default_rng(0).choice(len(z), max_pts, replace=False)
        us, vs, z = us[idx], vs[idx], z[idx]
    pts = np.stack([(us - intr.cx) / intr.fx * z, (vs - intr.cy) / intr.fy * z, z], axis=1)
    c, n = _fit_plane(pts)
    resid = (pts - c) @ n
    center = _ray_plane(intr.ray(*det["center_px"]), c, n)
    corners = np.array([_ray_plane(intr.ray(*bp), c, n) for bp in det["corners"]])
    e1 = (np.linalg.norm(corners[1] - corners[0]) + np.linalg.norm(corners[2] - corners[3])) / 2
    e2 = (np.linalg.norm(corners[2] - corners[1]) + np.linalg.norm(corners[3] - corners[0])) / 2
    long_mm, short_mm = float(max(e1, e2)), float(min(e1, e2))
    long_vec = (corners[1] - corners[0]) if e1 >= e2 else (corners[2] - corners[1])
    long_axis = long_vec - np.dot(long_vec, n) * n
    long_axis /= np.linalg.norm(long_axis) + 1e-9
    if long_axis[0] < 0:  # symmetric by 180 degrees: one direction only
        long_axis = -long_axis
    short_axis = np.cross(n, long_axis)
    tilt = math.degrees(math.acos(min(1.0, abs(np.dot(n, [0, 0, -1.0])))))
    yaw_cam = math.degrees(math.atan2(long_axis[1], long_axis[0]))

    # depth in a ring around the card: how far the card floats above its support
    k = np.ones((3, 3), np.uint8)
    full = det["mask"]
    ring = cv2.dilate(full, k, iterations=ring_out_px) & ~cv2.dilate(full, k, iterations=ring_in_px)
    rv, ru = np.nonzero(ring)
    rz = depth_mm[rv, ru].astype(np.float64)
    ok = rz > 0
    height_above = float("nan")
    if ok.sum() > 50:
        rp = np.stack([(ru[ok] - intr.cx) / intr.fx * rz[ok], (rv[ok] - intr.cy) / intr.fy * rz[ok], rz[ok]], axis=1)
        height_above = float(np.median(-((rp - c) @ n)))

    size_ok = (abs(long_mm - CARD_LONG_MM) < 0.2 * CARD_LONG_MM and
               abs(short_mm - CARD_SHORT_MM) < 0.2 * CARD_SHORT_MM)
    out.update({
        "ok3d": True, "center_mm": center.tolist(), "normal": n.tolist(),
        "long_axis": long_axis.tolist(), "short_axis": short_axis.tolist(), "corners_mm": corners.tolist(),
        "long_mm": long_mm, "short_mm": short_mm, "size_ok": bool(size_ok),
        "tilt_deg": tilt, "yaw_cam_deg": yaw_cam,
        "plane_rms_mm": float(np.sqrt(np.mean(resid ** 2))),
        "height_above_surround_mm": height_above, "distance_mm": float(np.linalg.norm(center)),
    })
    return out


# ----------------------------------------------------------------------------- camera
class RealSenseSource:
    """D435i colour + depth aligned to colour. ``read()`` -> (colour_bgr, depth_mm or None)."""
    has_depth = True

    def __init__(self, width=1280, height=720, fps=30):
        import pyrealsense2 as rs

        self.rs = rs
        self.pipe = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        profile = self.pipe.start(config)
        device = profile.get_device()
        self.depth_scale_mm = device.first_depth_sensor().get_depth_scale() * 1000.0
        sensor = device.first_color_sensor()
        sensor.set_option(rs.option.enable_auto_exposure, 1)
        sensor.set_option(rs.option.enable_auto_white_balance, 1)
        self.align = rs.align(rs.stream.color)
        info = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = Intrinsics(info.fx, info.fy, info.ppx, info.ppy)
        for _ in range(30):  # let auto exposure settle
            self.pipe.wait_for_frames()

    def read(self):
        frames = self.align.process(self.pipe.wait_for_frames())
        color_frame, depth_frame = frames.get_color_frame(), frames.get_depth_frame()
        if not color_frame:
            return None, None
        color = np.asanyarray(color_frame.get_data()).copy()
        depth = (np.asanyarray(depth_frame.get_data()).astype(np.float32) * self.depth_scale_mm
                 if depth_frame else None)
        return color, depth

    def release(self):
        self.pipe.stop()


# ----------------------------------------------------------------------------- overlay
def draw_detections(img, dets, d3s=None, min_depth_mm=300):
    """Card outlines, corner numbers, the long axis and (with depth) XYZ / size / tilt. Colour-free."""
    out = img.copy()
    for i, det in enumerate(dets):
        col = (0, 255, 255) if det["shape_ok"] else (255, 0, 255)
        cv2.polylines(out, [det["corners"].astype(np.int32)], True, col, 3 if det["shape_ok"] else 1)
        for j, (qx, qy) in enumerate(det["corners"]):
            cv2.circle(out, (int(qx), int(qy)), 7, (255, 0, 255), -1)
            cv2.putText(out, str(j + 1), (int(qx) + 8, int(qy) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)
        cx, cy = map(int, det["center_px"])
        cv2.circle(out, (cx, cy), 5, (255, 255, 255), -1)
        a = math.radians(det["angle_img_deg"])
        half = det["long_px"] / 2
        cv2.line(out, (cx, cy), (int(cx + half * math.cos(a)), int(cy + half * math.sin(a))), (255, 255, 255), 2)
        lines = [f"{det.get('class', 'card')} {det['angle_img_deg']:+.0f}deg" + ("" if det["shape_ok"] else " (shape?)")]
        if d3s and d3s[i].get("ok3d"):
            d3 = d3s[i]
            x, y, z = d3["center_mm"]
            lines.append(f"XYZ ({x / 1000:+.3f}, {y / 1000:+.3f}, {z / 1000:.3f}) m  depth med {d3['depth_median_mm'] / 1000:.3f} m")
            lines.append(f"size {d3['long_mm']:.0f}x{d3['short_mm']:.0f} mm  tilt {d3['tilt_deg']:.0f}deg")
            if z < min_depth_mm:
                lines.append("TOO CLOSE (D435i min ~0.28 m)")
            for j, (qx, qy) in enumerate(det["corners"]):
                text = f"{d3['corners_mm'][j][2] / 1000:.3f}m"
                cv2.putText(out, text, (int(qx) + 8, int(qy) + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
                cv2.putText(out, text, (int(qx) + 8, int(qy) + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        for j, text in enumerate(lines):
            y = int(det["box"][:, 1].min()) - 10 - 22 * (len(lines) - 1 - j)
            x = int(det["box"][:, 0].min())
            cv2.putText(out, text, (x, max(20, y)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(out, text, (x, max(20, y)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    return out
