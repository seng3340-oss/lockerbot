"""Depth-only candidate detection above the tray floor, plus the mock four-class registered-item detector.

``find_candidates`` sees only: one depth frame, the (calibrated) intrinsics, the estimated camera pose from the
recorded robot pose and hand-eye, and the *taught tray region* (existing cell geometry, the equivalent of the taught
drawer floor). The tray floor plane is re-fitted from the measured depth inside that region (RANSAC); it is not
copied from the simulator. Anything measurably above the plane is a candidate; registered items are removed with the
mock detector; the rest is ``UNKNOWN``. Pixels with no valid depth inside the tray are reported as insufficient
observation, never as empty.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy import ndimage

from . import geometry as geo
from . import render as rn

ABOVE_FLOOR_MIN_M = 0.006
ABOVE_FLOOR_MAX_M = 0.15
MIN_CANDIDATE_PIXELS = 120
MIN_CANDIDATE_HEIGHT_M = 0.008


@dataclass
class Candidate:
    label: str                 # "UNKNOWN" or a registered class
    points_base: np.ndarray    # N x 3
    pixel_bbox: tuple          # (u0, v0, u1, v1)
    centroid: np.ndarray
    height_m: float            # top above the fitted floor
    valid_ratio: float
    footprint_xy: np.ndarray   # convex-hull polygon of the XY projection
    extent_m: np.ndarray       # AABB size

    def summary(self):
        return {"label": self.label, "points": int(len(self.points_base)), "centroid_m": self.centroid.round(4).tolist(),
                "height_m": round(self.height_m, 4), "valid_ratio": round(self.valid_ratio, 3),
                "extent_m": self.extent_m.round(4).tolist()}


@dataclass
class Detection:
    floor_plane: tuple | None            # (n(3), d) with n.x + d = 0, n upward
    floor_rms_m: float
    tray_valid_ratio: float
    candidates: list = field(default_factory=list)
    status: str = "OK"                   # OK | EMPTY | INSUFFICIENT_DEPTH | NO_FLOOR
    notes: list = field(default_factory=list)
    floor_band_m: float = ABOVE_FLOOR_MIN_M


def tray_mask(camera, T_base_cam, polygon_xy, z, margin_m=0.0):
    """Boolean image mask of the tray top (polygon in BASE XY at height z), by projecting the polygon."""
    poly = np.asarray(polygon_xy, float)
    if margin_m:
        centre = poly.mean(axis=0)
        poly = centre + (poly - centre) * (1 + margin_m / np.linalg.norm(poly - centre, axis=1).max())
    corners = np.column_stack((poly, np.full(len(poly), z)))
    u, v, depth = rn.project(corners, camera, T_base_cam)
    mask = np.zeros((camera.height, camera.width), np.uint8)
    if np.all(depth > 0):
        cv2.fillConvexPoly(mask, np.round(np.column_stack((u, v))).astype(np.int32), 1)
    return mask.astype(bool)


def floor_noise_band(residuals, depth_step_m):
    """Three robust standard deviations of tray noise, with a floor of one sensor depth step."""
    mad = np.median(np.abs(residuals - np.median(residuals)))
    return float(max(depth_step_m, 3. * 1.4826 * mad))


def fit_plane_ransac(points, threshold=0.0025, iterations=300, seed=0, *, floor_depth_step_m=None):
    rng = np.random.default_rng(seed)
    best, best_score = None, -np.inf
    for _ in range(iterations):
        sample = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        if normal[2] < 0:
            normal = -normal
        heights = points @ normal
        if floor_depth_step_m is None:
            d = -normal @ sample[0]
            score = (np.abs(heights + d) < threshold).sum()
        else:
            if normal[2] < .98:
                continue
            # Score the densest supporting plane without treating a nearby object top as a tray inlier.
            d = -np.median(heights)
            score = -np.median(np.abs(heights + d))
        if score > best_score:
            best, best_score = (normal, d), score
    if best is None:
        return None, np.inf
    normal, d = best
    residuals = points @ normal + d
    if floor_depth_step_m is not None:
        threshold = floor_noise_band(residuals, floor_depth_step_m)
    inliers = points[np.abs(residuals) <= threshold]
    if len(inliers) < 3:
        return None, np.inf
    centre = inliers.mean(axis=0)
    _, eigenvectors = np.linalg.eigh(np.cov((inliers - centre).T))
    normal = eigenvectors[:, 0] if eigenvectors[2, 0] > 0 else -eigenvectors[:, 0]
    d = -normal @ centre if floor_depth_step_m is None else -np.median(points @ normal)
    rms = float(np.sqrt(np.mean((inliers @ normal + d) ** 2)))
    return (normal, d), rms


def find_candidates(depth_mm, camera, T_base_cam, tray_polygon_xy, tray_z, *, detector=None, seed=0,
                    floor_depth_step_m=None, fallback_floor=None):
    """Segment above-floor candidates inside the taught tray region from one depth frame."""
    region = tray_mask(camera, T_base_cam, tray_polygon_xy, tray_z, margin_m=0.0)
    pts_all, v_all, u_all = rn.backproject(depth_mm, camera, T_base_cam)
    in_region = region[v_all, u_all]
    tray_pixels = int(region.sum())
    valid_in_region = int(in_region.sum())
    result = Detection(None, 0.0, valid_in_region / max(1, tray_pixels))
    if tray_pixels < 2000 or valid_in_region < 0.25 * tray_pixels:
        result.status, result.notes = "INSUFFICIENT_DEPTH", [f"tray valid-depth ratio {result.tray_valid_ratio:.2f}"]
        return result
    xy_ok = geo.polygon_contains(tray_polygon_xy, pts_all[:, :2])
    zone_pts = pts_all[xy_ok]
    # floor: dominant plane of the points at/near the taught tray height (rejects object points by RANSAC)
    near_floor = zone_pts[np.abs(zone_pts[:, 2] - tray_z) < 0.045]
    plane, rms = (None, np.inf)
    if len(near_floor) >= 2000:
        plane, rms = fit_plane_ransac(near_floor, seed=seed, floor_depth_step_m=floor_depth_step_m)
    if plane is None:
        if fallback_floor is None:
            result.status = "NO_FLOOR"
            return result
        plane, fallback_band = fallback_floor
        result.floor_plane, result.floor_rms_m = plane, 0.0
        result.floor_band_m = float(fallback_band)
        normal, d = plane
    else:
        result.floor_plane, result.floor_rms_m = plane, rms
        normal, d = plane
        if floor_depth_step_m is not None:
            result.floor_band_m = floor_noise_band(near_floor @ normal + d, floor_depth_step_m)
    height = pts_all @ normal + d
    cand_pix = xy_ok & (height > result.floor_band_m) & (height < ABOVE_FLOOR_MAX_M)
    mask = np.zeros((camera.height, camera.width), bool)
    mask[v_all[cand_pix], u_all[cand_pix]] = True
    foreground = mask
    mask = ndimage.binary_closing(mask, iterations=2)
    mask = ndimage.binary_opening(mask, iterations=1)
    labels, count = ndimage.label(mask)
    depth_m = depth_mm.astype(np.float64) / 1000.
    for index in range(1, count + 1):
        component = labels == index
        if component.sum() < MIN_CANDIDATE_PIXELS:
            continue
        vs, us = np.nonzero(component & (foreground if floor_depth_step_m is not None else depth_mm > 0))
        if len(vs) < 3:
            continue
        z = depth_m[vs, us]
        pts = geo.apply(T_base_cam, np.column_stack(((us - camera.cx) / camera.fx * z, (vs - camera.cy) / camera.fy * z, z)))
        h = pts @ normal + d
        top = float(np.percentile(h, 97))
        if float(np.percentile(h, 5)) > 0.055:
            continue  # floating in mid-air (e.g. gripper finger in upper FOV), not resting on the tray
        if floor_depth_step_m is None and top < MIN_CANDIDATE_HEIGHT_M:
            continue
        ys, xs = np.nonzero(component)
        hull_idx = cv2.convexHull(pts[:, :2].astype(np.float32)).reshape(-1, 2)
        result.candidates.append(Candidate(
            "UNKNOWN", pts, (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())), pts.mean(axis=0), top,
            float((depth_mm[component] > 0).mean()), hull_idx.astype(float), pts.max(axis=0) - pts.min(axis=0)))
    if detector is not None:
        for candidate in result.candidates:
            label = detector.classify(candidate.pixel_bbox, camera, T_base_cam)
            if label:
                candidate.label = label
    if not result.candidates:
        result.status = "EMPTY"
    return result


class MockRegisteredDetector:
    """Stand-in for the existing four-class detector (car_key, candy_can, lip_balm, ear_phone_case).

    It is given the fixture's registered items (truth poses) and returns each item's image bounding box and class for
    any frame; a candidate whose pixel box overlaps a detection (IoU >= 0.3) is matched to that class. This is the only
    place where fixture truth enters detection, and it is explicitly a mock of an existing model.
    """

    def __init__(self, items):
        self.items = items  # list of (class, mesh placed in BASE)

    def detections(self, camera, T_base_cam):
        out = []
        for label, mesh in self.items:
            u, v, z = rn.project(np.asarray(mesh.vertices), camera, T_base_cam)
            if np.any(z <= 0):
                continue
            out.append((label, (u.min(), v.min(), u.max(), v.max())))
        return out

    def classify(self, bbox, camera, T_base_cam):
        best, best_iou = None, 0.0
        for label, other in self.detections(camera, T_base_cam):
            x0, y0 = max(bbox[0], other[0]), max(bbox[1], other[1])
            x1, y1 = min(bbox[2], other[2]), min(bbox[3], other[3])
            inter = max(0., x1 - x0) * max(0., y1 - y0)
            union = (bbox[2] - bbox[0]) * (bbox[3] - bbox[1]) + (other[2] - other[0]) * (other[3] - other[1]) - inter
            iou = inter / union if union > 0 else 0.
            if iou > best_iou:
                best, best_iou = label, iou
        return best if best_iou >= 0.3 else None
