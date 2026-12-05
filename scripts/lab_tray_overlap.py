"""점군의 겹침/기울기 판정. 장비 접근이나 파지 명령은 없다."""
import itertools
import json
import math
import cv2
import numpy as np

from lab_card_geometry import _fit_plane
from lab_tray_types import DIMENSIONS_MM, SurfaceSample, ItemPose, TrayAnalysis, TrayPolicy, TrayUncertain


def hull(xy):
    return cv2.convexHull(np.asarray(xy, np.float32)).reshape(-1, 2)


def detect_overlap(frames, intr, transform, calibration, low, high, *,
                   min_fraction=.6, policy=TrayPolicy(), return_relations=False):
    """같은 스캔의 실제 지지 관계를 종류별로 확인한다. 일반 파지의 허용 조건은 바꾸지 않는다.

    볼록껍질/높이 차는 계산할 후보를 줄이는 용도다. 후보에만 기존 표면/부피 계산을
    적용하고, 실제 바닥-윗면 지지 관계 또는 관측 기준면 위의 뜬 바닥이 확인되어야
    겹침 증거로 센다. 같은 (상부, 하부) 관계가 5/8이어야 하며, None은 숨은 하부다.
    """
    counts = {}
    needed = max(1, math.ceil(len(frames) * min_fraction))
    for depth, flange, found, _ in frames:
        union = np.zeros(depth.shape, bool)
        objects = {}
        for item in found:
            mask, label = item["mask"], item["label"]
            union |= mask > 0
            if label not in DIMENSIONS_MM:
                continue
            inner = cv2.erode(mask, np.ones((5, 5), np.uint8))
            rr, cc = np.nonzero(inner if cv2.countNonZero(inner) >= 30 else mask)
            z = depth[rr, cc].astype(float)
            valid = (z >= 150.) & (z <= 1000.)
            if valid.sum() < 30:
                continue
            z, rr, cc = z[valid], rr[valid], cc[valid]
            # 기존 _mask_point와 동일한 유효 깊이/중앙 깊이 ±30 mm 사용.
            central = np.abs(z - np.median(z)) <= 30.
            z, rr, cc = z[central], rr[central], cc[central]
            if len(z) < 30:
                continue
            camera = np.column_stack(((cc - intr.cx) / intr.fx * z,
                                      (rr - intr.cy) / intr.fy * z, z))
            cloud = np.asarray(transform(camera, flange, calibration), float)
            center = np.median(cloud, axis=0)
            if not ((center[:2] >= low).all() and (center[:2] <= high).all()):
                continue
            objects[label] = (cloud, hull(cloud[:, :2]), center, mask)
        if not objects:
            continue
        # 깊이 구멍은 점을 만들지 않으며, 기준면을 못 얻어도 가정 평면을 관측 증거로 쓰지 않는다.
        stride = max(policy.cloud_stride, math.ceil(math.sqrt(depth.size / 2000)))
        rr, cc = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
        z = depth[rr, cc].ravel().astype(float)
        valid = (z >= 150.) & (z <= 1000.) & ~union[rr, cc].ravel()
        z, rr, cc = z[valid], rr.ravel()[valid], cc.ravel()[valid]
        camera = np.column_stack(((cc - intr.cx) / intr.fx * z,
                                  (rr - intr.cy) / intr.fy * z, z))
        background = np.asarray(transform(camera, flange, calibration), float).reshape(-1, 3)
        background = background[((background[:, :2] >= low).all(axis=1)
                                 & (background[:, :2] <= high).all(axis=1))]
        plane = tray_reference_plane(background, 0., policy, allow_nominal=False)
        poses = {}
        def pose_for(label):
            if label not in poses:
                cloud, _, center, mask = objects[label]
                try:
                    sample = SurfaceSample(label, center, cloud, np.zeros(3), np.empty((0, 3)))
                    poses[label] = estimate_item_pose(sample, policy, check_stability=False)
                except TrayUncertain:
                    poses[label] = None
            return poses[label]

        relations = set()
        for a, b in itertools.combinations(objects, 2):
            area, intersection = cv2.intersectConvexConvex(objects[a][1], objects[b][1])
            if (area < policy.overlap_area_mm2
                    or abs(objects[a][2][2] - objects[b][2][2]) <= policy.support_tolerance_mm):
                continue
            xy = intersection.reshape(-1, 2)
            for upper, lower in ((a, b), (b, a)):
                up = pose_for(upper)
                if up is None:
                    continue
                down = pose_for(lower)
                lower_top = (_top_z(down, xy) if down is not None else
                             np.full(len(xy), np.percentile(objects[lower][0][:, 2], 95)))
                if supports(up, lower_top, xy, policy):
                    relations.add((upper, lower))
                    break
        if plane is not None:
            for label, (cloud, outline, center, mask) in objects.items():
                # 고정 넓은 면 모델: 깊이 구멍으로 줄어든 폭을 다른 면/두께로 바꾸지 않는다.
                dims = DIMENSIONS_MM[label]
                thickness = dims[2]
                height = float((center[2] - plane_z_at(plane, center[:2])) * plane[1][2])
                if height - thickness <= policy.support_tolerance_mm:
                    continue
                # 정상 옆면/직립은 기존 일반 수납 대상이다. 원본 RGB 윤곽 투영과
                # 관측 바닥 높이가 함께 그 자세를 설명할 때만 일반 분기를 보존한다.
                from types import SimpleNamespace
                from lab_entry_vision import LabVision
                original_vision = SimpleNamespace(_tracker=SimpleNamespace(transform_points=transform))
                footprint = LabVision._mask_footprint(original_vision, mask, intr, center, flange, calibration)
                if footprint is not None:
                    sides = sorted(cv2.minAreaRect(footprint)[1])
                    face_errors = []
                    for i in range(3):
                        face = sorted(dims[j] for j in range(3) if i != j)
                        error = max(abs(sides[0] / face[0] - 1.), abs(sides[1] / face[1] - 1.))
                        face_errors.append((error, i))
                    error, face_index = min(face_errors)
                    if (face_index != 2 and error <= policy.dimension_tolerance
                            and abs(height - dims[face_index]) <= policy.support_tolerance_mm):
                        continue
                pose = pose_for(label)
                # 실제 기준면·고정 face로 높이 초과가 확인된 대상은 표면 추정 실패로
                # '정상'이 되지 않는다. 이후 상부 파지 검증에서 보류한다.
                if pose is None or raised_body(pose, plane, policy):
                    relations.add((label, None))
        for relation in relations:
            counts[relation] = counts.get(relation, 0) + 1
    stable = tuple(sorted((relation for relation, count in counts.items() if count >= needed),
                          key=lambda relation: (relation[0], relation[1] or "")))
    return stable if return_relations else bool(stable)


def tray_reference_plane(points, table_z, policy=TrayPolicy(), *, allow_nominal=True):
    """겹침 판정에만 같은 관측의 트레이 면을 사용한다. 기존 파지 계산/교시는 건드리지 않는다."""
    from lab_drawer_space import fit_plane, MAX_PLANE_SLOPE, MAX_PLANE_RMS_MM

    nominal = (np.array([0., 0., table_z]), np.array([0., 0., 1.])) if allow_nominal else None
    try:
        _, _, inliers, _ = fit_surface(points, policy)
        # 원본 출근의 서랍 바닥 평면식/적합 함수를 그대로 재사용한다.
        a, b, c, rms = fit_plane(inliers)
    except (TrayUncertain, ValueError):
        return nominal
    if abs(a) > MAX_PLANE_SLOPE or abs(b) > MAX_PLANE_SLOPE or rms > MAX_PLANE_RMS_MM:
        return nominal
    center = inliers.mean(axis=0)
    center[2] = a * center[0] + b * center[1] + c
    normal = np.array([-a, -b, 1.])
    normal /= np.linalg.norm(normal)
    return center, normal


def plane_z_at(plane, xy):
    center, normal = plane
    return center[2] - ((np.asarray(xy) - center[:2]) @ normal[:2]) / normal[2]


def fit_surface(points, policy=TrayPolicy()):
    """경계/옆면을 RANSAC으로 제외하고 기존 카드 SVD 평면식을 재사용한다."""
    pts = np.asarray(points, float)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) < 30:
        raise TrayUncertain("유효 표면 깊이가 부족합니다.")
    pts = pts[::max(1, math.ceil(len(pts) / 2000))]
    rng, best = np.random.default_rng(0), np.zeros(len(pts), bool)
    for _ in range(80):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        size = np.linalg.norm(normal)
        if size < 1e-6:
            continue
        normal /= size
        # 위에서 접근할 수 없는 옆면은 윗면으로 채택하지 않는다.
        if abs(normal[2]) < .25:
            continue
        keep = np.abs((pts - a) @ normal) <= policy.plane_tolerance_mm
        if keep.sum() > best.sum():
            best = keep
            # 모든 표면 점이 이미 들어오면 이후 후보가 더 좋아질 수 없다. 표본/기준은 동일.
            if best.all():
                break
    if best.mean() < policy.plane_fraction or best.sum() < 30:
        raise TrayUncertain("윗면을 안정적으로 추정하지 못했습니다.")
    center, normal = _fit_plane(pts[best])
    if normal[2] < 0:
        normal = -normal
    residual = (pts[best] - center) @ normal
    rms = float(np.sqrt(np.mean(residual ** 2)))
    if normal[2] < .25 or rms > policy.plane_tolerance_mm:
        raise TrayUncertain("기울기 또는 표면 오차를 확인할 수 없습니다.")
    return center, normal, pts[best], rms


def surface_stability_reason(sample, policy=TrayPolicy()):
    """기울기 자체가 아니라 프레임 사이의 변동을 검사한다. 파지 대상에만 적용한다."""
    metrics = (("위치", sample.position_spread_mm, policy.pose_spread_mm, "mm"),
               ("표면 방향", sample.normal_spread_deg, policy.pose_spread_deg, "도"),
               ("닫힘 축", sample.axis_spread_deg, 15., "도"))
    failures = []
    for name, value, limit, unit in metrics:
        if not math.isfinite(value):
            failures.append(f"{name}의 유효 표면 자료 부족")
        elif value > limit:
            failures.append(f"{name} 변동 {value:.1f}{unit} > {limit:g}{unit}")
    return (f"{sample.label}: 프레임 간 표면 자세가 안정되지 않았습니다. "
            f"({'; '.join(failures)})") if failures else ""


def reflection_boundary_geometry(mask, depth, intr, transform, flange, calibration, *, origin=None):
    """원래 RGB 윤곽 광선과 같은 픽셀의 실측 깊이만 보존한다. 깊이 보간 없음."""
    origin = np.asarray(transform(np.zeros(3), flange, calibration) if origin is None else origin, float)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return origin, np.empty((0, 3)), np.empty((0, 3))
    # 지지 검사는 축약한 꼭짓점 몇 개가 아니라 전체 외곽 픽셀을 사용한다.
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    boundary = max(contours, key=cv2.contourArea).reshape(-1, 2)
    rays_camera = np.column_stack(((boundary[:, 0] - intr.cx) / intr.fx,
                                  (boundary[:, 1] - intr.cy) / intr.fy, np.ones(len(boundary))))
    rays = np.asarray(transform(rays_camera, flange, calibration), float) - origin
    z = depth[boundary[:, 1], boundary[:, 0]].astype(float)
    valid = np.isfinite(z) & (z >= 150.) & (z <= 1000.)
    points = np.full((len(boundary), 3), np.nan)
    if valid.any():
        points[valid] = np.asarray(transform(rays_camera[valid] * z[valid, None], flange, calibration), float)
    return origin, rays, points



def _reflection_measurement(sample, center, normal, tangent, across, policy):
    """실제 경계 깊이가 모두 같은 면을 지지할 때만 RGB 윤곽 투영을 보조 후보로 쓴다."""
    rays = np.asarray(sample.boundary_rays, float)
    boundary = None if sample.boundary_points is None else np.asarray(sample.boundary_points, float)
    diagnostic = {"method": "silhouette_plane", "accepted": False, "reason": ""}
    def reject(reason):
        diagnostic["reason"] = reason
        return None, diagnostic
    if rays.ndim != 2 or rays.shape[1:] != (3,) or len(rays) < 3 or not np.isfinite(rays).all():
        return reject("유효한 RGB 윤곽 광선이 없습니다.")
    denominator = rays @ normal
    if not np.isfinite(sample.ray_origin).all() or np.any(denominator >= -.05):
        return reject("윤곽 광선과 관측 평면의 교차를 확인할 수 없습니다.")
    distance = float((center - sample.ray_origin) @ normal) / denominator
    if not np.isfinite(distance).all() or np.any(distance <= 0.):
        return reject("관측 평면 교차가 카메라 앞에 있지 않습니다.")
    hits = sample.ray_origin + rays * distance[:, None]
    local = np.column_stack(((hits - center) @ tangent, (hits - center) @ across))
    rectangle = cv2.boxPoints(cv2.minAreaRect(local.astype(np.float32)))
    lengths = np.linalg.norm(np.roll(rectangle, -1, axis=0) - rectangle, axis=1)
    width, length = float(lengths.min()), float(lengths.max())
    face_width, face_length, _ = DIMENSIONS_MM[sample.label]
    error = max(abs(width / face_width - 1.), abs(length / face_length - 1.))
    diagnostic.update(width_mm=width, length_mm=length, face_width_mm=face_width,
                      face_length_mm=face_length, ratio_error=error, tolerance=policy.dimension_tolerance,
                      boundary_pixels=len(rays), plane_tolerance_mm=policy.plane_tolerance_mm)
    if boundary is None or boundary.shape != rays.shape:
        return reject("윤곽 전체의 실측 깊이 근거가 없습니다.")
    valid = np.isfinite(boundary).all(axis=1)
    diagnostic["valid_boundary_pixels"] = int(valid.sum())
    if not valid.all():
        return reject("윤곽 경계의 깊이가 일부 없어 옆면/가림을 배제하지 못했습니다.")
    boundary_residual = np.abs((boundary - center) @ normal)
    diagnostic["boundary_max_plane_error_mm"] = float(boundary_residual.max())
    if np.any(boundary_residual > policy.plane_tolerance_mm):
        return reject("윤곽 실측 깊이가 같은 윗면을 지지하지 않습니다(옆면/가림/평면 불일치).")
    points = np.asarray(sample.points, float)
    valid_points = points[np.isfinite(points).all(axis=1)]
    supported = np.abs((valid_points - center) @ normal) <= policy.plane_tolerance_mm
    diagnostic["plane_support_points"] = int(supported.sum())
    diagnostic["plane_support_fraction"] = float(supported.mean()) if len(supported) else 0.
    if supported.sum() < 30 or supported.mean() < policy.plane_fraction:
        return reject("기존 기준을 만족하는 실측 평면 지지가 부족합니다.")
    if error > policy.dimension_tolerance:
        return reject("RGB 윤곽 투영 크기도 기존 실측 치수 허용값을 벗어납니다.")
    # 물리적 여유값을 새로 만들지 않는다. float32 minRect의 1 ULP 반올림만 허용한다.
    if (float(np.nextafter(np.float32(width), np.float32(np.inf))) < face_width
            or float(np.nextafter(np.float32(length), np.float32(np.inf))) < face_length):
        return reject("선택 실측면이 윤곽 후보 외접 범위 안에 들어가지 않습니다(가림/윤곽 축소).")
    diagnostic.update(accepted=True, reason="전체 윤곽 실측 깊이·기존 평면/치수 기준을 만족했습니다.")
    return rectangle, diagnostic



def estimate_item_pose(sample, policy=TrayPolicy(), *, fitted=None, check_stability=True, method="center_normal", allow_reflection=False):
    """넓은 면으로 눕히거나 그 상태로 기울인 물품의 명목 형상. 세움은 지원하지 않는다.

    A의 관측 크기는 진단이며 종류별 실측 모델을 다른 면으로 바꾸지 않는다.
    B는 같은 명목 모델에 별도 크기 근거 승인만 추가한다.
    allow_reflection은 이전 호출 호환용이며 명시적 method 대신 모드를 바꾸지 않는다.
    """
    if method not in ("center_normal", "reflection"):
        raise ValueError(f"지원하지 않는 트레이 방식: {method}")
    if sample.label not in DIMENSIONS_MM:
        raise TrayUncertain(f"지원하지 않는 물품: {sample.label}")
    if check_stability:
        reason = surface_stability_reason(sample, policy)
        if reason:
            raise TrayUncertain(reason)
    plane_center, normal, points, rms = fit_surface(sample.points, policy) if fitted is None else fitted
    tangent = np.array([1., 0., 0.])
    if abs(tangent @ normal) > .9:
        tangent = np.array([0., 1., 0.])
    tangent -= normal * (tangent @ normal)
    tangent /= np.linalg.norm(tangent)
    across = np.cross(normal, tangent)
    local = np.column_stack(((points - plane_center) @ tangent, (points - plane_center) @ across))
    rectangle = cv2.boxPoints(cv2.minAreaRect(local.astype(np.float32)))
    edges = np.roll(rectangle, -1, axis=0) - rectangle
    lengths = np.linalg.norm(edges, axis=1)
    short = int(np.argmin(lengths))
    observed_width, observed_length = float(lengths.min()), float(lengths.max())
    width, length, thickness = DIMENSIONS_MM[sample.label]
    error = max(abs(observed_width / width - 1.), abs(observed_length / length - 1.))
    if sample.closing_axis_deg is None:
        # 원본 스캔 대표점/축을 못 얻은 경우 같은 관측의 기존 깊이 평면 축을 사용한다.
        direction = edges[short] / lengths[short]
        closing = tangent * direction[0] + across * direction[1]
        axis_source = "same_frame_depth_plane"
    else:
        theta = math.radians(sample.closing_axis_deg)
        closing = np.array([math.cos(theta), math.sin(theta), 0.])
        closing[2] = -float(closing @ normal) / float(normal[2])
        closing /= np.linalg.norm(closing)
        axis_source = "original_scan_short_axis"
    long_axis = np.cross(normal, closing)
    reference = np.asarray(sample.center, float)
    if reference.shape != (3,) or not np.isfinite(reference).all():
        raise TrayUncertain("기존 물품 스캔의 대표점이 유효하지 않습니다.")
    # 원본 대표점을 평면에 수직 투영한 명목 중심. 가림의 참 중심 복원은 아니다.
    top = reference - normal * float((reference - plane_center) @ normal)
    top_corners = np.array([top + sx * width / 2 * closing + sy * length / 2 * long_axis
                            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    vertices = np.vstack((top_corners, top_corners - normal * thickness))
    diagnostic = {"label": sample.label, "width_mm": observed_width, "length_mm": observed_length,
                  "face_width_mm": width, "face_length_mm": length, "thickness_mm": thickness,
                  "ratio_error": error, "tolerance": policy.dimension_tolerance,
                  "dimension_match": error <= policy.dimension_tolerance, "blocks_grasp": False,
                  "points": len(sample.points), "surface_points": len(points), "rms_mm": rms,
                  "tilt_deg": math.degrees(math.acos(np.clip(normal[2], -1., 1.))),
                  "axis_source": axis_source, "source_xyz": reference.tolist(), "model_top": top.tolist()}
    diagnostic["method"] = method
    size_method = "nominal_top_face" if method == "center_normal" else "reflection_depth"
    if method == "reflection" and error > policy.dimension_tolerance:
        _, candidate = _reflection_measurement(sample, plane_center, normal, tangent, across, policy)
        diagnostic["reflection_candidate"] = candidate
        if not candidate["accepted"]:
            diagnostic["blocks_grasp"] = True
            failure = TrayUncertain(f"{sample.label}: 반사 보완의 크기 근거가 부족합니다. {candidate['reason']}")
            failure.diagnostic = diagnostic
            raise failure
        size_method = "reflection_rays"
    diagnostic["measurement_method"] = size_method
    # B가 채택한 광선 측정도 형상/중심/개방을 바꾸지 않는다. A와 같은 명목 모델이다.
    return ItemPose(sample.label, top, normal, closing, width, length, thickness, vertices,
                    hull(vertices[:, :2]), rms, observed_width, size_method, diagnostic)



def _top_z(pose, xy, *, bottom=False):
    point = pose.top - (pose.normal * pose.thickness if bottom else 0.)
    return point[2] - ((np.asarray(xy) - point[:2]) @ pose.normal[:2]) / pose.normal[2]


def supports(upper, lower_top, xy, policy=TrayPolicy()):
    """볼록껍질 교차가 실제 상하 지지 관계와 양립하는지 기존 면 높이식으로 확인한다."""
    return (np.all(_top_z(upper, xy, bottom=True) >= lower_top - policy.support_tolerance_mm)
            and np.mean(_top_z(upper, xy) - lower_top) > policy.support_tolerance_mm)


def raised_body(pose, plane, policy=TrayPolicy()):
    """실제 기준면 위로 떠 있는 바닥. 한쪽이 트레이에 닿는 부분 기울기도 포함한다."""
    height = (pose.vertices[4:, 2] - plane_z_at(plane, pose.vertices[4:, :2])) * plane[1][2]
    return (height.min() >= -policy.support_tolerance_mm
            and height.max() > policy.support_tolerance_mm)


def analyze_overlap(observation, table_z, policy=TrayPolicy(), *, method=None):
    method = getattr(observation, "method", "center_normal") if method is None else method
    if observation.overlap_detected is False:
        # 기존 scan_items 성공 결과에는 새 표면/치수/범위/미인식 영역 조건을 적용하지 않는다.
        # 기존 스캔 오류는 호출부의 scan_error 처리로 그대로 전달한다.
        labels = (tuple(sorted(item.label for item in observation.scan_detections))
                  if observation.scan_detections is not None else observation.detected_labels)
        return TrayAnalysis("clear", {}, (), labels)
    relations = observation.overlap_relations
    labels = (tuple(sorted({s.label for s in observation.items} | set(observation.detected_labels)))
              if relations else tuple(sorted(s.label for s in observation.items)))
    points = np.asarray(observation.points)
    if (points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all()
            or len(points) != len(observation.point_labels) or not math.isfinite(observation.observed_at)
            or not math.isfinite(observation.coverage) or not 0. <= observation.coverage <= 1.):
        return TrayAnalysis("uncertain", {}, (), labels, "트레이 관측 자료 형식이 유효하지 않습니다.")
    if observation.retry_reason:
        return TrayAnalysis("uncertain", {}, (), labels, observation.retry_reason)
    if observation.issues or (not relations and observation.coverage < policy.min_coverage):
        reason = "; ".join(observation.issues) or "트레이 관측 범위의 깊이가 부족합니다."
        return TrayAnalysis("uncertain", {}, (), labels, reason)
    if len(labels) != len(set(labels)) or len(labels) > policy.max_items:
        return TrayAnalysis("uncertain", {}, (), labels, "동일 종류 중복 또는 물품 수 조건을 확인해 주세요.")
    plane = observation.tray_plane
    if plane is None and not relations:
        plane = tray_reference_plane(points[np.asarray(observation.point_labels) == ""], table_z, policy)
    poses, bad, outlines = {}, {}, {}
    for sample in observation.items:
        try:
            # 상하 관계의 기하 추정과 실제 파지 자세 검증을 구분한다.
            pose = estimate_item_pose(sample, policy, check_stability=False,
                                      method=method if sample.label in {r[0] for r in relations} else "center_normal")
            if pose.vertices[:, 2].min() < table_z - 8. or pose.vertices[:, 2].max() > table_z + 130.:
                raise TrayUncertain(f"{sample.label}: 깊이 또는 높이를 재확인해 주세요.")
            poses[sample.label] = pose
            outlines[sample.label] = poses[sample.label].footprint
        except TrayUncertain as error:
            bad[sample.label] = str(error)
            diagnostic = getattr(error, "diagnostic", None)
            if diagnostic is not None:
                try:
                    print("[트레이 표면 진단] " + json.dumps(diagnostic, ensure_ascii=False), flush=True)
                except OSError:
                    pass
            if len(sample.points) >= 3:
                outlines[sample.label] = hull(sample.points[:, :2])
    blocked, involved, ambiguous = set(), set(), False
    samples = {s.label: s for s in observation.items}
    if relations:
        # 같은 8프레임에서 지지 기하까지 확인한 관계만 사용한다.
        # 다른 물품의 hull 교차나 표면 실패로 새 후보/거부 조건을 만들지 않는다.
        involved.update(upper for upper, _ in relations)
        blocked.update(lower for _, lower in relations if lower is not None)
    else:
        for a, b in itertools.combinations(labels, 2):
            if a not in outlines or b not in outlines:
                ambiguous = True
                continue
            area, intersection = cv2.intersectConvexConvex(outlines[a], outlines[b])
            if area < policy.overlap_area_mm2:
                continue
            xy = intersection.reshape(-1, 2)
            involved.update((a, b))
            ordered = False
            for upper, lower in ((a, b), (b, a)):
                if upper not in poses:
                    continue
                up = poses[upper]
                lower_top = (_top_z(poses[lower], xy) if lower in poses
                             else np.full(len(xy), np.percentile(samples[lower].points[:, 2], 95)))
                if (np.all(_top_z(up, xy, bottom=True) >= lower_top - policy.support_tolerance_mm)
                        and np.mean(_top_z(up, xy) - lower_top) > policy.support_tolerance_mm):
                    blocked.add(lower)
                    ordered = True
                    break
            if not ordered:
                blocked.update((a, b))
                ambiguous = True
    # 아래 물품이 완전히 가려져도 알려진 두께보다 떠 있으면 정상 경로로 보내지 않는다.
    elevated = ({label for label, pose in poses.items() if raised_body(pose, plane, policy)}
                if plane is not None and not relations else set())
    active = involved | elevated
    candidates = tuple(sorted((label for label in active if label in poses and label not in blocked),
                              key=lambda label: -poses[label].top[2]))
    if candidates:
        # 아래 물체를 잡을 계획이 없는데 그 물체의 가림/자세 변동으로 상부를 막지 않는다.
        # 실제로 잡을 상부 후보의 기존 추가 자세 기준은 완화하지 않는다.
        reasons = {label: surface_stability_reason(samples[label], policy) for label in candidates}
        stable_candidates = tuple(label for label in candidates if not reasons[label])
        if stable_candidates:
            return TrayAnalysis("overlap", poses, stable_candidates, labels)
        return TrayAnalysis("uncertain", poses, (), labels, "; ".join(reasons.values()))
    # 실제 스캔의 확정 관계는 파지 대상에만 표면 검증을 적용한다. 대상 실패는 보류한다.
    if relations:
        return TrayAnalysis("uncertain", poses, (), labels,
                            "; ".join(bad.get(label, "") for label in involved if bad.get(label))
                            or "확인된 상부 물품의 유효 표면을 다시 확인해 주세요.")
    if bad or ambiguous or active or observation.unlabelled_foreground:
        return TrayAnalysis("uncertain", poses, (), labels,
                            "; ".join(bad.values()) or "미인식 물체가 있거나 상부 물체를 확정하지 못했습니다.")
    original_labels = {item.label for item in (observation.scan_detections or ())}
    original_accepted = (observation.scan_detections is not None and not observation.scan_error
                         and set(labels) <= original_labels)
    if not original_accepted:
        # 기존 정상 스캔의 성공 자료가 없는 독립 계산에서는 불안정 자료를 정상으로 만들지 않는다.
        reasons = [surface_stability_reason(sample, policy) for sample in observation.items]
        if any(reasons):
            return TrayAnalysis("uncertain", poses, (), labels, "; ".join(filter(None, reasons)))
    # 정상 경로의 안정성은 원래 scan_items()가 확인한 결과를 따른다.
    return TrayAnalysis("clear", poses, (), labels)
