"""현재 RGB-D 물체 영역으로 파지·빈 적치점을 계산한다. 장비 명령 없음."""
import hashlib
import json
import math
import time

import cv2
import numpy as np
from geometry_preview import multiply, pose_transform, rigid_matrix, inverse

DIMENSIONS_MM = {'car_key': (40, 83, 17), 'candy_can': (40, 76, 20),
                 'lip_balm': (18, 75, 18), 'ear_phone_case': (54, 54, 22)}


def transform_id(settings):
    return hashlib.sha256(json.dumps(settings['T_flange_color_optical'], sort_keys=True).encode()).hexdigest()


def packet_geometry(packet, settings, *, now=None, fresh=True):
    report = json.loads(str(packet['report_json']))
    pose = json.loads(str(packet['pose_json']))
    intr = json.loads(str(packet['intrinsics_json']))
    stamp = report['camera_frame_timestamp_ms'] / 1000
    now = time.time() if now is None else now
    if (not pose or pose.get('source') != 'actual_robot_monitoring' or pose.get('tcp_name') != 'grip'
            or pose.get('robot_state') != 1 or pose.get('motion_status') != 0
            or report.get('coordinate_frame') != 'realsense_color_optical_frame'
            or report.get('camera_timestamp_domain') != 'timestamp_domain.global_time'
            or abs(pose['received_at_unix'] - stamp) > .25
            or not math.isfinite(stamp) or stamp > now + .1 or fresh and now - stamp > 2):
        raise ValueError('정지 상태의 실제 로봇 자세와 2초 이내 RGB-D 영상이 필요합니다.')
    if settings.get('calibration_confirmed') is not True:
        raise ValueError('현재 장착에 해당하는 hand-eye 변환이 확인되지 않았습니다.')
    tcp, flange = pose_transform(pose['tcp_pos_mm_zyz_deg']), pose_transform(pose['flange_pos_mm_zyz_deg'])
    relative = np.array(multiply(inverse(flange), tcp))
    if (np.linalg.norm(relative[:3, 3] - [0, 0, .250]) > .002 or
            np.max(np.abs(relative[:3, :3] - np.eye(3))) > .02):
        raise ValueError('실제 grip TCP가 플랜지 기준 [0,0,250,0,0,0]과 다릅니다.')
    if any(abs(float(v)) > 1e-9 for v in intr['coeffs']):
        raise ValueError('현재 점군 계산은 왜곡 계수 0인 정렬 RGB-D 프로파일이 필요합니다.')
    depth = np.asarray(packet['depth_m'])
    if depth.shape != (intr['height'], intr['width']) or min(intr['fx'], intr['fy']) <= 0:
        raise ValueError('깊이 영상과 카메라 내부 파라미터의 크기가 다릅니다.')
    return report, pose, intr, np.array(multiply(flange, rigid_matrix(settings['T_flange_color_optical'])))


def cloud(depth, intr, transform, mask=None):
    valid = np.isfinite(depth) & (depth > .1) & (depth < 1.)
    if mask is not None:
        if mask.shape != depth.shape:
            raise ValueError('실제 물체 마스크와 깊이 영상 크기가 다릅니다.')
        valid &= mask.astype(bool)
    v, u = np.nonzero(valid)
    z = depth[v, u]
    camera = np.column_stack(((u - intr['ppx']) * z / intr['fx'],
                              (v - intr['ppy']) * z / intr['fy'], z))
    return camera @ transform[:3, :3].T + transform[:3, 3], u, v


def point_from_pixel(packet, pixel, settings):
    _, _, intr, transform = packet_geometry(packet, settings, fresh=False)
    u, v = (int(round(float(x))) for x in pixel)
    depth = packet['depth_m']
    if not 3 <= u < depth.shape[1] - 3 or not 3 <= v < depth.shape[0] - 3:
        raise ValueError('영상 가장자리에서 떨어진 유효 깊이 점을 선택하세요.')
    # 선택한 픽셀 자체의 실제 깊이를 쓴다. 다른 픽셀의 중앙 깊이를 끼워 넣지 않는다.
    z = float(depth[v, u])
    if not math.isfinite(z) or not .1 < z < 1:
        raise ValueError('선택한 픽셀의 실제 깊이가 없습니다. 옆의 유효 점을 선택하세요.')
    camera = np.array([(u - intr['ppx']) * z / intr['fx'], (v - intr['ppy']) * z / intr['fy'], z])
    return transform[:3, :3] @ camera + transform[:3, 3]


def surface_from_pixels(packet, pixels, settings, name):
    report, _, _, _ = packet_geometry(packet, settings, fresh=False)
    if name not in ('tray', 'drawer') or np.asarray(pixels).shape != (4, 2):
        raise ValueError('트레이 또는 열린 서랍 바닥의 테두리 안쪽 네 점을 순서대로 선택하세요.')
    points = np.array([point_from_pixel(packet, p, settings) for p in pixels])
    origin = points[0]
    a, b = points[1] - origin, points[3] - origin
    width, depth = np.linalg.norm(a), np.linalg.norm(b)
    x, y = a / width, b / depth
    if (abs(np.dot(x, y)) > .08 or np.linalg.norm(points[2] - (origin + a + b)) > .010
            or max(abs(points[:, 2] - points[:, 2].mean())) > .005):
        raise ValueError('수평 직사각형의 네 모서리가 아닙니다.')
    if name == 'drawer' and (not .234 <= width <= .262 or not .136 <= depth <= .164):
        raise ValueError('열린 서랍 내부 실측 259×161mm와 맞지 않습니다. 넓은 변부터 안쪽 모서리를 선택하세요.')
    if name == 'tray' and not (.15 <= width <= .8 and .15 <= depth <= .8):
        raise ValueError('트레이의 실제 바닥 영역을 선택하세요. 각 변 150~800mm를 지원합니다.')
    return dict(name=name, opening_command_mm=155. if name == 'drawer' else None,
                origin_m=origin.tolist(), x_axis=x.tolist(), y_axis=y.tolist(),
                width_m=float(width), depth_m=float(depth), floor_z_m=float(points[:, 2].mean()),
                serial=report['serial'], transform_id=transform_id(settings),
                observed_at=report['observed_at'], selected_pixels=pixels)


def validate_camera_checks(checks, settings, serial):
    if (checks.get('transform_id') != transform_id(settings) or checks.get('serial') != serial
            or len(checks.get('points', [])) < 3):
        raise ValueError('서로 떨어진 기준점 3개로 현재 카메라→BASE 오차를 먼저 확인하세요.')
    observed = np.array([p['camera_base_m'] for p in checks['points']])
    reference = np.array([p['reference_base_mm'] for p in checks['points']]) / 1000
    if (observed.shape != reference.shape or observed.shape[1] != 3 or not np.isfinite(reference).all()
            or not np.isfinite(observed).all() or np.linalg.svd(reference - reference.mean(axis=0))[1][1] < .02):
        raise ValueError('기준점은 한 줄에 몰리지 않은 실제 BASE 위치여야 합니다.')
    error = np.linalg.norm(observed - reference, axis=1)
    if float(error.max()) > .003:
        raise ValueError(f'현재 카메라→BASE 기준점 최대 오차 {error.max()*1000:.1f}mm가 3mm를 넘습니다.')
    return float(error.max())


def local(points, surface):
    delta = points - np.array(surface['origin_m'])
    return np.column_stack((delta @ surface['x_axis'], delta @ surface['y_axis']))


def inside(points, surface, margin=0.):
    xy = local(points, surface)
    return ((xy[:, 0] >= margin) & (xy[:, 0] <= surface['width_m'] - margin) &
            (xy[:, 1] >= margin) & (xy[:, 1] <= surface['depth_m'] - margin))


def footprint(center, angle, width, length, surface):
    short = np.array([math.cos(angle), math.sin(angle), 0.])
    long = np.array([-short[1], short[0], 0.])
    # 최대 그리퍼 폭과 물품의 투영 면적을 함께 검사한다.
    a, b = max(.149, width) / 2, max(.036, length) / 2
    corners = np.array([center + i*a*short + j*b*long for i in (-1, 1) for j in (-1, 1)])
    return bool(inside(corners, surface, .008).all())


def floor_visible(packet, intr, transform, center, angle, width, length, ignore_mask=None):
    a = np.array([math.cos(angle), math.sin(angle), 0.])
    b = np.array([-a[1], a[0], 0.])
    points = np.array([center + x*a + y*b
        for x in np.linspace(-max(.149, width)/2, max(.149, width)/2, 21)
        for y in np.linspace(-max(.036, length)/2, max(.036, length)/2, 15)])
    camera = (points - transform[:3, 3]) @ transform[:3, :3]
    if np.any(camera[:, 2] <= .1):
        return False
    u = np.rint(intr['fx']*camera[:, 0]/camera[:, 2] + intr['ppx']).astype(int)
    v = np.rint(intr['fy']*camera[:, 1]/camera[:, 2] + intr['ppy']).astype(int)
    if np.any((u < 0) | (u >= intr['width']) | (v < 0) | (v >= intr['height'])):
        return False
    actual = packet['depth_m'][v, u]
    valid = np.isfinite(actual) & (np.abs(actual - camera[:, 2]) < .004)
    if ignore_mask is not None:
        ignored = ignore_mask[v, u].astype(bool)
        if np.mean(~ignored) < .2:
            return False
        valid = valid[~ignored]
    return bool(np.mean(valid) >= .98)


def estimate(packet, settings, workspace, checks, request, *, now=None):
    report, pose, intr, transform = packet_geometry(packet, settings, now=now)
    error = validate_camera_checks(checks, settings, report['serial'])
    surface = workspace[request['surface']]
    if request['surface'] == 'drawer' and surface.get('opening_command_mm') != 155:
        raise ValueError('원본 +155mm 열림 상태에서 서랍 작업 영역을 다시 지정하세요.')
    if surface['serial'] != report['serial'] or surface['transform_id'] != transform_id(settings):
        raise ValueError('저장된 작업 영역의 카메라·보정값이 현재와 다릅니다.')
    points, _, _ = cloud(packet['depth_m'], intr, transform)
    region = points[inside(points, surface)]
    floor = surface['floor_z_m']
    floor_points = region[np.abs(region[:, 2] - floor) < .004]
    if len(floor_points) < 200:
        raise ValueError('선택 영역 바닥의 최신 깊이가 부족합니다.')
    floor_now = float(np.median(floor_points[:, 2]))
    floor_noise = float(np.quantile(np.abs(floor_points[:, 2] - floor_now), .95))
    if floor_noise > .0025:
        raise ValueError('바닥의 깊이 편차가 커서 TCP 하강 높이를 정할 수 없습니다.')
    if abs(floor_now - floor) > .003:
        raise ValueError('바닥 위치가 기록 때와 다릅니다. 작업 영역을 다시 확인하세요.')
    label = request['label']
    if label not in DIMENSIONS_MM:
        raise ValueError('현재 학습된 소지품 네 종류만 지원합니다.')
    nominal_width, nominal_length, nominal_height = [v/1000 for v in DIMENSIONS_MM[label]]
    detections = report['detections']
    kind = request['kind']
    tool_axis = request.get('finger_axis_tool_deg')
    if type(tool_axis) not in (int,float) or not math.isfinite(tool_axis) or not -180 <= tool_axis <= 180:
        raise ValueError('확인한 그리퍼 개폐 축 각도가 필요합니다.')
    beta = math.radians(tool_axis)
    if kind == 'pick':
        masks = np.asarray(packet['masks'])
        if masks.shape != (len(detections), *packet['depth_m'].shape):
            raise ValueError('현재 영상과 같은 시각의 원본 물체 마스크가 필요합니다.')
        candidates = []
        for i, detection in enumerate(detections):
            if detection['label'] != label or detection['confidence'] < .9 or not detection['depth_valid']:
                continue
            foreground, fu, fv = cloud(packet['depth_m'], intr, transform, masks[i])
            belongs = inside(foreground, surface)
            if len(foreground) == 0 or np.mean(belongs) < .95:
                continue
            foreground = foreground[belongs]
            fu, fv = fu[belongs], fv[belongs]
            valid_height = ((foreground[:, 2] > floor_now + .004) &
                            (foreground[:, 2] < floor_now + nominal_height + .015))
            foreground, fu, fv = foreground[valid_height], fu[valid_height], fv[valid_height]
            if len(foreground) >= 60:
                candidates.append((detection, foreground, fu, fv, i))
        if len(candidates) != 1:
            raise ValueError(f'선택 영역에 유효한 {label} 물품이 정확히 하나 있어야 합니다. 현재 {len(candidates)}개')
        detection, foreground, fu, fv, mask_index = candidates[0]
        center = np.median(foreground, axis=0)
        _, vectors = np.linalg.eigh(np.cov(foreground[:, :2].T))
        short = vectors[:, 0]
        angle = math.atan2(float(short[1]), float(short[0]))
        rotation = np.array(pose_transform(pose['tcp_pos_mm_zyz_deg']))[:3, :3]
        closing_axis = rotation @ np.array([math.cos(beta), math.sin(beta), 0.])
        current_angle = math.atan2(closing_axis[1], closing_axis[0])
        angle = current_angle + math.remainder(angle - current_angle, math.pi)
        axes = np.column_stack((short, np.array([-short[1], short[0]])))
        coordinates = (foreground[:, :2] - center[:2]) @ axes
        lo, hi = np.quantile(coordinates, [.03, .97], axis=0)
        width, length = hi - lo
        center[:2] += axes @ ((lo + hi)/2)
        height = float(np.quantile(foreground[:, 2], .8) - floor_now)
        if (not .65*nominal_width < width < 1.3*nominal_width or
                not .65*nominal_length < length < 1.3*nominal_length or not .007 < height < .045):
            raise ValueError('CV 점군의 물품 치수가 실측 범위와 다릅니다.')
        if width + .016 > .080:
            raise ValueError('실측 물품 폭에 여유를 더하면 현재 80mm 개방 폭을 넘습니다.')
        distances = cv2.distanceTransform(masks[mask_index].astype(np.uint8), cv2.DIST_L2, 5)
        scores = distances[fv, fu]*packet['depth_m'][fv, fu]/intr['fx'] - .1*np.linalg.norm(foreground[:, :2] - center[:2], axis=1)
        chosen = int(np.argmax(scores))
        if distances[fv[chosen], fu[chosen]]*packet['depth_m'][fv[chosen], fu[chosen]]/intr['fx'] < .004:
            raise ValueError('물체 내부의 안정적인 파지 영역을 찾지 못했습니다.')
        center[:2] = foreground[chosen, :2]
        offsets = (foreground[:, :2] - center[:2]) @ axes
        held_width, held_length = 2*np.quantile(np.abs(offsets), .99, axis=0)
        # 닫힌 끝점=grip을 최저점으로 사용한다. 임의로 바닥보다 낮추지 않는다.
        tip_clearance = max(.004, error + floor_noise + .002)
        measured_gap = request.get('pick_tcp_above_bottom_mm')
        if type(measured_gap) not in (int,float) or not math.isfinite(measured_gap) or not 3<=measured_gap<=35:
            raise ValueError('실측한 grip TCP와 파지한 물품 바닥의 높이 차이가 필요합니다.')
        if measured_gap/1000 < tip_clearance:
            raise ValueError('실측 파지 높이가 카메라 오차·바닥 여유보다 작습니다. 보정·파지 위치를 확인하세요.')
        center[2] = floor_now + measured_gap/1000
        if not footprint(center, angle, held_width, held_length, surface):
            raise ValueError('현재 물품 위치에서 그리퍼·물품의 테두리 여유가 부족합니다.')
        floor_center = center.copy(); floor_center[2] = floor_now
        own_object = cv2.dilate(masks[mask_index].astype(np.uint8), np.ones((7, 7), np.uint8))
        if not floor_visible(packet, intr, transform, floor_center, angle, held_width, held_length, own_object):
            raise ValueError('물품 주변 손가락 진입 영역에 장애물 또는 확인되지 않은 깊이가 있습니다.')
        # 제자리 프리셋에서 짧은 축으로 집는다. 화면 대표 픽셀을 그대로 파지점으로 쓰지 않는다.
        evidence = dict(confidence=detection['confidence'], measured_width_mm=float(width*1000),
                        measured_length_mm=float(length*1000), measured_height_mm=height*1000,
                        grasp_pixel=[int(fu[chosen]), int(fv[chosen])],
                        held_width_m=float(held_width), held_length_m=float(held_length))
    elif kind == 'place':
        width, length = float(request['held_width_m']), float(request['held_length_m'])
        if not (.5*nominal_width <= width <= 2*nominal_width and .5*nominal_length <= length <= 2*nominal_length):
            raise ValueError('실제 CV 집기에서 구한 물품 점유 크기가 필요합니다.')
        axis = surface['x_axis']
        angle = math.atan2(axis[1], axis[0])
        rotation = np.array(pose_transform(pose['tcp_pos_mm_zyz_deg']))[:3, :3]
        closing_axis = rotation @ np.array([math.cos(beta), math.sin(beta), 0.])
        current_angle = math.atan2(closing_axis[1], closing_axis[0])
        angle = current_angle + math.remainder(angle - current_angle, math.pi)
        occupied = region[region[:, 2] > floor_now + .004]
        center = None
        for x in (.5, .4, .6):
            for y in (.5, .4, .6):
                candidate = np.array(surface['origin_m']) + x*surface['width_m']*np.array(surface['x_axis']) + y*surface['depth_m']*np.array(surface['y_axis'])
                candidate[2] = floor_now
                if not footprint(candidate, angle, width, length, surface):
                    continue
                if not floor_visible(packet, intr, transform, candidate, angle, width, length):
                    continue
                delta = occupied[:, :2] - candidate[:2]
                a = np.array([math.cos(angle), math.sin(angle)])
                b = np.array([-a[1], a[0]])
                if np.any((np.abs(delta @ a) < max(.149, width)/2 + .008) &
                          (np.abs(delta @ b) < max(.036, length)/2 + .008)):
                    continue
                center = candidate
                break
            if center is not None:
                break
        if center is None:
            raise ValueError('물품·그리퍼가 들어갈 빈 적치 영역을 현재 깊이 영상에서 찾지 못했습니다.')
        # 집은 뒤 최저 TCP와 실제 바닥 사이 높이를 유지해 물품 바닥이 바닥에 닿기 전에 해제한다.
        above_bottom = float(request['tcp_above_item_bottom_m'])
        if not .003 <= above_bottom <= .035:
            raise ValueError('현재 CV 집기에서 구한 TCP와 물품 바닥 간 높이가 필요합니다.')
        center[2] = floor_now + above_bottom + .002
        evidence = dict(free_depth_points=len(floor_points))
    else:
        raise ValueError('지원하지 않는 CV 요청입니다.')
    # 실제 장착된 손가락 개폐 축의 툴 XY 각도까지 회전에 반영한다.
    a_deg = math.remainder(math.degrees(angle) + tool_axis + 180, 360)
    return dict(request_id=request['request_id'], kind=kind, surface=request['surface'], label=label,
                created_at_unix=time.time() if now is None else now, camera_stamp=report['camera_frame_timestamp_ms']/1000,
                serial=report['serial'], observed_tcp=pose['tcp_pos_mm_zyz_deg'],
                target_mm_zyz_deg=[*(center*1000).tolist(), a_deg, 180., 0.],
                floor_z_mm=floor_now*1000, tcp_above_item_bottom_m=float(center[2]-floor_now),
                calibration_error_mm=error*1000, finger_axis_tool_deg=tool_axis, **evidence)
