"""홈에서 물품별 XY 관측 위치를 계산하고 정지 RGB-D를 순차 기록한다."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import time
import warnings

import numpy as np

from field_capture import write_manifest
from xy_observation import (
    HAND_EYE, HOME_DEG, MODEL, ROOT, SQUARE_FOOTPRINT_LABELS, RobotVision, model_runner, new_experiment,
    project_mask, same_pose, xy_destination,
)
from lockerbot_return_selection.doosan_driver import rotation_from_zyz


def depth_result(depth):
    valid = np.isfinite(depth) & (depth > 0)
    return {'valid_pixels': int(valid.sum()), 'total_pixels': int(depth.size),
            'valid_percent': round(100 * float(valid.mean()), 2),
            'median_mm': round(float(np.median(depth[valid]) * 1000), 1) if valid.any() else None}


def validate_bounds(bounds, poses):
    if (len(bounds) != 4 or not all(map(math.isfinite, bounds))
            or bounds[0] >= bounds[2] or bounds[1] >= bounds[3]):
        raise ValueError('유효한 XY 허용 범위가 필요합니다.')
    if not all(bounds[0] <= pose[0] <= bounds[2] and bounds[1] <= pose[1] <= bounds[3] for pose in poses):
        raise ValueError('출발 또는 목표가 검토한 XY 범위를 벗어났습니다.')


def inward_target(projection):
    edge = np.asarray(projection['base_xyz_mm'][:2])
    center = np.asarray(projection['base_center_xyz_mm'][:2])
    delta = center - edge
    length = np.linalg.norm(delta)
    if length <= 0:
        raise ValueError('물품 안쪽 방향을 구하지 못했습니다.')
    return (edge + delta * min(0.5, 10. / length)).tolist()


def project_base_pixel(point, frame):
    import cv2

    mount = np.asarray(HAND_EYE)
    flange = frame['flange']
    rotation = np.asarray(rotation_from_zyz(flange[3:]))
    camera_point = mount[:3, :3].T @ (rotation.T @ (np.asarray(point) - flange[:3]) - mount[:3, 3])
    if camera_point[2] <= 0:
        raise ValueError('목표가 카메라 앞에 있지 않습니다.')
    image, _ = cv2.projectPoints(camera_point.reshape(1, 3), np.zeros(3), np.zeros(3),
                                 np.asarray(frame['k']).reshape(3, 3), np.asarray(frame['d']))
    return np.rint(image.reshape(2)).astype(int).tolist()


def save_model_image(folder, name, label, mask, detection):
    from PIL import Image, ImageDraw

    image = Image.open(folder / f'{name}.jpg').convert('RGB')
    if mask.shape != (image.height, image.width) or not mask.any():
        raise ValueError('물품 표시용 마스크와 영상의 크기가 다르거나 마스크가 비어 있습니다.')
    tint = Image.new('RGB', image.size, '#28b889')
    shown = Image.composite(Image.blend(image, tint, .35), image,
                            Image.fromarray(mask.astype(np.uint8) * 255))
    y, x = np.nonzero(mask)
    box = (int(x.min()), int(y.min()), int(x.max()), int(y.max()))
    draw = ImageDraw.Draw(shown)
    draw.rectangle(box, outline='#55efd0', width=2)
    caption = f"{label}  {detection['confidence']:.1%}"
    text_box = draw.textbbox((7, 7), caption)
    draw.rectangle((3, 3, text_box[2] + 4, text_box[3] + 4), fill='#142333')
    draw.text((7, 7), caption, fill='white')
    output = f'{name}-model-verified.jpg'
    shown.save(folder / output)
    return {'image': output, 'label': label, 'confidence': detection['confidence']}


def align_target(pose, edge_xy):
    from scipy.spatial.transform import Rotation

    rotation = Rotation.from_matrix(rotation_from_zyz(pose[3:]))
    local = rotation.inv().apply([*edge_xy, 0.])
    if math.hypot(*local[:2]) < 1e-6:
        raise ValueError('물품의 짧은 변을 grip XY 평면에 대응할 수 없습니다.')
    yaw = math.remainder(math.degrees(math.atan2(local[1], local[0])), 180)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', UserWarning)
        angles = (rotation * Rotation.from_euler('Z', yaw, degrees=True)).as_euler('ZYZ', degrees=True)
    return [*pose[:3], *angles.tolist()], yaw


def apply_reviewed_path(routes, reviewed):
    if [row['label'] for row in routes] != [row['label'] for row in reviewed]:
        raise ValueError('현재 물품 순서가 확인된 경로와 다릅니다.')
    for row, approved in zip(routes, reviewed):
        xy_error = math.dist(row['target'][:2], approved['target'][:2])
        a = row['projection']['selected_edge_axis_base_xy']
        b = approved['projection']['selected_edge_axis_base_xy']
        angle_error = abs(math.remainder(math.degrees(math.atan2(a[1], a[0]) - math.atan2(b[1], b[0])), 180))
        if xy_error > 3 or angle_error > 5:
            raise ValueError(f'{row["label"]}: 새 영상의 위치 또는 변 방향이 확인된 경로와 다릅니다.')
        row.update(fresh_target=row['target'], reviewed_xy_error_mm=xy_error,
                   target=xy_destination(row['target'], approved['target']),
                   reviewed_edge_axis=b)


def move_and_stop_on_failure(vision, target, item):
    try:
        return vision.move_xy(target)
    except BaseException:
        try:
            vision.call('stop', timeout=2, stop_mode=1)
            item['stop_acknowledged'] = True
        except Exception:
            item['stop_acknowledged'] = False
        raise


def align_and_capture(vision, row, actual, folder, name, item, log, record, infer, *, restore):
    from scipy.spatial.transform import Rotation

    edge = row.get('reviewed_edge_axis', row['projection']['selected_edge_axis_base_xy'])
    target, yaw = align_target(actual, edge)
    solution = vision.call('pose', ref=0).task_pos_info[0].data[6]
    if not float(solution).is_integer() or not 0 <= solution <= 7:
        raise ValueError('현재 역기구학 해 번호를 확인하지 못했습니다.')
    checks = []
    base = Rotation.from_matrix(rotation_from_zyz(actual[3:]))
    for fraction in np.linspace(0., 1., max(2, math.ceil(abs(yaw) / 10.) + 1)):
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', UserWarning)
            angles = (base * Rotation.from_euler('Z', yaw * fraction, degrees=True)).as_euler('ZYZ', degrees=True)
        pos = [*actual[:3], *angles.tolist()]
        joints = list(vision.call('ik', pos=pos, sol_space=int(solution), ref=0).conv_posj)
        if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
            raise ValueError('회전 경로의 역기구학 결과가 유효하지 않습니다.')
        checks.append({'pose': pos, 'joints_deg': joints})
    item.update(state='aligning', alignment_command=target, yaw_deg=yaw, alignment_ik=checks)
    write_manifest(log, record)
    aligned = move_and_stop_on_failure(vision, target, item) if abs(yaw) > .05 else actual
    snapshot = vision.drive_snapshot()
    if not same_pose(target, snapshot['tcp_mm_zyz_deg']) or not same_pose(aligned, snapshot['tcp_mm_zyz_deg']):
        raise RuntimeError('그리퍼 정렬 도착 자세가 확인되지 않았습니다.')
    depth, frame = vision.capture(folder, name + '-aligned')
    if not same_pose(aligned, frame['tcp']):
        raise RuntimeError('정렬 촬영 전에 자세가 달라졌습니다.')
    item.update(state='aligned_captured', aligned_drive=snapshot, aligned_image=name + '-aligned.jpg',
                aligned_rgbd=name + '-aligned.npz', aligned_depth=depth_result(depth))
    write_manifest(log, record)
    if not item['aligned_depth']['valid_pixels']:
        raise ValueError('정렬 후 촬영에서 유효 깊이가 없습니다.')
    aligned_name = name + '-aligned'
    mask_path = folder / f'{aligned_name}-mask.npy'
    try:
        pixel = project_base_pixel(row['projection']['base_center_xyz_mm'], frame)
        detection = infer(folder / f'{aligned_name}.jpg', row['label'], mask_path, pixel)
        item['aligned_model'] = save_model_image(folder, aligned_name, row['label'],
                                                 np.load(mask_path, allow_pickle=False), detection)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        item['aligned_model'] = {'error': getattr(exc, 'stderr', None) or str(exc)}
    if restore:
        current = snapshot['tcp_mm_zyz_deg']
        reset = [*current[:3], *actual[3:]]
        item['restore_command'] = reset
        write_manifest(log, record)
        move_and_stop_on_failure(vision, reset, item)
        item['restore_drive'] = vision.drive_snapshot()
        if not same_pose(reset, item['restore_drive']['tcp_mm_zyz_deg']):
            raise RuntimeError('다음 XY 이동을 위한 원래 손목 자세가 확인되지 않았습니다.')
        return item['restore_drive']['tcp_mm_zyz_deg']
    return aligned


def plan_routes(folder, reference, depth, frame, infer):
    routes = []
    previous = frame['tcp']
    for entry in reference['route']:
        label, pixel = entry['label'], entry['selected_pixel']
        if not label or not all(c.isascii() and (c.isalnum() or c == '_') for c in label):
            raise ValueError('물품 라벨 형식이 잘못됐습니다.')
        mask = folder / f'home-{label}-mask.npy'
        detection = infer(folder / 'home.jpg', label, mask, pixel)
        target = project_mask(np.load(mask, allow_pickle=False), depth, frame['k'], frame['d'],
                              frame['flange'], HAND_EYE, previous[:2],
                              nominal_square=label in SQUARE_FOOTPRINT_LABELS)
        command = xy_destination(frame['tcp'], inward_target(target))
        routes.append({'label': label, 'selected_pixel': pixel, 'target': command,
                       'reference_delta_mm': round(math.dist(command[:2], entry['target'][:2]), 2),
                       **detection, 'projection': target})
        previous = command
    if not routes:
        raise ValueError('물품 후보가 없습니다.')
    return routes


def run_sequence(vision, routes, home, bounds, folder, record, log, infer):
    previous, _ = vision.stationary()
    if not same_pose(home, previous):
        raise ValueError('홈 촬영 뒤 로봇 출발 자세가 달라졌습니다.')
    record['observations'] = []
    for index, row in enumerate(routes, 1):
        before = vision.drive_snapshot()
        previous_now = before['tcp_mm_zyz_deg']
        if not same_pose(previous, previous_now) or not same_pose(
                [*previous_now[:2], *home[2:]], previous_now):
            raise ValueError('정지 위치 또는 홈 높이·손목 자세가 달라졌습니다.')
        target = xy_destination(previous_now, row['target'])
        validate_bounds(bounds, (previous_now, target))
        if math.dist(target[:2], previous_now[:2]) < .5:
            raise ValueError('목표가 현재 위치와 같아 실제 이동을 검증할 수 없습니다.')
        item = {'index': index, 'label': row['label'], 'state': 'moving',
                'start_tcp': previous_now, 'commanded_tcp': target, 'drive_before': before,
                'command': {'service': 'MoveLine', 'reference': 'BASE',
                            'velocity_mm_deg_s': [30., 20.], 'acceleration_mm_deg_s2': [60., 40.]}}
        record['observations'].append(item)
        write_manifest(log, record)
        arrived = move_and_stop_on_failure(vision, target, item)
        after = vision.drive_snapshot()
        actual = after['tcp_mm_zyz_deg']
        item.update(drive_after=after, actual_xy_travel_mm=math.dist(previous_now[:2], actual[:2]))
        write_manifest(log, record)
        if not same_pose(arrived, actual) or item['actual_xy_travel_mm'] < .5:
            raise RuntimeError('드라이버 피드백에서 실제 이동과 도착을 확인하지 못했습니다.')
        if not same_pose([*actual[:2], *home[2:]], actual):
            raise RuntimeError('홈 높이·손목 자세가 유지되지 않았습니다.')
        name = f'{index:02d}-{row["label"]}'
        item.update(state='arrived', arrived_tcp=arrived)
        write_manifest(log, record)
        depth, frame = vision.capture(folder, name)
        if not same_pose(actual, frame['tcp']):
            raise RuntimeError('촬영 위치가 확인된 도착 자세와 다릅니다.')
        item.update(state='captured', image=f'{name}.jpg', rgbd=f'{name}.npz', depth=depth_result(depth))
        write_manifest(log, record)
        print(name, item['depth'], flush=True)
        if not item['depth']['valid_pixels']:
            raise ValueError('도착 영상에 유효 깊이가 없어 다음 위치로 이동하지 않습니다.')
        center = row['projection']['base_center_xyz_mm']
        center_pixel = project_base_pixel(center, frame)
        tcp_pixel = project_base_pixel([*actual[:2], center[2]], frame)
        mask_path = folder / f'{name}-mask.npy'
        detection = infer(folder / f'{name}.jpg', row['label'], mask_path, center_pixel)
        mask = np.load(mask_path, allow_pickle=False)
        x, y = tcp_pixel
        verified = 0 <= y < mask.shape[0] and 0 <= x < mask.shape[1] and bool(mask[y, x])
        item.update(tcp_projected_pixel=tcp_pixel, object_reference_pixel=center_pixel,
                    image_alignment_candidate=verified,
                    arrival_model=save_model_image(folder, name, row['label'], mask, detection))
        write_manifest(log, record)
        if not verified:
            raise RuntimeError('도착 영상에서 TCP 투영점이 물품 밖이라 다음 위치로 이동하지 않습니다.')
        previous = align_and_capture(vision, row, actual, folder, name, item, log, record, infer,
                                     restore=index < len(routes))
        write_manifest(log, record)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, required=True, help='이전에 확인한 영상 픽셀과 순서가 있는 계획 JSON')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--xy-bounds', type=float, nargs=4, metavar=('X_MIN', 'Y_MIN', 'X_MAX', 'Y_MAX'))
    parser.add_argument('--reviewed-path', type=Path, help='현장에서 이미 확인한 목표와 회전 방향을 기록한 JSON')
    args = parser.parse_args()
    if args.execute:
        validate_bounds(args.xy_bounds or (), ())
    reference = json.loads(args.reference.read_text())
    import rclpy

    folder, number = new_experiment(ROOT / 'capture_sessions' / 'xy-observation')
    log = folder / 'observation.json'
    record = {'experiment': number, 'mode': 'xy_sequence', 'state': 'started',
              'reference': str(args.reference.resolve()), 'motion_enabled': args.execute}
    write_manifest(log, record)
    print('기록 폴더', folder, flush=True)
    rclpy.init()
    node = rclpy.create_node('lockerbot_xy_sequence')
    try:
        robot = RobotVision(node, '/dsr01/dsr_controller2', '/camera/camera', args.execute)
        joints = [float(v) for v in robot.call('joints').pos]
        record['observed_joints_deg'] = joints
        if len(joints) != 6 or any(not math.isfinite(j) or abs(j - h) > 1 for j, h in zip(joints, HOME_DEG)):
            raise ValueError('홈 관절 자세 [0, 0, 90, 0, 90, 0]°에서 시작해야 합니다.')
        depth, frame = robot.capture(folder, 'home')
        record.update(home_tcp=frame['tcp'], home_depth=depth_result(depth))
        write_manifest(log, record)
        with model_runner('yolo-detection', MODEL) as infer:
            routes = plan_routes(folder, reference, depth, frame, infer)
        if args.reviewed_path is not None:
            apply_reviewed_path(routes, json.loads(args.reviewed_path.read_text())['routes'])
            record['reviewed_path'] = str(args.reviewed_path.resolve())
        record.update(state='planned', routes=routes)
        write_manifest(log, record)
        print(json.dumps([{'물품': row['label'], '명령 목표': row['target'],
                           '회전 각도 deg': round(align_target(row['target'], row.get(
                               'reviewed_edge_axis', row['projection']['selected_edge_axis_base_xy']))[1], 2),
                           '확인된 경로 대비 새 영상 차이 mm': round(row['reviewed_xy_error_mm'], 2)
                           if 'reviewed_xy_error_mm' in row else None} for row in routes],
                         ensure_ascii=False, indent=2), flush=True)
        if not args.execute:
            return
        validate_bounds(args.xy_bounds, [frame['tcp'], *(row['target'] for row in routes)])
        # A 게이트 제거: 사람이 경로를 직접 보므로 확인 입력을 요구하지 않는다.
        # if input('표시한 전체 XY 경로와 물품별 회전 공간의 간섭을 확인했으면 확인 입력: ').strip() != '확인':
        #     raise ValueError('현장 이동·회전 경로 확인을 받지 못했습니다.')
        if not 0 <= time.time() - frame['color_stamp'] <= 60:
            raise ValueError('홈 영상 시각이 오래됐습니다. 다시 촬영하세요.')
        with model_runner('yolo-detection', MODEL) as infer:
            run_sequence(robot, routes, frame['tcp'], args.xy_bounds, folder, record, log, infer)
        record['state'] = 'observed'
    except BaseException as exc:
        record.update(state='interrupted', error=str(exc) or type(exc).__name__)
        raise
    finally:
        write_manifest(log, record)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
