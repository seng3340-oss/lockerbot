"""매 실행의 새 RGB-D만 사용해 물품을 집었다가 같은 자리에 놓는 실기 시퀀스."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import time

import numpy as np

from field_capture import write_manifest
from lockerbot_return_selection.exception_manager import Action, Context, ExceptionManager, load_policy
from lockerbot_return_selection.safety_stop import SafetyStop, StopSettings
from lockerbot_return_selection.grasp_calibration import load_grasp_calibration
from lockerbot_return_selection.doosan_driver import rotation_from_zyz
from xy_observation import (
    HAND_EYE, HOME_DEG, MODEL, ROOT, SQUARE_FOOTPRINT_LABELS, RobotVision,
    model_runner, new_experiment, project_mask, same_pose, xy_destination,
)
from xy_observation_sequence import (
    align_target, depth_result, inward_target, project_base_pixel, save_model_image,
)


LABELS = ('ear_phone_case', 'car_key', 'candy_can', 'lip_balm')
EXPECTED_WIDTH_MM = {'ear_phone_case': 54., 'car_key': 40., 'candy_can': 40., 'lip_balm': 18.}
MEASURED_SUCCESS_WIDTH_MM = {'candy_can': (48., 52.), 'lip_balm': (26., 32.)}
# 홈 높이에서 물품을 관측할 수 있는 영역과 실제 파지 허용 영역을 분리한다.
# 관측 영역은 카메라 탐색에만 사용하며, 파지 이동은 별도의 작업 범위로 제한한다.
OBSERVATION_XY_BOUNDS = (190., -60., 600., 220.)
GRASP_XY_BOUNDS = (190., -60., 800., 220.)


class ItemFailure(RuntimeError):
    """장비 전체가 아니라 현재 물품만 건너뛸 수 있는 실패."""


class SafetyAbort(RuntimeError):
    """안전예외 정지·잠금이 발생해 시퀀스를 더 진행하지 않는다."""


class VisionSafetyTransport:
    """RobotVision.call을 STEP 6-4 SafetyStop 통신 계약에 맞춘다."""

    def __init__(self, vision):
        self.vision = vision

    def call(self, key, fields, timeout):
        if key == 'move_stop':
            return self.vision.call('stop', timeout=timeout, stop_mode=fields['stop_mode'])
        if key == 'check_motion':
            return self.vision.call('motion', timeout=timeout)
        if key == 'get_robot_state':
            return self.vision.call('state', timeout=timeout)
        raise KeyError(f'안전 정지 어댑터에 없는 서비스: {key}')


class SafetyGuard:
    """실행 시점 B 실패를 STEP 6-3 판정과 STEP 6-4 정지·잠금으로 연결한다."""

    def __init__(self, vision):
        self.manager = ExceptionManager(load_policy(ROOT / 'config/exception_policy.yaml'))
        self.stop = SafetyStop(VisionSafetyTransport(vision), StopSettings(stop_mode=0))

    def apply(self, exception_id, *, item_id, stage, item=None):
        context = Context(task_id='depth_grasp_same_place', item_id=item_id, stage=stage,
                          deadline=time.monotonic() + 30., moving=True,
                          physical_state_known=False, stopped_confirmed=False,
                          safe_to_retry_motion=False, safe_to_skip=False)
        decision = self.manager.handle_exception(exception_id, context)
        result = self.stop.snapshot()
        if decision.stop_required or decision.lock_required:
            result = self.stop.apply_decision(decision)
        if decision.action == Action.DIAGNOSE:
            result = self.stop.diagnose_once()
        if item is not None:
            item['safety_exception'] = {
                'id': decision.exception_id, 'action': decision.action.value,
                'stop_state': getattr(getattr(result, 'state', None), 'value', None),
                'stop_confirmed': getattr(result, 'stop_confirmed', False),
                'admin_required': getattr(result, 'admin_required', False),
            }
        return decision, result


def camera_points(mask, depth_m, frame):
    import cv2

    y, x = np.nonzero(mask & np.isfinite(depth_m) & (depth_m > 0))
    if len(x) < 50:
        raise ItemFailure('바닥 깊이 픽셀이 부족합니다.')
    rays = cv2.undistortPoints(np.column_stack((x, y)).astype(np.float64),
                              np.asarray(frame['k']).reshape(3, 3),
                              np.asarray(frame['d'])).reshape(-1, 2)
    z = depth_m[y, x] * 1000.
    return np.column_stack((rays * z[:, None], z))


def camera_to_base(points, frame):
    mount = np.asarray(HAND_EYE)
    flange_rotation = np.asarray(rotation_from_zyz(frame['flange'][3:]))
    local = points @ mount[:3, :3].T + mount[:3, 3]
    return local @ flange_rotation.T + frame['flange'][:3]


def estimate_floor_z(mask, depth_m, frame):
    """물품 마스크 바깥 고리의 깊이로 작업면 BASE Z를 계산한다."""
    import cv2

    binary = mask.astype(np.uint8)
    outer = cv2.dilate(binary, np.ones((45, 45), np.uint8)).astype(bool)
    inner = cv2.dilate(binary, np.ones((11, 11), np.uint8)).astype(bool)
    ring = outer & ~inner
    points = camera_to_base(camera_points(ring, depth_m, frame), frame)
    z = points[:, 2]
    median = float(np.median(z))
    mad = float(np.median(np.abs(z - median)))
    kept = z[np.abs(z - median) <= max(1.5, 3 * mad)]
    if len(kept) < 50:
        raise ItemFailure('작업면 깊이의 일관된 표본이 부족합니다.')
    return float(np.median(kept)), int(len(kept)), float(np.std(kept))


def grasp_geometry(projection, floor_z, aligned_zyz, calibration, clearance_mm=10.,
                   extra_depth_mm=8.):
    surface = float(projection['base_center_xyz_mm'][2])
    height = surface - floor_z
    if not 5. <= height <= 35.:
        raise ItemFailure(f'물품 높이 {height:.1f}mm가 허용 범위 밖입니다.')
    center = projection['base_center_xyz_mm']
    corrected_center = list(calibration.corrected_xyz(
        (center[0], center[1], (surface + floor_z) / 2), aligned_zyz))
    corrected_center[2] -= extra_depth_mm
    offset = calibration.base_offset(aligned_zyz)
    corrected_surface = surface + offset[2]
    approach = corrected_surface + clearance_mm
    if not (-10. <= corrected_center[2] <= 60. and 5. <= approach - corrected_center[2] <= 40.):
        raise ItemFailure('보정된 파지 Z 또는 접근 간격이 허용 범위 밖입니다.')
    return {
        'raw_floor_z_mm': floor_z, 'raw_surface_z_mm': surface, 'height_mm': height,
        'tcp_base_offset_mm': list(offset), 'corrected_center_xyz_mm': list(corrected_center),
        'approach_z_mm': approach, 'clearance_mm': clearance_mm,
        'extra_depth_mm': extra_depth_mm,
    }


def width_matches(label, width_mm):
    if label in MEASURED_SUCCESS_WIDTH_MM:
        lower, upper = MEASURED_SUCCESS_WIDTH_MM[label]
        return lower <= width_mm <= upper
    expected = EXPECTED_WIDTH_MM[label]
    return expected * .75 <= width_mm <= expected * 1.25


class Hardware:
    def __init__(self, node):
        from dsr_msgs2.srv import MoveJoint
        from pymodbus.client import ModbusTcpClient

        self.node = node
        self.home_client = node.create_client(MoveJoint, '/dsr01/dsr_controller2/motion/move_joint')
        self.MoveJoint = MoveJoint
        self.force_tenths_n = 200
        self.modbus = ModbusTcpClient('192.168.1.1', port=502, timeout=1, retries=0)
        if not self.modbus.connect():
            raise ConnectionError('RG2 Modbus 수신 연결 실패')

    def close(self):
        self.modbus.close()

    def service(self, client, request, timeout=30):
        import rclpy

        if not client.wait_for_service(timeout_sec=2):
            raise ConnectionError('필수 ROS 서비스가 없습니다.')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None or future.result().success is not True:
            raise RuntimeError('ROS 장비 명령이 실패했습니다.')
        return future.result()

    def home(self):
        request = self.MoveJoint.Request(pos=list(HOME_DEG), vel=30., acc=60., time=0., radius=0.,
                                         mode=0, blend_type=0, sync_type=0)
        self.service(self.home_client, request)

    def raw_grip(self):
        try:
            response = self.modbus.read_holding_registers(address=258, count=18, device_id=65)
        except TypeError:
            # 팀의 구버전 PyModbus 3.9.x도 같은 실행기를 사용할 수 있게 한다.
            response = self.modbus.read_holding_registers(address=258, count=18, slave=65)
        if response.isError() or len(response.registers) != 18:
            raise ConnectionError('RG2 수신 레지스터 읽기 실패')
        registers = response.registers
        status = registers[10]
        return {'busy': bool(status & 1), 'grip': bool(status & 2),
                'status_raw': status, 'safety_raw': registers[16],
                'width_mm': registers[17] / 10., 'read_at': time.time()}

    def write_grip(self, width_tenths_mm):
        values = [self.force_tenths_n, int(width_tenths_mm), 16]
        try:
            response = self.modbus.write_registers(address=0, values=values, device_id=65)
        except TypeError:
            response = self.modbus.write_registers(address=0, values=values, slave=65)
        if response.isError():
            raise ConnectionError('RG2 Modbus 명령 쓰기 실패')
        return values

    def command(self, command, *, require_grip=False, timeout=9):
        before = self.raw_grip()
        target_width = int(command) / 10. if command.isdecimal() else None
        if command == 'c':
            target_width = 0.
        elif target_width is None:
            raise ValueError(f'지원하지 않는 RG2 명령: {command}')
        written = self.write_grip(round(target_width * 10))
        samples, saw_busy, changed = [], False, False
        deadline = time.monotonic() + timeout
        stable = 0
        while time.monotonic() < deadline:
            sample = self.raw_grip()
            samples.append(sample)
            if sample['safety_raw'] != 0:
                raise RuntimeError(f'RG2 안전 상태 비정상: {sample["safety_raw"]}')
            saw_busy |= sample['busy']
            changed |= abs(sample['width_mm'] - before['width_mm']) >= 1.
            target_reached = (target_width is not None
                              and abs(sample['width_mm'] - target_width) <= 1.5)
            stable = stable + 1 if not sample['busy'] and (saw_busy or changed or target_reached) else 0
            if stable >= 3:
                if require_grip and not sample['grip']:
                    raise ItemFailure('RG2 Grip 비트가 확인되지 않았습니다.')
                return {'command': command, 'before': before, 'after': sample,
                        'written_registers': written, 'saw_busy': saw_busy,
                        'sample_count': len(samples)}
            time.sleep(.08)
        raise RuntimeError(f'RG2 {command} 완료 수신 시간 초과')

    def set_force_20n(self):
        # 절대값 20N을 써서 재실행해도 힘이 계속 감소하지 않게 한다.
        before = self.raw_grip()
        self.force_tenths_n = 200
        written = self.write_grip(round(before['width_mm'] * 10))
        time.sleep(.12)
        after = self.raw_grip()
        if after['safety_raw'] != 0:
            raise RuntimeError(f'RG2 안전 상태 비정상: {after["safety_raw"]}')
        return {'force_n': 20., 'before': before, 'after': after,
                'written_registers': written,
                'force_feedback': 'not_exposed_by_receiver'}


def move_checked(vision, target, *, item=None):
    try:
        return vision.move_xy(target)
    except BaseException:
        try:
            vision.call('stop', timeout=2, stop_mode=0)
            if item is not None:
                item['stop_acknowledged'] = True
        except Exception:
            if item is not None:
                item['stop_acknowledged'] = False
        raise


def ik_checked(vision, poses):
    solution = vision.call('pose', ref=0).task_pos_info[0].data[6]
    if not float(solution).is_integer() or not 0 <= solution <= 7:
        raise ItemFailure('현재 역기구학 해 번호를 확인하지 못했습니다.')
    results = []
    for pose in poses:
        joints = list(vision.call('ik', pos=pose, sol_space=int(solution), ref=0).conv_posj)
        if len(joints) != 6 or not all(math.isfinite(v) for v in joints):
            raise ItemFailure('이동 목표의 역기구학 결과가 유효하지 않습니다.')
        results.append(joints)
    return results


def detect(folder, image_name, label, depth, frame, infer, tcp_xy):
    mask_path = folder / f'{image_name}-{label}-mask.npy'
    detection = infer(folder / f'{image_name}.jpg', label, mask_path, None)
    mask = np.load(mask_path, allow_pickle=False)
    projection = project_mask(mask, depth, frame['k'], frame['d'], frame['flange'],
                              HAND_EYE, tcp_xy,
                              nominal_square=label in SQUARE_FOOTPRINT_LABELS)
    shown = save_model_image(folder, image_name, label, mask, detection)
    # 홈 한 장에서 여러 라벨을 검증하므로 표시 이미지는 라벨별로 보존한다.
    if image_name == 'home':
        source = folder / shown['image']
        unique = folder / f'home-{label}-model-verified.jpg'
        source.replace(unique)
        shown['image'] = unique.name
    return mask, projection, {**detection, 'verified_image': shown['image']}


def high_observation_target(home_pose, projection):
    target = xy_destination(home_pose, inward_target(projection))
    if not (OBSERVATION_XY_BOUNDS[0] <= target[0] <= OBSERVATION_XY_BOUNDS[2]
            and OBSERVATION_XY_BOUNDS[1] <= target[1] <= OBSERVATION_XY_BOUNDS[3]):
        raise ItemFailure('홈 검출 목표가 확인된 XY 범위를 벗어났습니다.')
    return target


def save_home_grasp_plan(folder, routes, home_pose, frame, calibration):
    """홈 영상에 TCP 회전 오프셋이 반영된 1차 파지 XY를 표시한다.

    최종 Z와 XY는 물품 위로 이동해 근접 RGB-D를 다시 촬영한 뒤 계산한다.
    """
    from PIL import Image, ImageDraw

    image = Image.open(folder / 'home.jpg').convert('RGB')
    draw = ImageDraw.Draw(image)
    colors = ('#ff3b5c', '#00d6a3', '#32a8ff', '#ffb020')
    for index, route in enumerate(routes, 1):
        projection = route['projection']
        observation = high_observation_target(home_pose, projection)
        aligned, yaw = align_target(observation, projection['selected_edge_axis_base_xy'])
        center = projection['base_center_xyz_mm']
        offset = calibration.base_offset(aligned[3:])
        planned = [center[i] + offset[i] for i in range(3)]
        pixel = project_base_pixel(planned, frame)
        x, y = pixel
        if not (0 <= x < image.width and 0 <= y < image.height):
            raise ItemFailure(f'{route["label"]}: 홈 파지 표시점이 영상 밖입니다.')
        color = colors[(index - 1) % len(colors)]
        radius = 10
        draw.ellipse((x-radius, y-radius, x+radius, y+radius), outline=color, width=3)
        draw.line((x-radius-5, y, x+radius+5, y), fill=color, width=3)
        draw.line((x, y-radius-5, x, y+radius+5), fill=color, width=3)
        draw.text((x+14, y-15), f'{index}. {route["label"]}', fill=color,
                  stroke_width=2, stroke_fill='#111820')
        route['home_grasp_plan'] = {
            'pixel': pixel,
            'base_xyz_mm': planned,
            'tcp_base_offset_mm': list(offset),
            'aligned_zyz_deg': aligned[3:],
            'yaw_deg': yaw,
            'provisional_xy_only': True,
        }
    output = folder / 'home-grasp-plan.jpg'
    image.save(output, quality=95)
    return output.name


def run_item(index, route, vision, hardware, calibration, home_pose, folder, infer, record, log, guard):
    label = route['label']
    item = {'index': index, 'label': label, 'state': 'moving_to_observation'}
    record['items'].append(item)
    write_manifest(log, record)
    observation = high_observation_target(home_pose, route['projection'])
    move_checked(vision, observation, item=item)
    item.update(state='observation_arrived', observation_tcp=vision.drive_snapshot())
    write_manifest(log, record)

    name = f'{index:02d}-{label}-near'
    depth, frame = vision.capture(folder, name)
    mask, projection, detection = detect(folder, name, label, depth, frame, infer, observation[:2])
    item.update(state='near_detected', near_image=f'{name}.jpg', near_rgbd=f'{name}.npz',
                near_depth=depth_result(depth), detection=detection, projection=projection)
    write_manifest(log, record)

    aligned, yaw = align_target(observation, projection['selected_edge_axis_base_xy'])
    floor_z, floor_pixels, floor_std = estimate_floor_z(mask, depth, frame)
    geometry = grasp_geometry(projection, floor_z, aligned[3:], calibration)
    center = geometry['corrected_center_xyz_mm']
    if not (GRASP_XY_BOUNDS[0] <= center[0] <= GRASP_XY_BOUNDS[2]
            and GRASP_XY_BOUNDS[1] <= center[1] <= GRASP_XY_BOUNDS[3]):
        raise ItemFailure('근접 재계산 파지점이 확인된 XY 범위를 벗어났습니다.')
    approach = [center[0], center[1], geometry['approach_z_mm'], *aligned[3:]]
    grasp = [center[0], center[1], center[2], *aligned[3:]]
    high_aligned = [center[0], center[1], home_pose[2], *aligned[3:]]
    ik = ik_checked(vision, (aligned, high_aligned, approach, grasp))
    item.update(state='planned', yaw_deg=yaw, floor_pixels=floor_pixels,
                floor_std_mm=floor_std, geometry=geometry,
                targets={'aligned': aligned, 'high_aligned': high_aligned,
                         'approach': approach, 'grasp': grasp}, ik_joints_deg=ik)
    write_manifest(log, record)

    move_checked(vision, aligned, item=item)
    move_checked(vision, high_aligned, item=item)
    item['open_before_grasp'] = hardware.command('800')
    move_checked(vision, approach, item=item)
    move_checked(vision, grasp, item=item)
    item['state'] = 'gripping'
    write_manifest(log, record)
    try:
        grip = hardware.command('c', require_grip=True)
        item['grip'] = grip
        width = grip['after']['width_mm']
        if not width_matches(label, width):
            raise ItemFailure(f'실제 폭 {width:.1f}mm가 {label} 예상 폭과 다릅니다.')
        item['post_grip_wait_seconds'] = 1.0
        write_manifest(log, record)
        time.sleep(1.0)
    except ItemFailure as exc:
        # GR-10: 파지 폭·Grip 불확실 → 자동 해제/재시도 없이 정지·잠금
        guard.apply('GR-10', item_id=label, stage='grip', item=item)
        write_manifest(log, record)
        raise SafetyAbort(f'안전예외 GR-10: {exc}') from exc

    item['state'] = 'lifting'
    write_manifest(log, record)
    # 파지한 물품은 작업면 위 접근 높이가 아니라 홈과 같은 안전 Z까지 들어 올린다.
    move_checked(vision, high_aligned, item=item)
    item['state'] = 'returning_same_place'
    write_manifest(log, record)
    move_checked(vision, approach, item=item)
    move_checked(vision, grasp, item=item)
    item['release'] = hardware.command('800')
    move_checked(vision, high_aligned, item=item)
    item.update(state='completed', final_drive=vision.drive_snapshot())
    write_manifest(log, record)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', required=True)
    parser.add_argument('--calibration', type=Path, default=ROOT / 'config/grasp_calibration.json')
    args = parser.parse_args()
    calibration = load_grasp_calibration(args.calibration)
    import rclpy

    folder, number = new_experiment(ROOT / 'capture_sessions/depth-grasp-sequence')
    log = folder / 'sequence.json'
    record = {'experiment': number, 'mode': 'fresh_depth_grasp_same_place', 'state': 'starting',
              'previous_images_used': False, 'labels': list(LABELS), 'items': []}
    write_manifest(log, record)
    rclpy.init()
    node = rclpy.create_node('lockerbot_fresh_depth_grasp_sequence')
    hardware = None
    try:
        vision = RobotVision(node, '/dsr01/dsr_controller2', '/camera/camera', True)
        guard = SafetyGuard(vision)
        hardware = Hardware(node)
        hardware.home()
        home_pose, _ = vision.stationary()
        joints = [float(v) for v in vision.call('joints').pos]
        if any(abs(value - expected) > 1 for value, expected in zip(joints, HOME_DEG)):
            raise RuntimeError('홈 이동 후 관절 자세가 확인되지 않았습니다.')
        record.update(state='home', home_drive=vision.drive_snapshot(), force_setup=hardware.set_force_20n())
        depth, frame = vision.capture(folder, 'home')
        record.update(state='home_captured', home_image='home.jpg', home_rgbd='home.npz',
                      home_depth=depth_result(depth))
        write_manifest(log, record)

        routes, detection_failures = [], []
        with model_runner('yolo-detection', MODEL) as infer:
            for label in LABELS:
                try:
                    _, projection, detection = detect(folder, 'home', label, depth, frame, infer, home_pose[:2])
                    routes.append({'label': label, 'projection': projection, 'detection': detection})
                except (ItemFailure, OSError, ValueError, subprocess.SubprocessError) as exc:
                    detection_failures.append({'label': label, 'stage': 'home_detection',
                                               'error': getattr(exc, 'stderr', None) or str(exc)})
            routes.sort(key=lambda row: math.dist(home_pose[:2], row['projection']['base_center_xyz_mm'][:2]))
            home_plan_image = save_home_grasp_plan(
                folder, routes, home_pose, frame, calibration) if routes else None
            record.update(state='planned', home_detection_failures=detection_failures,
                          selection_order=[row['label'] for row in routes], routes=routes,
                          home_grasp_plan_image=home_plan_image)
            write_manifest(log, record)
            for index, route in enumerate(routes, 1):
                try:
                    run_item(index, route, vision, hardware, calibration, home_pose,
                             folder, infer, record, log, guard)
                except (ItemFailure, OSError, ValueError, subprocess.SubprocessError) as exc:
                    record['items'][-1].update(state='item_failed', error=str(exc))
                    write_manifest(log, record)
                    continue
        record['state'] = 'completed'
    except BaseException as exc:
        record.update(state='aborted', error=str(exc) or type(exc).__name__)
        raise
    finally:
        write_manifest(log, record)
        if hardware is not None:
            hardware.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
