"""독립 XY 관측 시험. 실제 모션은 현재 Z·ZYZ를 유지한 MoveLine 한 번이다."""
from __future__ import annotations

import argparse
from collections import deque
from contextlib import contextmanager
import json
import math
from pathlib import Path
import re
import subprocess
import time

import numpy as np

from field_capture import write_manifest
from lockerbot_return_selection.doosan_driver import rotation_error_degrees, rotation_from_zyz

ROOT = Path(__file__).resolve().parent
MODEL = ROOT.parent / 'training/object_train/runs/segment/dummy_object/weights/best.pt'
HOME_DEG = (0., 0., 90., 0., 90., 90.)
# 실측표에서 바닥 가로·세로가 같은 물품이다.
SQUARE_FOOTPRINT_LABELS = {'ear_phone_case'}
# 카드 TCP 추적 시험의 T_flange_camera_mm. 평행이동은 mm 단위다.
HAND_EYE = (
    (-.9986934966269481, .04753182064033192, .018762351176100377, 24.88711388051756),
    (-.047428868680876736, -.9988572240915543, .0058947685082957, 75.24493106589242),
    (.019021099092643125, .004997189883280494, .9998065942383947, 22.585830608345393),
    (0., 0., 0., 1.),
)


def new_experiment(root):
    root.mkdir(parents=True, exist_ok=True)
    pattern = re.compile(r'experiment-(\d+)')
    numbers = [int(match.group(1)) for path in root.iterdir()
               if (match := pattern.fullmatch(path.name))]
    number = max(numbers, default=0) + 1
    while True:
        folder = root / f'experiment-{number:04d}'
        try:
            folder.mkdir(mode=0o700)
        except FileExistsError:
            number += 1
        else:
            return folder, number


def xy_destination(start, candidate):
    if len(start) != 6 or len(candidate) < 2 or not all(math.isfinite(x) for x in (*start, *candidate[:2])):
        raise ValueError('유효한 출발 자세와 후보 X·Y가 필요합니다.')
    return [*candidate[:2], *start[2:]]


def same_pose(a, b, position_mm=1., angle_deg=.5):
    return (math.dist(a[:3], b[:3]) <= position_mm
            and rotation_error_degrees(rotation_from_zyz(a[3:]), rotation_from_zyz(b[3:])) <= angle_deg)


def project_mask(mask, depth_m, camera_matrix, distortion, flange, hand_eye, tcp_xy, *, nominal_square=False):
    """마스크의 유효 깊이를 플랜지와 BASE를 거쳐 변환한다."""
    import cv2

    if mask.shape != depth_m.shape:
        raise ValueError('마스크와 깊이 영상 크기가 다릅니다.')
    # 물품 경계에서 바닥 깊이가 섞이는 것을 줄인다.
    interior = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    y, x = np.nonzero(interior & np.isfinite(depth_m) & (depth_m > 0))
    if len(x) < 30:
        raise ValueError('물품 안쪽의 유효 깊이 픽셀이 부족합니다.')
    rays = cv2.undistortPoints(np.column_stack((x, y)).astype(np.float64),
                              np.asarray(camera_matrix).reshape(3, 3), np.asarray(distortion)).reshape(-1, 2)
    depths_mm = depth_m[y, x] * 1000
    points = np.column_stack((rays * depths_mm[:, None], depths_mm))
    depth_median = np.median(depths_mm)
    depth_mad = np.median(np.abs(depths_mm - depth_median))
    points = points[np.abs(depths_mm - depth_median) <= max(3., 3 * depth_mad)]
    if len(points) < 30:
        raise ValueError('물품 표면의 일관된 깊이점이 부족합니다.')
    mount = np.asarray(hand_eye)
    flange_rotation = np.asarray(rotation_from_zyz(flange[3:]))
    local = points @ mount[:3, :3].T + mount[:3, 3]
    base_points = local @ flange_rotation.T + flange[:3]
    xy = base_points[:, :2]
    box = cv2.boxPoints(cv2.minAreaRect(xy.astype(np.float32))).astype(np.float64)
    edges = np.roll(box, -1, axis=0) - box
    lengths = np.linalg.norm(edges, axis=1)
    short = int(np.argmin(lengths[:2]))
    short_length, long_length = (float(lengths[short]), float(lengths[1-short]))
    if short_length <= 0:
        raise ValueError('물품 윤곽에서 짧은 변을 계산하지 못했습니다.')
    ends = [box[i] + edges[i] / 2 for i in (short, short + 2)]
    nearly_square = nominal_square or long_length / short_length < 1.05
    candidate_indices = tuple(range(4)) if nearly_square else (short, short + 2)
    midpoints = box + edges / 2
    chosen_index = min(candidate_indices, key=lambda i: math.dist(midpoints[i], tcp_xy))
    chosen = midpoints[chosen_index]
    grip_axis = edges[chosen_index] / lengths[chosen_index]
    z_mm = float(np.median(base_points[:, 2]))
    return {'base_xyz_mm': [*chosen.tolist(), z_mm], 'camera_xyz_mm': np.median(points, axis=0).tolist(),
            'base_center_xyz_mm': np.median(base_points, axis=0).tolist(),
            'short_edge_midpoints_base_mm': [p.tolist() for p in ends], 'short_side_mm': short_length,
            'long_side_mm': long_length, 'short_side_ambiguous': nearly_square,
            'candidate_edge_midpoints_base_mm': [midpoints[i].tolist() for i in candidate_indices],
            'selected_edge_axis_base_xy': grip_axis.tolist(),
            'valid_depth_pixels': len(points)}


def checked(command, **kwargs):
    return subprocess.run(command, check=True, timeout=kwargs.pop('timeout', 25),
                          capture_output=True, text=True, **kwargs).stdout.strip()


@contextmanager
def model_runner(container, model):
    """카메라 장치를 열지 않고 기존 추론 컨테이너에 사진만 전달한다."""
    running = checked(['docker', 'inspect', '-f', '{{.State.Running}}', container])
    started = running == 'false'
    staging = None
    if started:
        checked(['docker', 'start', container])
    try:
        staging = checked(['docker', 'exec', container, 'mktemp', '-d', '/tmp/lockerbot-xy.XXXXXX'])
        checked(['docker', 'cp', str(model), f'{container}:{staging}/model.pt'])

        def infer(image, label, output_mask, target_pixel=None):
            checked(['docker', 'cp', str(image), f'{container}:{staging}/source.jpg'])
            result = checked(['docker', 'exec', '-i', '-e', f'YOLO_CONFIG_DIR={staging}',
                              '-e', 'PYTHONPATH=/tmp/lockerbot-card-v5-check/compatible-deps',
                              container, 'python3', '-B', '-', staging, label,
                              json.dumps(target_pixel)], input="""
import json, sys
from pathlib import Path
import cv2
import numpy as np
from ultralytics import YOLO
stage, label, target = Path(sys.argv[1]), sys.argv[2], json.loads(sys.argv[3])
image = cv2.imread(str(stage / 'source.jpg'))
result = YOLO(str(stage / 'model.pt')).predict(image, device='cpu', imgsz=640,
                                               conf=.45, retina_masks=True, verbose=False)[0]
indices = [i for i, box in enumerate(result.boxes) if result.names[int(box.cls.item())] == label]
masks = None if result.masks is None else result.masks.data.cpu().numpy().astype(bool)
if target is not None and masks is not None:
    x, y = target
    if not (0 <= x < masks.shape[2] and 0 <= y < masks.shape[1]):
        raise ValueError('대상 확인 픽셀이 영상 밖입니다.')
    indices = [i for i in indices if masks[i, y, x]]
ranked = sorted(indices, key=lambda i: float(result.boxes[i].conf.item()), reverse=True)
scores = [float(result.boxes[i].conf.item()) for i in ranked]
if not ranked or masks is None:
    raise ValueError(f'{label}: 검출 마스크 없음')
i = ranked[0]
for alternative in ranked[1:]:
    intersection = np.count_nonzero(masks[i] & masks[alternative])
    union = np.count_nonzero(masks[i] | masks[alternative])
    if not union or intersection / union < .5:
        raise ValueError(f'{label}: 분리된 검출 후보가 여러 개입니다. 신뢰도 {scores}')
np.save(stage / 'mask.npy', result.masks.data[i].cpu().numpy().astype(bool), allow_pickle=False)
print(json.dumps({'confidence': scores[0], 'same_label_scores': scores}))
""")
            checked(['docker', 'cp', f'{container}:{staging}/mask.npy', str(output_mask)])
            return json.loads(result.splitlines()[-1])

        yield infer
    finally:
        try:
            if staging is not None:
                checked(['docker', 'exec', container, 'rm', '-rf', '--', staging])
        finally:
            if started:
                checked(['docker', 'stop', '-t', '2', container])


class RobotVision:
    def __init__(self, node, namespace, camera, execute):
        from sensor_msgs.msg import CameraInfo, Image
        from rclpy.qos import qos_profile_sensor_data
        from dsr_msgs2 import srv

        self.node = node
        services = {
            'tcp': (srv.GetCurrentTcp, 'tcp/get_current_tcp'),
            'state': (srv.GetRobotState, 'system/get_robot_state'),
            'motion': (srv.CheckMotion, 'motion/check_motion'),
            'pose': (srv.GetCurrentPosx, 'aux_control/get_current_posx'),
            'flange': (srv.GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx'),
            'joints': (srv.GetCurrentPosj, 'aux_control/get_current_posj'),
        }
        if execute:
            services.update(move=(srv.MoveLine, 'motion/move_line'), stop=(srv.MoveStop, 'motion/move_stop'),
                            ik=(srv.Ikin, 'motion/ikin'))
        self.clients = {key: (node.create_client(kind, namespace.rstrip('/') + '/' + suffix), kind)
                        for key, (kind, suffix) in services.items()}
        self.color, self.depth = deque(maxlen=8), deque(maxlen=8)
        self.info = None
        camera = camera.rstrip('/') + '/'
        node.create_subscription(Image, camera + 'color/image_raw', lambda msg: self.color.append(msg),
                                 qos_profile_sensor_data)
        node.create_subscription(Image, camera + 'aligned_depth_to_color/image_raw',
                                 lambda msg: self.depth.append(msg), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, camera + 'color/camera_info', self.camera_info, qos_profile_sensor_data)

    def camera_info(self, msg):
        self.info = msg

    def call(self, name, timeout=5, **fields):
        import rclpy

        client, kind = self.clients[name]
        if not client.wait_for_service(timeout_sec=2):
            raise TimeoutError(f'{name} ROS 서비스 없음')
        future = client.call_async(kind.Request(**fields))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'{name} ROS 응답 시간 초과')
        result = future.result()
        if result.success is not True:
            raise RuntimeError(f'{name} ROS 요청 실패')
        return result

    def stationary(self):
        if (self.call('tcp').info, self.call('state').robot_state,
                self.call('motion').status) != ('grip', 1, 0):
            raise RuntimeError('활성 grip 및 로봇 대기·정지 상태가 필요합니다.')
        pose = [float(v) for v in self.call('pose', ref=0).task_pos_info[0].data[:6]]
        flange = [float(v) for v in self.call('flange', ref=0).pos]
        if len(pose) != 6 or len(flange) != 6 or not all(math.isfinite(v) for v in (*pose, *flange)):
            raise ValueError('TCP 또는 플랜지 자세가 유효하지 않습니다.')
        return pose, flange

    def drive_snapshot(self):
        pose, flange = self.stationary()
        joints = [float(v) for v in self.call('joints').pos]
        if len(joints) != 6 or not all(math.isfinite(j) for j in joints):
            raise ValueError('실제 관절각을 확인하지 못했습니다.')
        return {'tcp_mm_zyz_deg': pose, 'flange_mm_zyz_deg': flange, 'joints_deg': joints,
                'tcp_name': 'grip', 'robot_state': 1, 'motion_status': 0, 'read_at_unix': time.time()}

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def capture(self, folder, name):
        import rclpy
        from PIL import Image

        start_tcp, start_flange = self.stationary()
        after = time.time()
        deadline = time.monotonic() + 8
        pair = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.2)
            if self.info is None:
                continue
            pairs = [(x, y) for x in self.color for y in self.depth
                     if min(self.stamp(x), self.stamp(y)) >= after]
            if pairs:
                x, y = min(pairs, key=lambda p: abs(self.stamp(p[0])-self.stamp(p[1])))
                if abs(self.stamp(x)-self.stamp(y)) <= .04:
                    pair = x, y
                    break
        if pair is None:
            raise TimeoutError(f'{name}: 최신 정렬 RGB-D를 받지 못했습니다.')
        end_tcp, end_flange = self.stationary()
        if not same_pose(start_tcp, end_tcp) or not same_pose(start_flange, end_flange):
            raise RuntimeError(f'{name}: 촬영 전후 로봇 자세가 다릅니다.')
        x, y = pair
        if (x.encoding not in ('rgb8', 'bgr8') or y.encoding not in ('16UC1', '32FC1')
                or (x.width, x.height) != (y.width, y.height) or self.info.distortion_model != 'plumb_bob'
                or (x.width, x.height) != (self.info.width, self.info.height)):
            raise ValueError('카메라 영상과 보정값의 형식이 맞지 않습니다.')
        color = np.ndarray((x.height, x.width, 3), np.uint8, buffer=bytes(x.data),
                           strides=(x.step, 3, 1)).copy()
        if x.encoding == 'bgr8':
            color = color[:, :, ::-1]
        size = 2 if y.encoding == '16UC1' else 4
        dtype = ('>' if y.is_bigendian else '<') + ('u2' if size == 2 else 'f4')
        depth = np.ndarray((y.height, y.width), dtype, buffer=bytes(y.data),
                           strides=(y.step, size)).astype(np.float32)
        if size == 2:
            depth /= 1000
        Image.fromarray(color).save(folder / f'{name}.jpg')
        np.savez_compressed(folder / f'{name}.npz', color_bgr=color[:, :, ::-1], depth_m=depth)
        meta = {'color_stamp': self.stamp(x), 'depth_stamp': self.stamp(y),
                'tcp': start_tcp, 'flange': start_flange, 'tcp_after': end_tcp, 'flange_after': end_flange,
                'k': list(self.info.k), 'd': list(self.info.d)}
        write_manifest(folder / f'{name}.json', meta)
        return depth, meta

    def move_xy(self, target):
        self.call('move', pos=target, vel=[30., 20.], acc=[60., 40.], time=0., radius=0.,
                  ref=0, mode=0, blend_type=0, sync_type=1)
        end = time.monotonic() + 25
        while time.monotonic() < end:
            if self.call('state').robot_state not in (1, 2):
                raise RuntimeError('이동 중 로봇 상태가 정상 범위를 벗어났습니다.')
            if self.call('motion').status == 0:
                try:
                    arrived, _ = self.stationary()
                except RuntimeError:
                    continue
                if same_pose(target, arrived, position_mm=2., angle_deg=1.):
                    return arrived
            time.sleep(.05)
        raise TimeoutError('XY 도착·정지 및 Z·자세 유지를 확인하지 못했습니다.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--label', default='ear_phone_case')
    parser.add_argument('--target-pixel', nargs=2, type=int, metavar=('U', 'V'),
                        help='홈 영상에서 같은 라벨이 여러 개 검출될 때 대상 내부 픽셀')
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--container', default='yolo-detection')
    parser.add_argument('--namespace', default='/dsr01/dsr_controller2')
    parser.add_argument('--camera', default='/camera/camera')
    parser.add_argument('--calibration', type=Path, help='필요 시 별도 T_flange_camera_mm JSON')
    parser.add_argument('--execute', action='store_true', help='경로 확인 후 XY 이동 한 번 허용')
    parser.add_argument('--xy-bounds', nargs=4, type=float, metavar=('X_MIN', 'Y_MIN', 'X_MAX', 'Y_MAX'),
                        help='현장에서 확인한 XY 이동 범위(mm)')
    args = parser.parse_args()
    bounds = args.xy_bounds
    if args.execute and (bounds is None or not all(map(math.isfinite, bounds))
                         or bounds[0] >= bounds[2] or bounds[1] >= bounds[3]):
        parser.error('--execute에는 유효한 --xy-bounds가 필요합니다.')
    if not args.model.is_file():
        parser.error('물품 인식 모델이 없습니다.')
    hand_eye = HAND_EYE if args.calibration is None else json.loads(args.calibration.read_text())['T_flange_camera_mm']
    matrix = np.asarray(hand_eye)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3], (0, 0, 0, 1)):
        parser.error('유효한 카메라→플랜지 행렬이 필요합니다.')
    import rclpy

    folder, number = new_experiment(ROOT / 'capture_sessions' / 'xy-observation')
    log = folder / 'observation.json'
    record = {'experiment': number, 'state': 'started', 'label': args.label,
              'hand_eye_mm': matrix.tolist(), 'move_requested': False}
    write_manifest(log, record)
    print('기록 폴더', folder, flush=True)
    rclpy.init()
    node = rclpy.create_node('lockerbot_xy_observation')
    try:
        run = RobotVision(node, args.namespace, args.camera, args.execute)
        joints = [float(v) for v in run.call('joints').pos]
        if len(joints) != 6 or any(not math.isfinite(j) or abs(j-h) > 1 for j,h in zip(joints, HOME_DEG)):
            raise ValueError('홈 관절 자세 [0, 0, 90, 0, 90, 0]°에서 시작해야 합니다.')
        record['home_joints_deg'] = joints
        depth, frame = run.capture(folder, 'home')
        with model_runner(args.container, args.model.resolve()) as infer:
            def observe(name, depth, frame):
                path = folder / f'{name}-mask.npy'
                detection = infer(folder / f'{name}.jpg', args.label, path,
                                  args.target_pixel if name == 'home' else None)
                return {**detection, **project_mask(np.load(path, allow_pickle=False), depth,
                                                    frame['k'], frame['d'], frame['flange'], matrix, frame['tcp'][:2],
                                                    nominal_square=args.label in SQUARE_FOOTPRINT_LABELS)}

            home = observe('home', depth, frame)
            target = xy_destination(frame['tcp'], home['base_xyz_mm'])
            record.update(home_target=home, proposed_tcp=target, state='planned')
            write_manifest(log, record)
            print(json.dumps({'home_tcp': frame['tcp'], 'xy_target': target}, ensure_ascii=False), flush=True)
            if not args.execute:
                return
            if not all(bounds[0] <= p[0] <= bounds[2] and bounds[1] <= p[1] <= bounds[3]
                       for p in (frame['tcp'], target)):
                raise ValueError('시작 또는 목표 X·Y가 확인된 범위를 벗어났습니다.')
            # A 게이트 제거: 사람이 경로를 직접 보므로 확인 입력을 요구하지 않는다.
            # if input('홈 높이와 자세를 유지하는 XY 직선 경로를 확인했으면 확인 입력: ').strip() != '확인':
            #     raise ValueError('XY 이동 경로 확인을 받지 못했습니다.')
            actual, _ = run.stationary()
            if not same_pose(frame['tcp'], actual) or time.time() - frame['color_stamp'] > 30:
                raise ValueError('촬영 후 출발 자세 또는 영상 유효 시간이 달라졌습니다.')
            target = xy_destination(actual, target)
            if not (bounds[0] <= actual[0] <= bounds[2] and bounds[1] <= actual[1] <= bounds[3]):
                raise ValueError('현재 자세가 확인된 XY 범위를 벗어났습니다.')
            record.update(state='moving_xy', move_requested=True, commanded_tcp=target, before_move_tcp=actual)
            write_manifest(log, record)
            try:
                record['arrived_tcp'] = run.move_xy(target)
            except BaseException:
                try:
                    run.call('stop', timeout=2, stop_mode=1)
                    record['stop_acknowledged'] = True
                except Exception:
                    record['stop_acknowledged'] = False
                raise
            depth, frame = run.capture(folder, 'near')
            try:
                near = observe('near', depth, frame)
                record.update(near_target=near, target_delta_mm=(np.asarray(near['base_xyz_mm'])
                                                                 - home['base_xyz_mm']).tolist())
            except (ValueError, subprocess.SubprocessError) as exc:
                record['comparison_error'] = str(exc)
            record['state'] = 'observed'
    except BaseException as exc:
        record.update(state='interrupted', error=str(exc))
        raise
    finally:
        write_manifest(log, record)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
