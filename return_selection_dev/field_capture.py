"""현장 시험 중 센서 원본과 작업 결과를 시도 단위로 저장한다."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time
import hashlib
from collections import Counter
from datetime import datetime
from uuid import uuid4


TASKS = {
    'card_pick': '카드 집기',
    'card_holder_place': '카드 수납함 적재',
    'stage_pick': '스테이지 물품 파지',
    'tray_pick': '트레이 물품 파지',
    'drawer_place': '서랍 적재',
}
CAMERAS = {'staged': '현장 CV 카메라 창', 'card_v5': '카드 V5 카메라'}
OUTCOMES = {'unknown': '미확인', 'success': '성공', 'failure': '실패'}
# 데이터 수집 화면에서 교체 시험할 수 있는 Git 추적 모델 목록이다.
# 실제 추론기는 LOCKERBOT_CV_MODEL 환경변수를 읽어야 하며, 읽지 않는 기존 실행부에서도
# 선택 모델·해시가 episode.json에 남아 데이터가 섞이지 않는다.
REPO_ROOT = Path(__file__).resolve().parent.parent
MODELS = {
    'object_best': {
        'title': '물품 세그멘테이션 · dummy_object best',
        'path': REPO_ROOT / 'training/object_train/runs/segment/dummy_object/weights/best.pt',
        'family': 'object',
    },
    'card_best': {
        'title': '출입증 세그멘테이션 · team_card best',
        'path': REPO_ROOT / 'training/card_train/runs/segment/team_card/weights/best.pt',
        'family': 'card',
    },
}
MIN_FREE = 512 * 1024**2


def json_value(obj):
    if obj is None or isinstance(obj, (str, int, bool)):
        return obj
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {key: json_value(value) for key, value in obj.items()}
    if isinstance(obj, (tuple, list)):
        return [json_value(value) for value in obj]
    if hasattr(obj, 'tolist'):
        return json_value(obj.tolist())
    if hasattr(obj, 'get_fields_and_field_types'):
        return {field: json_value(getattr(obj, field)) for field in obj.get_fields_and_field_types()}
    raise TypeError(f'지원하지 않는 데이터 형식: {type(obj).__name__}')


def append_row(path, **row):
    encoded = json.dumps(json_value(row), ensure_ascii=False, allow_nan=False)
    with path.open('a', encoding='utf-8') as stream:
        stream.write(encoded + '\n')


def write_manifest(path, manifest):
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    pending.replace(path)


def model_info(key):
    """선택한 모델의 존재·경로·SHA-256을 반환한다."""
    if key not in MODELS:
        raise ValueError(f'알 수 없는 모델: {key}')
    item = MODELS[key]
    path = item['path']
    if not path.is_file():
        raise FileNotFoundError(f'모델 파일이 없습니다: {path}')
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return {'key': key, 'title': item['title'], 'family': item['family'],
            'path': str(path), 'sha256': digest.hexdigest(), 'bytes': path.stat().st_size}


def rows(path):
    if not path.is_file():
        return
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            if line.endswith('\n'):
                yield json.loads(line)


class FrameArchive:
    """일관된 RGB-D 원본 형식과 인덱스를 두 카메라 실행부에서 재사용한다."""

    def __init__(self, folder):
        self.folder = folder
        (folder / 'frames').mkdir(parents=True)
        self.count = 0

    def save(self, color, depth, metadata, masks=None):
        import numpy as np

        if color.ndim != 3 or color.shape[2] != 3 or color.dtype != np.uint8 or depth.shape != color.shape[:2]:
            raise ValueError('정렬된 BGR8과 깊이 배열이 필요합니다.')
        if shutil.disk_usage(self.folder).free < MIN_FREE:
            raise OSError('기록 중단: 저장 공간 512 MiB 미만')
        relative = f'frames/{self.count:07d}.npz'
        path = self.folder / relative
        pending = path.with_suffix('.tmp.npz')
        arrays = {'color_bgr': color, 'depth_m': depth.astype(np.float32, copy=False)}
        if masks is not None:
            arrays['masks'] = masks
        np.savez_compressed(pending, **arrays)
        pending.replace(path)
        append_row(self.folder / 'frames.jsonl', file=relative, **metadata)
        self.count += 1


class Episode:
    def __init__(self, root, runtime, run_dir, task, camera, object_label, context,
                 *, model_key='object_best', enable_ros=True):
        self.started = time.time()
        stamp = datetime.fromtimestamp(self.started).strftime('%Y%m%d-%H%M%S')
        self.path = root / f'{stamp}-{task}-{uuid4().hex[:8]}'
        self.runtime, self.run_dir = runtime, run_dir
        self.cv_dir = runtime / 'cv_realsense_test/output/window'
        self.pose_path = runtime / 'terminal_runtime/output/robot_pose_history.json'
        self.model = model_info(model_key)
        self.manifest = {
            'schema_version': 1, 'task': task, 'camera': camera, 'object_label': object_label.strip(),
            'model': self.model,
            'context': context.strip(), 'state': 'recording', 'outcome': 'unknown',
            'trial_run': run_dir.name,
            'started_unix': self.started, 'clock': 'Unix seconds (host); camera hardware timestamps retain their domain',
            'color': 'BGR uint8', 'depth': 'aligned depth, float32 meters; 0 or nonfinite means invalid',
        }
        self.stop_requested = threading.Event()
        self.frame_count = self.pose_count = 0
        self.last_pose = self.started
        self.ros = None
        self.fault = None
        self.last_packet = None
        self.event_offset = self.event_identity = None
        self.path.mkdir(mode=0o700, parents=True)
        self.event_cursor(skip_existing=True)
        write_manifest(self.path / 'episode.json', self.manifest)
        self.worker = threading.Thread(target=self.collect, name='lockerbot-capture', daemon=True)
        self.worker.start()
        if enable_ros:
            self.start_ros(camera)

    def start_ros(self, camera):
        env = dict(os.environ)
        env.setdefault('ROS_DOMAIN_ID', '30' if camera == 'card_v5' else '0')
        if camera == 'card_v5':
            env.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
        else:
            env.update(RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        env['ROS_LOG_DIR'] = str(self.path / 'ros_log')
        env['LOCKERBOT_CAPTURE_OWNER_PID'] = str(os.getpid())
        env['LOCKERBOT_CV_MODEL'] = self.model['path']
        env['LOCKERBOT_CV_MODEL_KEY'] = self.model['key']
        self.manifest['ros_domain_id'] = env['ROS_DOMAIN_ID']
        self.manifest['ros_middleware'] = env['RMW_IMPLEMENTATION']
        script = Path(__file__).with_name('field_capture_ros.py')
        try:
            with (self.path / 'ros_capture.log').open('wb') as log:
                self.ros = subprocess.Popen(
                    ['bash', '-c', '''
                        source /opt/ros/jazzy/setup.bash || exit
                        overlay=${LOCKERBOT_CAPTURE_ROS_SETUP:-${LOCKERBOT_CARD_ROS_SETUP:-$HOME/cobot2_ws/install/setup.bash}}
                        if [[ -f "$overlay" ]]; then source "$overlay" || exit; fi
                        exec "$@"
                    ''', 'lockerbot-capture', sys.executable, '-B', str(script), str(self.path)],
                    stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        except OSError as exc:
            self.manifest['ros_error'] = str(exc)

    def event_cursor(self, skip_existing=False):
        path = self.run_dir / 'events.jsonl'
        try:
            with path.open('rb') as stream:
                status = os.fstat(stream.fileno())
                identity = (status.st_dev, status.st_ino)
                if skip_existing:
                    self.event_identity, self.event_offset = identity, status.st_size
                    return
                if identity != self.event_identity or status.st_size < self.event_offset:
                    self.event_identity, self.event_offset = identity, 0
                stream.seek(self.event_offset)
                for line in stream:
                    if not line.endswith(b'\n'):
                        break
                    self.event_offset += len(line)
                    row = json.loads(line)
                    when = datetime.fromisoformat(row['at']).timestamp()
                    if when >= self.started:
                        append_row(self.path / 'trial_events.jsonl', captured_unix=when, data=row)
        except FileNotFoundError:
            return

    def poses(self):
        try:
            history = json.loads(self.pose_path.read_text(encoding='utf-8'))
        except (FileNotFoundError, json.JSONDecodeError):
            return
        for sample in history.get('samples', ()):
            when = sample['received_at_unix']
            if when > self.last_pose:
                append_row(self.path / 'pose_samples.jsonl', captured_unix=when, data=sample)
                self.last_pose = when
                self.pose_count += 1

    def staged_frame(self, archive):
        import numpy as np

        try:
            stream = (self.cv_dir / 'latest_rgbd.npz').open('rb')
        except FileNotFoundError:
            return
        with stream:
            status = os.fstat(stream.fileno())
            captured = status.st_mtime
            key = (status.st_ino, status.st_mtime_ns)
            if captured < self.started or key == self.last_packet:
                return
            with np.load(stream, allow_pickle=False) as packet:
                report = json.loads(packet['report_json'].item())
                archive.save(packet['color_bgr'], packet['depth_m'], {
                    'source': 'staged_cv', 'captured_unix': captured,
                    'time_source': 'packet_file_modified',
                    'camera_timestamp_ms': report.get('camera_frame_timestamp_ms'),
                    'camera_timestamp_domain': report.get('camera_timestamp_domain'),
                    'intrinsics': json.loads(packet['intrinsics_json'].item()),
                    'matched_pose': json.loads(packet['pose_json'].item()),
                    'cv': report,
                }, packet['masks'] if 'masks' in packet else None)
        self.last_packet = key
        self.frame_count = archive.count

    def collect(self):
        try:
            archive = None
            if self.manifest['camera'] == 'staged':
                archive = FrameArchive(self.path / 'staged')
                config = self.path / 'calibration'
                config.mkdir()
                for name in ('cv_surfaces.json', 'camera_checks.json'):
                    source = self.cv_dir / name
                    if source.is_file():
                        shutil.copyfile(source, config / name)
                geometry = self.runtime / 'cv_realsense_test/camera_robot_geometry.json'
                if geometry.is_file():
                    shutil.copyfile(geometry, config / geometry.name)
            while True:
                self.event_cursor()
                self.poses()
                if archive is not None:
                    self.staged_frame(archive)
                if self.stop_requested.wait(.15):
                    self.event_cursor()
                    self.poses()
                    if archive is not None:
                        self.staged_frame(archive)
                    break
        except (OSError, ValueError, TypeError, KeyError, ImportError) as exc:
            self.fault = str(exc)

    def mark(self, event, **data):
        append_row(self.path / 'operator_events.jsonl', captured_unix=time.time(), event=event, **data)

    def card_count(self):
        return sum(1 for index in self.path.glob('card_v5_*/frames.jsonl') for _ in rows(index))

    def stop(self):
        self.stop_requested.set()

    def finish(self, outcome, note):
        self.stop()
        self.worker.join()
        if self.ros is not None:
            if self.ros.poll() is None:
                try:
                    os.killpg(self.ros.pid, signal.SIGTERM)
                    self.ros.wait(timeout=4)
                except ProcessLookupError:
                    pass
                except subprocess.TimeoutExpired:
                    self.ros.kill()
            self.ros.wait()
        status_counts = Counter()
        measured_counts = Counter()
        for row in rows(self.path / 'ros_samples.jsonl'):
            status_counts[row['source']] += 1
            if row['data'].get('success', True):
                measured_counts[row['source']] += 1
        card_indices = list(self.path.glob('card_v5_*/bridge.json'))
        bridges = [dict(directory=index.parent.name, **json.loads(index.read_text(encoding='utf-8')))
                   for index in card_indices]
        errors = [error.read_text(encoding='utf-8').strip()
                  for error in self.path.glob('card_v5_*/collection_error.txt')]
        errors.extend(bridge.get('capture_error') or bridge.get('event_error') for bridge in bridges
                      if bridge.get('capture_error') or bridge.get('event_error'))
        frames = self.frame_count if self.manifest['camera'] == 'staged' else self.card_count()
        self.manifest.update(
            state='saved', ended_unix=time.time(), outcome=outcome, outcome_note=note.strip(),
            outcome_source='operator', rgbd_frames=frames, pose_samples=self.pose_count,
            ros_samples=dict(status_counts), ros_exit_code=None if self.ros is None else self.ros.returncode,
            trial_events=sum(1 for _ in rows(self.path / 'trial_events.jsonl')),
            card_runs=bridges, capture_error=self.fault or ('; '.join(errors) if errors else None),
            missing_sources=[name for name, available in (
                ('rgbd', frames), ('joint_state', measured_counts['joint_state']),
                ('tcp', measured_counts['tcp_base_mm_deg'] or self.pose_count),
                ('tool_force', measured_counts['tool_force_base']),
                ('rg2_status', measured_counts['rg2_status']),
            ) if not available],
        )
        write_manifest(self.path / 'episode.json', self.manifest)
        return self.manifest
