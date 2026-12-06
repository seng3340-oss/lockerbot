"""동일 RealSense 정렬 프레임의 SDK 노출 시각을 관찰한다. 장비를 생성하지 않는다.

rs_frame.h의 GLOBAL_TIME/device timestamp 및 SENSOR_TIMESTAMP(mid exposure),
FRAME_TIMESTAMP(readout), ACTUAL_EXPOSURE(usec) 정의를 사용한다.
SYSTEM_TIME는 metadata 없는 도착 시각 fallback일 수 있어 승인하지 않는다.
SDK/펌웨어의 실제 metadata 지원 여부는 기존 열린 카메라에서만 확인할 수 있다.
https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h
https://github.com/realsenseai/librealsense/blob/master/src/ds/ds-timestamp.cpp
"""
from dataclasses import dataclass
import math
import threading
import time

import numpy as np


class MetadataUnavailable(ValueError):
    """SDK 노출 시각/동일 프레임/시계 대응을 검증할 수 없다."""


class BufferedFrame(MetadataUnavailable):
    """플랜지 측정 전에 노출된 버퍼 프레임. 추론 없이 새 원 프레임을 기다린다."""


class _UnmappedClockFrame(MetadataUnavailable):
    def __init__(self, domain, timestamp, number):
        self.raw_metadata = {'time_domain': domain, 'timestamp_ms': timestamp, 'frame_number': number}
        super().__init__(f'{domain}: 검증된 SDK GLOBAL_TIME 노출 시각이 필요합니다.')


@dataclass
class _Packet:
    metadata: dict
    color: object
    depth: object


class _AlignObserver:
    def __init__(self, owner, original):
        self.owner, self.original = owner, original

    def __getattr__(self, name):
        return getattr(self.original, name)

    def process(self, *args, **kwargs):
        aligned = self.original.process(*args, **kwargs)
        # viewer의 다른 thread에서 읽은 프레임을 스캔 thread의 자료로 사용하지 않는다.
        if getattr(self.owner.local, 'reading', False):
            try:
                self.owner.local.aligned = self.owner._aligned_packet(aligned)
                self.owner.local.error = None
            except Exception as error:
                self.owner.local.aligned = None
                self.owner.local.error = error
        return aligned  # native align의 실제 반환 객체를 교체하지 않는다.


class SensorFrameObserver:
    """이미 열린 LabVision.SharedSource에 capture 동안만 관찰자를 설치한다.

    공유 read lock 아래 설치/복원하고 read 자체의 기존 lock은 중첩 획득하지 않는다.
    각 raw read의 RGB-D와 metadata 대응, wall↔monotonic drift, 이전 버퍼를 검증한다.
    """
    def __init__(self, shared_source, *, monotonic=None, wall_time=None, max_clock_drift_s=.01,
                 max_flush_frames=30, request_global_time=False):
        self.shared = shared_source
        self.source = getattr(shared_source, '_source', None)
        self.lock = getattr(shared_source, '_lock', None)
        if self.source is None or self.lock is None or getattr(self.source, 'align', None) is None:
            raise MetadataUnavailable('기존 공유 RealSense source/align/lock이 필요합니다.')
        self.monotonic = time.monotonic if monotonic is None else monotonic
        self.wall_time = time.time if wall_time is None else wall_time
        if not math.isfinite(max_clock_drift_s) or max_clock_drift_s <= 0:
            raise ValueError('host clock drift 상한(초)이 필요합니다.')
        if not isinstance(max_flush_frames, int) or max_flush_frames < 0:
            raise ValueError('raw buffer flush 상한이 필요합니다.')
        if not isinstance(request_global_time, bool):
            raise ValueError('request_global_time은 명시적인 참/거짓이어야 합니다.')
        self.max_clock_drift_s, self.max_flush_frames = max_clock_drift_s, max_flush_frames
        self.request_global_time = request_global_time
        self.local = threading.local()
        self.proxy = self.original = None
        self.last_numbers = {}
        self.restore_errors = ()
        self._restore_failures = ()
        self._option_changes = []
        self.option_scope = {}
        self.warmup_report = {}
        self.raw_reads = 0

    @staticmethod
    def _stream_type(profile):
        return str(profile.stream_type()).lower().rsplit('.', 1)[-1]

    def _enable_global_time(self):
        """기존 active color/depth 센서의 timestamp option만 일시 요청한다."""
        key = getattr(getattr(getattr(self.source, 'rs', None), 'option', None), 'global_time_enabled', None)
        pipe = getattr(self.source, 'pipe', None)
        if key is None or pipe is None:
            raise MetadataUnavailable('기존 SDK active pipeline의 global_time_enabled 옵션이 없습니다.')
        profile = pipe.get_active_profile()
        active = {self._stream_type(p) for p in profile.get_streams()}
        if not {'color', 'depth'} <= active:
            raise MetadataUnavailable('기존 pipeline의 실제 color/depth 스트림을 확인할 수 없습니다.')
        planned, found = [], set()
        for index, sensor in enumerate(profile.get_device().query_sensors()):
            types = {self._stream_type(p) for p in sensor.get_stream_profiles()} & {'color', 'depth'}
            if not types:
                continue  # D435i의 사용하지 않는 motion 센서 option은 바꾸지 않는다.
            if not sensor.supports(key):
                raise MetadataUnavailable(f'active {sorted(types)} 센서가 GLOBAL_TIME option을 지원하지 않습니다.')
            previous = float(sensor.get_option(key))
            if previous not in (0., 1.):
                raise MetadataUnavailable('GLOBAL_TIME option의 기존 참/거짓 값을 확인할 수 없습니다.')
            record = {'sensor_index': index, 'stream_types': sorted(types), 'previous': previous,
                      'requested': 1., 'changed': previous != 1.}
            planned.append((sensor, key, previous, record))
            found.update(types)
        if found != {'color', 'depth'}:
            raise MetadataUnavailable('실제 RGB-D 센서별 GLOBAL_TIME option 지원을 확인하지 못했습니다.')
        self.option_scope['sensors'] = [record for _, _, _, record in planned]
        for sensor, key, previous, record in planned:
            if previous == 1.:
                continue
            # set_option이 값을 바꾼 뒤 예외를 반환해도 원래 값 복원을 시도한다.
            self._option_changes.append((sensor, key, previous, record))
            sensor.set_option(key, 1.)
            if float(sensor.get_option(key)) != 1.:
                raise MetadataUnavailable('GLOBAL_TIME option 요청이 수락되지 않았습니다.')

    def _restore_options(self):
        errors = []
        failures = []
        for sensor, key, previous, record in reversed(self._option_changes):
            try:
                if float(sensor.get_option(key)) != previous:
                    sensor.set_option(key, previous)
                if float(sensor.get_option(key)) != previous:
                    raise MetadataUnavailable('원래 timestamp option 값으로 복원되지 않았습니다.')
                record['restored'] = True
            except BaseException as error:
                record['restored'] = False
                errors.append(f"sensor {record['sensor_index']}: {error}")
                failures.append(error)
        self._option_changes = []
        self.restore_errors = tuple(errors)
        self._restore_failures = tuple(failures)
        self.option_scope.update(restore_errors=tuple(errors), restore_complete=not errors)

    def _note_restore_errors(self, error):
        if not self.restore_errors:
            return
        note = 'SDK timestamp option 원복 실패: ' + '; '.join(self.restore_errors)
        if error is not None:
            try:
                error.add_note(note)
            except Exception:
                pass  # 원복 보고 오류가 원래 관측/SDK 예외를 교체하지 않는다.
        else:
            for failure in self._restore_failures:
                if not isinstance(failure, Exception):
                    failure.add_note(note)
                    raise failure  # 원복 도중 Ctrl+C도 사용자 중단으로 보존한다.
            raise MetadataUnavailable(note)

    def __enter__(self):
        with self.lock:
            if self.proxy is not None or isinstance(self.source.align, _AlignObserver):
                raise MetadataUnavailable('공유 카메라에 중첩 metadata 관찰자를 설치하지 않습니다.')
            self.original = self.source.align
            self.restore_errors = ()
            self._option_changes = []
            self.option_scope = {'requested': self.request_global_time, 'sensors': [],
                                 'restore_complete': False, 'restore_errors': ()}
            self.warmup_report = {'performed': False, 'raw_reads': 0, 'quantitative_frames': 0, 'inference_calls': 0}
            self.raw_reads = 0
            try:
                if self.request_global_time:
                    self._enable_global_time()
                self.proxy = _AlignObserver(self, self.original)
                self.source.align = self.proxy
            except BaseException as error:
                self._restore_options()
                self.original = self.proxy = None
                self._note_restore_errors(error)
                raise
        return self

    def __exit__(self, kind, error, traceback):
        with self.lock:
            self.source.align = self.original
            self.original = self.proxy = None
            self._restore_options()
        self.local.reading = False
        self._note_restore_errors(error)

    def _clock(self):
        before = float(self.monotonic())
        wall = float(self.wall_time())
        after = float(self.monotonic())
        if not np.isfinite([before, wall, after]).all() or before > after:
            raise MetadataUnavailable('host wall/monotonic 시계 표본이 유효하지 않습니다.')
        return {'monotonic_before': before, 'wall_s': wall, 'monotonic_after': after}

    @staticmethod
    def _stream(frame, enum):
        if not frame:
            raise MetadataUnavailable('동일 aligned RGB-D 프레임이 없습니다.')
        domain = str(frame.get_frame_timestamp_domain()).lower().rsplit('.', 1)[-1]
        timestamp = float(frame.get_timestamp())
        number = int(frame.get_frame_number())
        if domain != 'global_time':
            raise _UnmappedClockFrame(domain, timestamp, number)
        result = {'timestamp_ms': timestamp, 'time_domain': domain, 'frame_number': number}
        for key in ('frame_timestamp', 'sensor_timestamp', 'actual_exposure'):
            code = getattr(enum, key, None)
            if code is None or not frame.supports_frame_metadata(code):
                raise MetadataUnavailable(f'SDK {key} metadata가 없어 도착 시각을 노출 시각으로 승인하지 않습니다.')
            result[key + '_us'] = float(frame.get_frame_metadata(code))
        values = [result[k] for k in ('timestamp_ms', 'frame_timestamp_us', 'sensor_timestamp_us', 'actual_exposure_us')]
        if not np.isfinite(values).all() or any(v <= 0 for v in values) or number < 0:
            raise MetadataUnavailable('SDK 시각/노출/프레임 번호가 유효하지 않습니다.')
        # D435i UVC device readout timestamp의 global derivative에서 exposure 중간 시각을 구한다.
        delta = (result['sensor_timestamp_us'] - result['frame_timestamp_us']) / 1e6
        if abs(delta) > 1. or result['actual_exposure_us'] > 1e6:
            raise MetadataUnavailable('SDK raw timestamp의 단위/rollover/노출 범위를 확인할 수 없습니다.')
        result['exposure_mid_wall_s'] = timestamp / 1000. + delta
        return result

    def _aligned_packet(self, aligned):
        enum = getattr(getattr(self.source, 'rs', None), 'frame_metadata_value', None)
        if enum is None:
            raise MetadataUnavailable('기존 source의 SDK frame_metadata enum이 없습니다.')
        color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
        streams = {'color': self._stream(color, enum), 'depth': self._stream(depth, enum)}
        return _Packet({'streams': streams, 'global_time_option_scope': self.option_scope,
                        'sdk_option_warmup': self.warmup_report}, color, depth)

    def begin_read(self):
        if self.proxy is None:
            raise MetadataUnavailable('SDK metadata capture scope가 열리지 않았습니다.')
        self.local.aligned = self.local.error = None
        self.raw_reads += 1
        self.local.clock_before = self._clock()
        self.local.reading = True

    def end_read(self, rgb, depth):
        self.local.reading = False
        after = self._clock()
        if getattr(self.local, 'error', None) is not None:
            if isinstance(self.local.error, MetadataUnavailable):
                raise self.local.error
            raise MetadataUnavailable(str(self.local.error)) from self.local.error
        packet = getattr(self.local, 'aligned', None)
        if packet is None:
            raise MetadataUnavailable('현재 스캔 thread의 동일 aligned 프레임 metadata가 없습니다.')
        raw_rgb = np.asanyarray(packet.color.get_data())
        scale = getattr(self.source, 'depth_scale_mm', None)
        if scale is None or not math.isfinite(scale) or scale <= 0:
            raise MetadataUnavailable('기존 카메라의 mm depth scale이 없습니다.')
        raw_depth = np.asanyarray(packet.depth.get_data()).astype(np.float32) * scale
        if not np.array_equal(rgb, raw_rgb) or not np.array_equal(depth, raw_depth, equal_nan=True):
            raise MetadataUnavailable('관측 RGB-D와 SDK metadata가 같은 aligned 프레임이 아닙니다.')
        before = self.local.clock_before
        if after['monotonic_before'] < before['monotonic_after']:
            raise MetadataUnavailable('host monotonic 시계가 raw read 중 역행했습니다.')
        samples = (before, after)
        bounds = [(s['monotonic_before'] - s['wall_s'], s['monotonic_after'] - s['wall_s']) for s in samples]
        drift = abs(sum(bounds[1]) / 2. - sum(bounds[0]) / 2.)
        if drift > self.max_clock_drift_s:
            raise MetadataUnavailable('host wall↔monotonic clock drift로 노출 시각을 대응할 수 없습니다.')
        low, high = min(x[0] for x in bounds), max(x[1] for x in bounds)
        exposure = []
        for stream in packet.metadata['streams'].values():
            mid, half = stream['exposure_mid_wall_s'], stream['actual_exposure_us'] / 2e6
            interval = (mid - half + low, mid + half + high)
            stream['exposure_monotonic_interval'] = interval
            exposure.append(interval)
        interval = (min(x[0] for x in exposure), max(x[1] for x in exposure))
        if interval[1] > after['monotonic_after']:
            raise MetadataUnavailable('SDK 노출 시각이 실제 host read보다 미래입니다.')
        packet.metadata.update(source='librealsense aligned GLOBAL_TIME + SENSOR_TIMESTAMP + FRAME_TIMESTAMP + ACTUAL_EXPOSURE',
            time_domain='global_time', host_clock_before=before, host_clock_after=after,
            read_interval=(before['monotonic_before'], after['monotonic_after']),
            clock_offset_bounds_s=(low, high), clock_drift_s=drift, exposure_monotonic_interval=interval)
        return packet

    def read_fresh(self, read, *, fresh_after, deadline):
        flushed = []
        for attempt in range(self.max_flush_frames + 1):
            if self.monotonic() >= deadline:
                raise MetadataUnavailable('SDK 새 노출 프레임을 기다리는 시간 상한에 도달했습니다.')
            self.begin_read()
            try:
                rgb, depth = read()
                packet = self.end_read(rgb, depth)
            except _UnmappedClockFrame as error:
                if not self.request_global_time:
                    raise
                # option 전환 전 큐의 HW/SYSTEM_TIME 프레임을 버린다. 노출값으로 승인하지 않는다.
                flushed.append({'discarded_reason': 'awaiting_measured_sdk_global_time',
                                **error.raw_metadata})
                if self.monotonic() > deadline:
                    raise MetadataUnavailable('SDK GLOBAL_TIME 지원 대기 중 전체 시간 상한을 넘었습니다.') from error
                if attempt == self.max_flush_frames:
                    raise MetadataUnavailable('SDK GLOBAL_TIME option 요청 뒤에도 검증된 도메인 프레임이 없습니다.') from error
                continue
            finally:
                self.local.reading = False
            if self.monotonic() > deadline:
                raise MetadataUnavailable('SDK raw read 중 노출 검사의 시간 상한을 넘었습니다.')
            if packet.metadata['exposure_monotonic_interval'][0] >= fresh_after:
                for name, stream in packet.metadata['streams'].items():
                    if stream['frame_number'] <= self.last_numbers.get(name, -1):
                        raise MetadataUnavailable('동일/역행 SDK frame 번호를 새 관측 프레임으로 세지 않습니다.')
                self.last_numbers = {name: stream['frame_number'] for name, stream in packet.metadata['streams'].items()}
                packet.metadata['flushed_buffer_frames'] = tuple(flushed)
                return rgb, depth, packet
            flushed.append(packet.metadata)
        raise BufferedFrame(f'플랜지 측정 이전 버퍼 프레임 {len(flushed)}개를 제외했지만 새 노출 프레임이 없습니다.')

    def verify(self, packet, before_query, after_query, *, max_pose_skew_s):
        metadata = packet.metadata
        low, high = metadata['exposure_monotonic_interval']
        values = [*before_query, *after_query, low, high, max_pose_skew_s]
        if (len(before_query) != 2 or len(after_query) != 2 or not np.isfinite(values).all()
                or not before_query[0] <= before_query[1] <= after_query[0] <= after_query[1]
                or max_pose_skew_s <= 0):
            raise MetadataUnavailable('실제 플랜지 조회 시각 브래킷이 유효하지 않습니다.')
        if low < before_query[1] or high > after_query[0] or after_query[1] - low > max_pose_skew_s:
            raise MetadataUnavailable('RGB-D 노출 전체가 실제 전후 플랜지 측정 브래킷에 포함되지 않습니다.')
        metadata.update(verification='sdk_exposure_pose_bracket', pose_before_query_interval=tuple(before_query),
                        pose_after_query_interval=tuple(after_query))
        return metadata

    def warmup(self, *, deadline):
        """명시 SDK clock 요청의 이전 큐만 정량 관측/첫 플랜지 조회 전에 비운다."""
        if not self.request_global_time:
            return self.warmup_report
        started, count = self.monotonic(), self.raw_reads
        try:
            _, _, packet = self.read_fresh(self.shared.read, fresh_after=started, deadline=deadline)
        except BaseException as error:
            self.warmup_report = {'performed': True, 'raw_reads': self.raw_reads-count,
                'quantitative_frames': 0, 'inference_calls': 0, 'started_at': started,
                'finished_at': self.monotonic(), 'error': str(error)}
            raise
        # 새 dict로 교체한다. 첫 warmup packet이 보유한 이전 report와 순환 참조하지 않는다.
        self.warmup_report = {'performed': True, 'raw_reads': self.raw_reads-count,
            'quantitative_frames': 0, 'inference_calls': 0, 'started_at': started,
            'finished_at': self.monotonic(), 'frame': packet.metadata}
        return self.warmup_report

    def probe(self, robot, *, timeout_s=2., max_pose_skew_s=.25):
        """기존 raw frame만 확인한다. 추론/이동/그리퍼/DB 생성 없음.

        SDK의 기존 blocking read를 강제 중단하지는 않는다. 반환 뒤에도 전체 기한을
        검사하므로 늦게 도착한 프레임을 시간 상한 내 성공으로 승인하지 않는다.
        """
        from lab_entry_vision import STATIONARY_MM, STATIONARY_DEG
        from .geometry import pose_matrix
        from scipy.spatial.transform import Rotation
        robot.require_standby()
        deadline = self.monotonic() + timeout_s
        with self:
            self.warmup(deadline=deadline)
            a = self.monotonic(); before = robot.flange(); b = self.monotonic()
            _, _, packet = self.read_fresh(self.shared.read, fresh_after=b, deadline=deadline)
            c = self.monotonic(); after = robot.flange(); d = self.monotonic()
            rotation = pose_matrix(before)[:3, :3].T @ pose_matrix(after)[:3, :3]
            if (math.dist(before[:3], after[:3]) > STATIONARY_MM
                    or math.degrees(Rotation.from_matrix(rotation).magnitude()) > STATIONARY_DEG):
                raise MetadataUnavailable('SDK 노출 검사 중 플랜지가 정지 상태를 유지하지 않았습니다.')
            return self.verify(packet, (a, b), (c, d), max_pose_skew_s=max_pose_skew_s)
