"""SDK/카메라/로봇은 합성 객체. 실제 카메라·ROS·DB를 열지 않는다."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'scripts/card_tracker')]
from lab_stage_observation.camera_metadata import SensorFrameObserver, MetadataUnavailable, BufferedFrame
from lab_stage_observation.types import Policy


class Clock:
    def __init__(self):
        self.now, self.offset = 10., 1000.

    def monotonic(self):
        return self.now

    def wall(self):
        return self.now + self.offset


class SDKFrame:
    def __init__(self, data, mid, number, *, domain='global_time', missing=()):
        self.data, self.mid, self.number = data, mid, number
        self.domain, self.missing = domain, missing

    def get_frame_timestamp_domain(self):
        return 'timestamp_domain.' + self.domain

    def get_timestamp(self):
        # SDK global readout is 1 ms after mid-exposure. Raw metadata independently says so.
        return (1000. + self.mid + .001) * 1000.

    def get_frame_number(self):
        return self.number

    def supports_frame_metadata(self, name):
        return name not in self.missing

    def get_frame_metadata(self, name):
        return {'frame_timestamp': 1000000., 'sensor_timestamp': 999000., 'actual_exposure': 1000.}[name]

    def get_data(self):
        return self.data


class Aligned:
    def __init__(self, color, depth):
        self.color, self.depth = color, depth

    def get_color_frame(self):
        return self.color

    def get_depth_frame(self):
        return self.depth


class NativeSource:
    def __init__(self, clock, *, domain='global_time', missing=(), old_first=False):
        self.clock, self.domain, self.missing = clock, domain, missing
        self.old_first, self.number, self.calls = old_first, 0, 0
        self.rs = SimpleNamespace(frame_metadata_value=SimpleNamespace(
            frame_timestamp='frame_timestamp', sensor_timestamp='sensor_timestamp', actual_exposure='actual_exposure'))
        self.depth_scale_mm = 1.
        self.intr = SimpleNamespace(fx=225., fy=225., cx=160., cy=120.)
        self.align = SimpleNamespace(process=self.process)
        self.last_aligned = None

    def process(self, frame):
        self.calls += 1
        self.clock.now += .02
        self.number += 1
        mid = self.clock.now - .005
        if self.old_first and self.number == 1:
            mid -= 1.
        self.last_aligned = Aligned(
            SDKFrame(np.zeros((240, 320, 3), np.uint8), mid, self.number, domain=self.domain, missing=self.missing),
            SDKFrame(np.full((240, 320), 420, np.uint16), mid, self.number, domain=self.domain, missing=self.missing))
        return self.last_aligned

    def read(self):
        aligned = self.align.process(object())
        return (np.asanyarray(aligned.get_color_frame().get_data()).copy(),
                np.asanyarray(aligned.get_depth_frame().get_data()).astype(np.float32) * self.depth_scale_mm)


def setup_source(**kwargs):
    import lab_entry_vision as native
    clock = Clock()
    source = NativeSource(clock, **kwargs)
    shared = native.SharedSource(source)
    observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall)
    return clock, source, shared, observer


class OptionSensor:
    def __init__(self, stream, value=0., supported=True):
        self.stream, self.value, self.supported = stream, value, supported
        self.get_stream_profiles = Mock(return_value=[SimpleNamespace(stream_type=lambda: 'stream.' + stream)])
        self.supports = Mock(side_effect=lambda key: self.supported)
        self.get_option = Mock(side_effect=lambda key: self.value)
        self.set_option = Mock(side_effect=self.set)

    def set(self, key, value):
        self.value = value


def options_source(source, *, values=(0., 0.), unsupported=None):
    sensors = [OptionSensor('color', values[0], unsupported != 'color'),
               OptionSensor('depth', values[1], unsupported != 'depth'), OptionSensor('gyro')]
    source.rs.option = SimpleNamespace(global_time_enabled='global_time_enabled')
    profile = SimpleNamespace(get_streams=Mock(return_value=[
        SimpleNamespace(stream_type=lambda: 'stream.color'), SimpleNamespace(stream_type=lambda: 'stream.depth')]),
        get_device=Mock(return_value=SimpleNamespace(query_sensors=Mock(return_value=sensors))))
    source.pipe = SimpleNamespace(get_active_profile=Mock(return_value=profile))
    return sensors


class SensorMetadataTests(unittest.TestCase):
    def test_exact_aligned_return_and_native_rgb_depth_are_preserved(self):
        clock, source, shared, observer = setup_source()
        original = source.align
        with observer:
            observer.begin_read()
            rgb, depth = shared.read()
            packet = observer.end_read(rgb, depth)
            self.assertIs(packet.color, source.last_aligned.color)
            self.assertIs(packet.depth, source.last_aligned.depth)
            data = observer.verify(packet, (9.99, 10.), (10.02, 10.021), max_pose_skew_s=.25)
            self.assertEqual('sdk_exposure_pose_bracket', data['verification'])
            self.assertAlmostEqual(10.0145, data['exposure_monotonic_interval'][0])
            self.assertEqual(1, source.calls)
        self.assertIs(source.align, original)

    def test_host_arrival_and_unmapped_hardware_clock_are_rejected(self):
        for domain in ('system_time', 'hardware_clock'):
            with self.subTest(domain=domain):
                _, source, shared, observer = setup_source(domain=domain)
                original = source.align
                with self.assertRaisesRegex(MetadataUnavailable, 'GLOBAL_TIME'), observer:
                    observer.begin_read(); rgb, depth = shared.read(); observer.end_read(rgb, depth)
                self.assertIs(source.align, original)

    def test_each_required_raw_exposure_metadata_is_required(self):
        for name in ('frame_timestamp', 'sensor_timestamp', 'actual_exposure'):
            with self.subTest(name=name):
                _, source, shared, observer = setup_source(missing=(name,))
                original = source.align
                with self.assertRaisesRegex(MetadataUnavailable, name), observer:
                    observer.begin_read(); rgb, depth = shared.read(); observer.end_read(rgb, depth)
                self.assertIs(source.align, original)

    def test_clock_drift_does_not_turn_arrival_time_into_exposure(self):
        clock, source, shared, observer = setup_source()
        with observer, self.assertRaisesRegex(MetadataUnavailable, 'clock drift'):
            observer.begin_read(); rgb, depth = shared.read(); clock.offset += 1.; observer.end_read(rgb, depth)

    def test_different_thread_cannot_supply_the_scans_metadata(self):
        _, source, shared, observer = setup_source()
        with observer:
            observer.begin_read()
            values = []
            thread = threading.Thread(target=lambda: values.append(shared.read()))
            thread.start(); thread.join(timeout=2.)
            self.assertFalse(thread.is_alive())
            with self.assertRaisesRegex(MetadataUnavailable, '스캔 thread'):
                observer.end_read(*values[0])

    def test_viewer_read_does_not_replace_owner_thread_packet(self):
        _, source, shared, observer = setup_source()
        with observer:
            observer.begin_read(); rgb, depth = shared.read()
            thread = threading.Thread(target=shared.read)
            thread.start(); thread.join(timeout=2.)
            packet = observer.end_read(rgb, depth)
            self.assertEqual(1, packet.metadata['streams']['color']['frame_number'])
            self.assertEqual(2, source.calls)

    def test_mismatched_rgb_or_depth_cannot_reuse_metadata(self):
        for name in ('rgb', 'depth'):
            with self.subTest(name=name):
                _, _, shared, observer = setup_source()
                with observer:
                    observer.begin_read(); rgb, depth = shared.read()
                    if name == 'rgb': rgb[:] = 255
                    else: depth[:] = 100.
                    with self.assertRaisesRegex(MetadataUnavailable, '같은 aligned'):
                        observer.end_read(rgb, depth)

    def test_stale_buffers_are_flushed_without_inference_and_are_recorded(self):
        clock, source, shared, observer = setup_source(old_first=True)
        with observer:
            _, _, packet = observer.read_fresh(shared.read, fresh_after=10., deadline=11.)
            self.assertEqual(2, source.calls)
            self.assertEqual(1, len(packet.metadata['flushed_buffer_frames']))
            self.assertLess(packet.metadata['flushed_buffer_frames'][0]['exposure_monotonic_interval'][0], 10.)
            self.assertEqual(2, packet.metadata['streams']['depth']['frame_number'])

    def test_stale_buffers_have_a_finite_flush_limit(self):
        clock, source, shared, _ = setup_source(old_first=True)
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, max_flush_frames=0)
        with observer, self.assertRaises(BufferedFrame):
            observer.read_fresh(shared.read, fresh_after=10., deadline=11.)

    def test_repeated_frame_counter_is_not_a_new_sample(self):
        _, source, shared, observer = setup_source()
        with observer:
            observer.read_fresh(shared.read, fresh_after=10., deadline=11.)
            source.number = 0  # 합성 오류: timestamp는 새 값인데 SDK frame 번호는 재사용한다.
            with self.assertRaisesRegex(MetadataUnavailable, '동일/역행'):
                observer.read_fresh(shared.read, fresh_after=10., deadline=11.)

    def test_pose_bracket_cannot_be_replaced_by_a_read_finish_timestamp(self):
        _, _, shared, observer = setup_source()
        with observer:
            observer.begin_read(); rgb, depth = shared.read(); packet = observer.end_read(rgb, depth)
            with self.assertRaisesRegex(MetadataUnavailable, '노출 전체'):
                observer.verify(packet, (10.01, 10.015), (10.02, 10.021), max_pose_skew_s=.25)

    def test_late_blocking_read_is_not_approved_after_deadline(self):
        _, _, shared, observer = setup_source()
        with observer, self.assertRaisesRegex(MetadataUnavailable, '시간 상한'):
            observer.read_fresh(shared.read, fresh_after=10., deadline=10.01)

    def test_scope_restores_align_on_sdk_failure_and_can_be_reused(self):
        _, source, shared, observer = setup_source()
        original = source.align
        with self.assertRaisesRegex(RuntimeError, 'fake SDK failure'), observer:
            observer.begin_read()
            original.process = Mock(side_effect=RuntimeError('fake SDK failure'))
            shared.read()
        self.assertIs(source.align, original)
        original.process = source.process
        with observer:
            observer.begin_read(); rgb, depth = shared.read(); observer.end_read(rgb, depth)
        self.assertIs(source.align, original)

    def test_scope_rejects_nested_observer_without_overwriting_original(self):
        clock, source, shared, observer = setup_source()
        other = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall)
        original = source.align
        with observer:
            installed = source.align
            with self.assertRaisesRegex(MetadataUnavailable, '중첩'):
                with other: pass
            self.assertIs(source.align, installed)
        self.assertIs(source.align, original)

    def test_probe_only_reads_existing_camera_and_flange(self):
        clock, source, shared, observer = setup_source()
        robot = Mock()
        robot.flange.return_value = [0., 0., 500., 0., 180., 0.]
        data = observer.probe(robot)
        self.assertEqual('sdk_exposure_pose_bracket', data['verification'])
        self.assertEqual(2, robot.flange.call_count)
        robot.gripper.assert_not_called(); robot.line.assert_not_called()
        self.assertEqual(1, source.calls)

    def test_probe_refuses_actual_flange_change(self):
        _, source, _, observer = setup_source()
        robot = Mock()
        robot.flange.side_effect = [[0., 0., 500., 0., 180., 0.], [2., 0., 500., 0., 180., 0.]]
        with self.assertRaisesRegex(MetadataUnavailable, '정지 상태'):
            observer.probe(robot)

    def test_capture_keeps_native_eight_inferences_and_sdk_frame_timestamps(self):
        import lab_entry_vision as native
        import track_card
        from lab_stage_observation.perception import capture_shared
        from lab_stage_observation.recording import frame_dict, read_frame
        clock, source, shared, observer = setup_source(old_first=True)
        camera = object.__new__(native.LabVision)
        camera._source, camera._closed, camera._lock = shared, False, threading.RLock()
        camera._tablet = None
        camera._item_model = SimpleNamespace(names={0: 'car_key'})
        camera._tracker, camera._imgsz, camera._device = track_card, 640, None
        camera._preview = Mock()
        robot = Mock(); robot.flange.return_value = [0., 0., 500., 0., 180., 0.]
        original = source.align
        with patch.object(native, '_predict', return_value=[]) as inference:
            frames, error = capture_shared(camera, robot, np.eye(4), Policy(), sensor_observer=observer)
        self.assertFalse(error)
        self.assertEqual(8, len(frames)); self.assertEqual(8, inference.call_count)
        self.assertEqual(9, source.calls)  # raw buffer flush 1회이며 추가 추론은 없다.
        self.assertIs(source.align, original)
        self.assertTrue(all(f.exposure_sync_verified for f in frames))
        self.assertTrue(all(f.captured_at < f.capture_interval[1] for f in frames))
        self.assertEqual(2, frames[0].sensor_metadata['streams']['color']['frame_number'])
        arrays = {}; raw = frame_dict(frames[0], arrays, 'capture')
        restored = read_frame(json.loads(json.dumps(raw)), arrays)
        self.assertEqual(frames[0].captured_at, restored.captured_at)
        self.assertEqual(json.loads(json.dumps(frames[0].sensor_metadata)), restored.sensor_metadata)

    def test_global_time_request_is_opt_in_and_default_never_queries_options(self):
        _, source, shared, observer = setup_source()
        sensors = options_source(source)
        observer.probe(Mock(flange=Mock(return_value=[0., 0., 500., 0., 180., 0.])))
        source.pipe.get_active_profile.assert_not_called()
        self.assertEqual([0., 0., 0.], [s.value for s in sensors])

    def test_opt_in_changes_only_active_video_sensor_and_restores_previous_values(self):
        clock, source, shared, _ = setup_source()
        color, depth, motion = options_source(source, values=(0., 1.))
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        metadata = observer.probe(Mock(flange=Mock(return_value=[0., 0., 500., 0., 180., 0.])))
        self.assertEqual([0., 1., 0.], [s.value for s in (color, depth, motion)])
        self.assertEqual([1., 0.], [call.args[1] for call in color.set_option.call_args_list])
        depth.set_option.assert_not_called(); motion.supports.assert_not_called(); motion.set_option.assert_not_called()
        self.assertTrue(metadata['global_time_option_scope']['restore_complete'])
        self.assertEqual('sdk_exposure_pose_bracket', metadata['verification'])

    def test_already_global_time_enabled_does_not_write_options(self):
        clock, source, shared, _ = setup_source()
        sensors = options_source(source, values=(1., 1.))
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with observer: pass
        for sensor in sensors: sensor.set_option.assert_not_called()

    def test_global_time_unsupported_sensor_fails_before_option_changes(self):
        clock, source, shared, _ = setup_source()
        sensors = options_source(source, unsupported='depth')
        original = source.align
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with self.assertRaisesRegex(MetadataUnavailable, '지원하지'):
            with observer: self.fail('unsupported SDK cannot enter observation')
        self.assertIs(source.align, original)
        for sensor in sensors: sensor.set_option.assert_not_called()

    def test_partial_option_enable_failure_restores_all_changed_sensors(self):
        clock, source, shared, _ = setup_source()
        color, depth, _ = options_source(source)
        error = RuntimeError('synthetic set option failure')
        def fail_after_change(key, value):
            depth.value = value
            if value == 1.: raise error
        depth.set_option.side_effect = fail_after_change
        original = source.align
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with self.assertRaises(RuntimeError) as caught:
            with observer: self.fail('partial option failure must reject capture')
        self.assertIs(error, caught.exception)
        self.assertIs(source.align, original)
        self.assertEqual((0., 0.), (color.value, depth.value))
        self.assertTrue(observer.option_scope['restore_complete'])

    def test_restore_failure_keeps_original_exception_and_restores_align(self):
        clock, source, shared, _ = setup_source()
        color, depth, _ = options_source(source)
        def reject_restore(key, value):
            if value == 0.: raise RuntimeError('synthetic restore failure')
            depth.value = value
        depth.set_option.side_effect = reject_restore
        original = source.align
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        error = RuntimeError('original scan failure')
        with self.assertRaises(RuntimeError) as caught:
            with observer: raise error
        self.assertIs(error, caught.exception)
        self.assertIs(source.align, original)
        self.assertEqual(0., color.value)
        self.assertTrue(observer.restore_errors)
        self.assertTrue(any('원복 실패' in note for note in error.__notes__))

    def test_restore_failure_cannot_return_success(self):
        clock, source, shared, _ = setup_source()
        color, _, _ = options_source(source)
        def reject_restore(key, value):
            if value == 0.: raise RuntimeError('synthetic restore failure')
            color.value = value
        color.set_option.side_effect = reject_restore
        original = source.align
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with self.assertRaisesRegex(MetadataUnavailable, '원복 실패'):
            with observer: pass
        self.assertIs(source.align, original)

    def test_global_time_option_true_does_not_override_measured_hardware_domain(self):
        clock, source, shared, _ = setup_source(domain='hardware_clock')
        sensors = options_source(source)
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with self.assertRaisesRegex(MetadataUnavailable, 'GLOBAL_TIME'):
            observer.probe(Mock(flange=Mock(return_value=[0., 0., 500., 0., 180., 0.])))
        self.assertEqual([0., 0., 0.], [s.value for s in sensors])

    def test_opt_in_discards_old_hardware_clock_buffer_then_measures_real_global_time(self):
        clock, source, shared, _ = setup_source()
        options_source(source)
        def queued_frame(value):
            frame = source.process(value)
            if source.calls == 1:
                frame.color.domain = frame.depth.domain = 'hardware_clock'
            return frame
        source.align.process = queued_frame
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        report = observer.probe(Mock(flange=Mock(return_value=[0., 0., 500., 0., 180., 0.])))
        self.assertEqual(3, source.calls)
        self.assertEqual('global_time', report['time_domain'])
        self.assertEqual(3, report['streams']['color']['frame_number'])
        self.assertEqual('hardware_clock', report['sdk_option_warmup']['frame']['flushed_buffer_frames'][0]['time_domain'])
        self.assertTrue(report['global_time_option_scope']['restore_complete'])

    def test_user_interrupt_during_restore_remains_the_same_interrupt(self):
        clock, source, shared, _ = setup_source()
        color, _, _ = options_source(source)
        interruption = KeyboardInterrupt()
        def interrupt_restore(key, value):
            if value == 0.: raise interruption
            color.value = value
        color.set_option.side_effect = interrupt_restore
        original = source.align
        observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall, request_global_time=True)
        with self.assertRaises(KeyboardInterrupt) as caught:
            with observer: pass
        self.assertIs(interruption, caught.exception)
        self.assertIs(source.align, original)
        self.assertTrue(observer.restore_errors)

    def test_point_three_second_clock_warmup_precedes_native_pose_bracket_and_keeps_limits(self):
        import lab_entry_vision as native
        import track_card
        from lab_stage_observation.geometry import Stage
        from lab_stage_observation.perception import capture_shared, process_view
        for timeout, success in ((15., True), (.2, False)):
            with self.subTest(timeout=timeout):
                clock, source, shared, _ = setup_source()
                options_source(source)
                original = source.align
                def delayed_global(value):
                    frame = source.process(value)
                    if source.calls <= 15:  # 15 * 20 ms = 0.3 s; 정량 frame으로 세지 않는다.
                        frame.color.domain = frame.depth.domain = 'hardware_clock'
                    return frame
                source.align.process = delayed_global
                observer = SensorFrameObserver(shared, monotonic=clock.monotonic, wall_time=clock.wall,
                                               request_global_time=True)
                camera = object.__new__(native.LabVision)
                camera._source, camera._closed, camera._lock = shared, False, threading.RLock()
                camera._tablet = None
                camera._item_model = SimpleNamespace(names={0: 'car_key'})
                camera._tracker, camera._imgsz, camera._device = track_card, 640, None
                camera._preview = Mock()
                queried = []
                def flange():
                    queried.append(clock.now)
                    return [0., 0., 500., 0., 180., 0.]
                robot = Mock(); robot.flange.side_effect = flange
                policy = Policy(capture_timeout_s=timeout)
                record = {}
                with patch.object(native, '_predict', return_value=[]) as inference:
                    if not success:
                        with self.assertRaisesRegex(MetadataUnavailable, '시간 상한'):
                            capture_shared(camera, robot, np.eye(4), policy, sensor_observer=observer, scan_record=record)
                        inference.assert_not_called(); robot.flange.assert_not_called()
                    else:
                        frames, _ = capture_shared(camera, robot, np.eye(4), policy, sensor_observer=observer, scan_record=record)
                        self.assertEqual(8, inference.call_count)
                        self.assertEqual(16, record['diagnostics']['sdk_option_warmup']['raw_reads'])
                        self.assertGreaterEqual(queried[0], 10.3)
                        self.assertTrue(all(f.capture_interval[0] <= f.captured_at <= f.capture_interval[1] for f in frames))
                        self.assertTrue(all(f.capture_interval[1]-f.capture_interval[0] < policy.max_pose_skew_s for f in frames))
                        teaching = {'tray_corner_a': {'tcp': [-125., -125., 0.]},
                                    'tray_corner_b': {'tcp': [125., 125., 0.]},
                                    'tray_pick_axis': {'tcp': [0., 0., 0., 0., 180., 0.]}}
                        stage = Stage.from_teaching(teaching, 'synthetic metadata timing test', policy.grid_mm)
                        view = process_view('sdk-test', 'baseline', frames, stage, np.eye(4), 'synthetic identity', policy)
                        self.assertEqual(8, len(view.frames))
                        self.assertNotIn('exposure_pose_sync_unverified', view.issues)
                        self.assertNotIn('verification', frames[0].sensor_metadata['sdk_option_warmup']['frame'])
                self.assertIs(source.align, original)


if __name__ == '__main__':
    unittest.main()
