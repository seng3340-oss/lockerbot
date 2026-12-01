"""가짜 센서와 카드 실행부로 데이터 수집 경로를 검증한다."""
from dataclasses import dataclass
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from card_v5_record_bridge import run
from field_capture import Episode, MODELS, TASKS, append_row, model_info, rows


class CaptureTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.cv = self.root / 'cv_realsense_test/output/window'
        self.cv.mkdir(parents=True)
        self.poses = self.root / 'terminal_runtime/output'
        self.poses.mkdir(parents=True)
        self.trial = self.root / 'transfer_runs/test'
        self.trial.mkdir(parents=True)

    def episode(self, task='card_holder_place', camera='staged'):
        episode = Episode(self.root / 'capture', self.root, self.trial, task, camera,
                          'card-01', 'slot-2', enable_ros=False)
        self.addCleanup(episode.worker.join, 5)
        self.addCleanup(episode.stop)
        return episode

    def test_git_models_are_selectable_and_recorded_with_hash(self):
        for key, model in MODELS.items():
            with self.subTest(key=key):
                info = model_info(key)
                self.assertEqual(key, info['key'])
                self.assertTrue(Path(info['path']).is_file())
                self.assertEqual(64, len(info['sha256']))
                episode = Episode(self.root / 'capture', self.root, self.trial, 'stage_pick', 'staged',
                                  'item', 'model test', model_key=key, enable_ros=False)
                self.addCleanup(episode.stop)
                self.addCleanup(episode.worker.join, 5)
                self.assertEqual(info, episode.manifest['model'])
                episode.finish('unknown', '')

    def frame(self, value):
        path = self.cv / 'latest_rgbd.npz'
        pending = path.with_suffix('.tmp.npz')
        np.savez_compressed(pending, color_bgr=np.full((2, 3, 3), value, dtype=np.uint8),
                            depth_m=np.full((2, 3), 0.5, dtype=np.float32),
                            report_json=json.dumps({'frame': value, 'camera_frame_timestamp_ms': 99}),
                            intrinsics_json='{"fx": 120}', pose_json='null')
        pending.replace(path)
        return path

    def test_card_holder_episode_excludes_stale_data_and_preserves_rgbd(self):
        old_frame = self.frame(0)
        os.utime(old_frame, (time.time() - 10,) * 2)
        source_events = self.trial / 'events.jsonl'
        append_row(source_events, at='2020-01-01T00:00:00+00:00', event='COMMAND_BEGIN')
        episode = self.episode()
        now = time.time()
        self.frame(1)
        (self.poses / 'robot_pose_history.json').write_text(json.dumps(
            {'samples': [{'received_at_unix': now, 'actual_joints_deg': [3] * 6}]}))
        append_row(source_events, at=time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime(now + 1)) + '+00:00',
                   event='COMMAND_DONE', gripper={'grip': False, 'width_mm': 22})
        append_row(episode.path / 'ros_samples.jsonl', source='tool_force_base',
                   data={'success': False, 'tool_force': [float('nan')]})
        time.sleep(.4)
        manifest = episode.finish('failure', '카드가 슬롯을 벗어남')
        self.assertEqual(manifest['task'], 'card_holder_place')
        self.assertEqual(manifest['outcome'], 'failure')
        self.assertEqual(manifest['rgbd_frames'], 1)
        self.assertEqual(manifest['pose_samples'], 1)
        self.assertEqual(manifest['trial_events'], 1)
        self.assertIn('tool_force', manifest['missing_sources'])
        self.assertIsNone(next(rows(episode.path / 'ros_samples.jsonl'))['data']['tool_force'][0])
        index = next(rows(episode.path / 'staged/frames.jsonl'))
        self.assertEqual(index['camera_timestamp_ms'], 99)
        self.assertEqual(index['intrinsics']['fx'], 120)
        with np.load(episode.path / 'staged' / index['file'], allow_pickle=False) as frame:
            self.assertTrue((frame['color_bgr'] == 1).all())
            self.assertTrue((frame['depth_m'] == .5).all())

    def test_all_five_tasks_can_preserve_an_unknown_outcome(self):
        self.assertEqual(set(TASKS), {'card_pick', 'card_holder_place', 'stage_pick', 'tray_pick', 'drawer_place'})
        for task in TASKS:
            with self.subTest(task=task):
                episode = self.episode(task)
                manifest = episode.finish('unknown', '')
                self.assertEqual(manifest['outcome'], 'unknown')
                self.assertIn('rgbd', manifest['missing_sources'])

    def test_card_bridge_preserves_motion_result_and_existing_exception(self):
        @dataclass
        class Intrinsics:
            fx: float = 123.

        class Camera:
            def read(self):
                return SimpleNamespace(color=np.ones((2, 3, 3), dtype=np.uint8),
                                       depth=np.ones((2, 3)), intr=Intrinsics(), stamp=time.time())

        class Perception:
            def recognize(self, render):
                return 'private-label', None

            def acquire_grasp(self, label, render):
                return {'center_mm': np.array([1, 2, 3])}

        class Robot:
            def request(self, key, timeout=2, **fields):
                if key == 'gripper':
                    raise RuntimeError('device offline')
                return {'success': True}

        track = SimpleNamespace(adapters=SimpleNamespace(RealSenseCamera=Camera), BadgePerception=Perception,
                                config_path=lambda name: self.root / name)

        def main():
            perception = Perception()
            perception.last_frame = track.adapters.RealSenseCamera().read()
            perception.recognize(None)
            perception.acquire_grasp('test', None)
            robot = Robot()
            robot.request('view_movej', pos=[1, 2, 3])
            robot.request('gripper', command='c')

        track.main = main
        package = ModuleType('lockerbot_perception')
        package.track_card_v5 = track
        robot_module = ModuleType('lockerbot_perception.vendor.card_motion.track_card')
        robot_module.Robot = Robot
        folder = self.root / 'bridge'
        with patch.dict(sys.modules, {package.__name__: package, robot_module.__name__: robot_module}):
            with self.assertRaisesRegex(RuntimeError, 'device offline'):
                run(folder)
        events = list(rows(folder / 'events.jsonl'))
        self.assertEqual([record['event'] for record in events],
                         ['CV_BADGE_CONFIRMED', 'CV_GRASP_TARGET', 'COMMAND_REQUEST',
                          'COMMAND_RESPONSE', 'COMMAND_REQUEST', 'COMMAND_ERROR'])
        self.assertEqual(events[1]['geometry']['center_mm'], [1, 2, 3])
        self.assertEqual(events[-1]['error'], 'device offline')
        self.assertIs(track.adapters.RealSenseCamera, Camera)
        self.assertEqual(json.loads((folder / 'bridge.json').read_text())['rgbd_frames'], 1)
