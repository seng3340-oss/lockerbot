"""원본 수납 본체를 재사용하는 개방 유지 세션. 물리 입출력은 모두 Mock입니다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
from lab_entry import LabMotion, item_grasp_depth, SAFE
from lab_entry_vision import LabVisionTimeout
from lab_tray_flow import store_tray
from lab_tray_types import TrayUncertain
from test_lab_tray_nominal_face import original_body_fixture, observed_face, original_detection
from test_lab_tray_overlap import scene
import lab_drawer_space as space


def session_fixture():
    owner, events = original_body_fixture()
    upper = observed_face('candy_can', side_strip=True)
    lower = observed_face('ear_phone_case', tilt=0.)
    lower = replace(lower, center=lower.center - [0., 0., 28.], points=lower.points - [0., 0., 28.])
    moved = replace(lower, center=lower.center + [31., -17., 0.], points=lower.points + [31., -17., 0.])
    detection = replace(original_detection(moved), short_axis_deg=27., axis_period_deg=90.)
    stacked = scene(upper, lower)
    clear = replace(scene(moved), overlap_detected=False, scan_detections=[detection])
    return owner, events, stacked, clear, detection


class DrawerSessionTests(unittest.TestCase):
    def run_flow(self, owner, events, observations, *, response='timeout'):
        vision, dialog, normal = Mock(), Mock(), Mock()
        iterator = iter(observations)
        def observe(*args, **kwargs):
            events.append(('rescan', (), {}))
            value = next(iterator)
            if isinstance(value, BaseException):
                raise value
            return value
        vision.observe_tray.side_effect = observe
        dialog.wait_for_rearrangement.return_value = response
        original = LabMotion.store_items_planned
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
            result = store_tray(vision, owner.motion.robot, None, owner.motion.teaching, dialog,
                                owner, normal, item_grasp_depth, -10.)
        return result, vision, dialog, normal, body

    def test_same_drawer_opens_and_closes_once_and_uses_fresh_moved_lower_pick(self):
        owner, events, stacked, clear, detection = session_fixture()
        with redirect_stdout(io.StringIO()):
            expected, _ = LabMotion.prepare_picks(owner.motion, [detection], -10.)
        result, vision, dialog, normal, body = self.run_flow(owner, events, [stacked, clear])
        self.assertTrue(result.complete)
        self.assertEqual(('candy_can', 'ear_phone_case'), result.stored)
        self.assertEqual(2, body.call_count)
        self.assertIs(clear.scan_detections, body.call_args_list[1].args[1])
        self.assertEqual(2, vision.observe_tray.call_count)
        self.assertEqual([(2, True), (2, False)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
        lower_lines = [c.args[0] for c in owner.motion.line.call_args_list]
        self.assertTrue(any(np.allclose(pose, expected[0]['pick']) for pose in lower_lines))
        self.assertEqual(expected[0]['opening'], owner.motion.open_for_item.call_args.args[0])
        normal.assert_not_called()
        dialog.wait_for_rearrangement.assert_not_called()
        record_indices = [i for i, e in enumerate(events) if e[0] == 'record']
        close = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][1] is False)
        second_scan = [i for i, e in enumerate(events) if e[0] == 'rescan'][1]
        places = [i for i, e in enumerate(events) if e[0] == 'lower_to_place']
        self.assertEqual(2, len(record_indices))
        self.assertLess(second_scan, close)
        self.assertTrue(all(i > close for i in record_indices))
        views = [i for i, e in enumerate(events) if e[0] == 'joint' and '관측 자세' in e[1][0]]
        for start, stop in ((places[0], second_scan), (second_scan, views[1])):
            safe = [e for e in events[start + 1:stop] if e[0] == 'joint' and e[1][0] == '서랍 Safe Point']
            self.assertTrue(safe)
            for e in safe:
                np.testing.assert_array_equal(SAFE, e[1][1])
        self.assertFalse(owner.in_hand)
        self.assertIsNone(owner.level)
        self.assertFalse(owner._pending_records)

    def test_level_change_closes_and_flushes_previous_level_before_opening_next(self):
        owner, events, stacked, clear, _ = session_fixture()
        owner.level_order = (2, 1)
        owner.floors[1] = owner.floors[2]
        empty = owner.vision.observe_drawer.return_value
        full = space.DrawerObservation(empty.points + [0., 0., 100.], [], len(empty.points), 0, [])
        owner.vision.observe_drawer.side_effect = [empty, full, empty]
        result, _, _, _, _ = self.run_flow(owner, events, [stacked, clear])
        self.assertTrue(result.complete)
        calls = owner.motion.drawer.call_args_list
        self.assertEqual([(2, True), (2, False), (1, True), (1, False)], [(c.args[0], c.args[1]) for c in calls])
        self.assertEqual({'chain_next': True}, calls[1].kwargs)
        close2 = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][:2] == (2, False))
        record2 = next(i for i, e in enumerate(events) if e[0] == 'record' and e[1][2] == 'drawer:main:level:2')
        open1 = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][:2] == (1, True))
        self.assertLess(close2, record2)
        self.assertLess(record2, open1)
        close1 = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][:2] == (1, False))
        self.assertTrue(all(i > close1 for i, e in enumerate(events) if e[0] == 'record' and e[1][2] == 'drawer:main:level:1'))

    def test_cancel_or_rearrangement_timeout_closes_empty_gripper_and_records_only_upper(self):
        for response in ('cancelled', 'timeout'):
            with self.subTest(response=response):
                owner, events, stacked, clear, _ = session_fixture()
                bad = replace(clear, overlap_detected=None, issues=('테스트 관측 보류',))
                result, _, dialog, normal, _ = self.run_flow(owner, events, [stacked, bad], response=response)
                self.assertFalse(result.complete)
                self.assertEqual(('candy_can',), result.stored)
                self.assertEqual(('ear_phone_case',), result.deferred)
                self.assertEqual([(2, True), (2, False)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
                dialog.wait_for_rearrangement.assert_called_once()
                normal.assert_not_called()
                self.assertEqual(['candy_can'], [e[1][0] for e in events if e[0] == 'record'])
                self.assertFalse(owner._pending_records)

    def test_four_technical_timeouts_after_upper_close_and_flush_without_rearrangement(self):
        owner, events, stacked, _, _ = session_fixture()
        errors = [LabVisionTimeout('only 3/8 still frames within 15.0s') for _ in range(4)]
        result, vision, dialog, _, body = self.run_flow(owner, events, [stacked, *errors])
        self.assertEqual(5, vision.observe_tray.call_count)
        self.assertEqual(1, body.call_count)
        self.assertFalse(result.complete)
        self.assertEqual(('candy_can',), result.stored)
        self.assertEqual(('ear_phone_case',), result.deferred)
        dialog.wait_for_rearrangement.assert_not_called()
        self.assertIn('기술', result.reason)
        self.assertFalse(owner._pending_records)

    def test_lower_in_hand_failure_or_interrupt_never_closes_releases_or_records(self):
        for stage in ('grip', 'lift', 'interrupt'):
            with self.subTest(stage=stage):
                owner, events, stacked, clear, _ = session_fixture()
                fault_seen = [False]
                commands_after_fault = []
                def gripper(command):
                    events.append(('gripper', (command,), {}))
                    if fault_seen[0]:
                        commands_after_fault.append(command)
                owner.motion.robot.gripper.side_effect = gripper
                gripped = [0]
                if stage in ('grip', 'interrupt'):
                    error = KeyboardInterrupt() if stage == 'interrupt' else RuntimeError('lower grip failed')
                    def grip(label):
                        gripped[0] += 1
                        if gripped[0] == 2:
                            fault_seen[0] = True
                            raise error
                        events.append(('grip_item', (label,), {}))
                    owner.motion.grip_item.side_effect = grip
                else:
                    error = RuntimeError('lower lift failed')
                    def grip(label):
                        gripped[0] += 1
                        events.append(('grip_item', (label,), {}))
                    owner.motion.grip_item.side_effect = grip
                    def line(*args, **kwargs):
                        if gripped[0] == 2:
                            fault_seen[0] = True
                            raise error
                        events.append(('line', args, kwargs))
                    owner.motion.line.side_effect = line
                with self.assertRaises(type(error)) as caught:
                    self.run_flow(owner, events, [stacked, clear])
                self.assertIs(error, caught.exception)
                self.assertTrue(owner.in_hand)
                self.assertEqual(2, owner.level)
                self.assertEqual([(2, True)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
                self.assertEqual(['candy_can'], [entry[0] for entry in owner._pending_records])
                self.assertFalse(any(e[0] == 'record' for e in events))
                self.assertTrue(fault_seen[0])
                self.assertTrue(owner.motion.robot.gripper.called)  # 상부의 정상 놓기는 수행됐다.
                # 최신 본체의 정상 release 뒤 55 mm 대기 개방은 허용한다.
                # 오류 이후에는 개방·닫기 등 어떤 그리퍼 명령도 추가되면 안 된다.
                self.assertEqual([], commands_after_fault)

    def test_close_failure_does_not_record_and_explicit_retry_does_not_duplicate(self):
        owner, events, stacked, clear, _ = session_fixture()
        def fail_close(*args, **kwargs):
            events.append(('drawer', args, kwargs))
            if args[1] is False:
                raise RuntimeError('close failed')
        owner.motion.drawer.side_effect = fail_close
        with self.assertRaisesRegex(RuntimeError, 'close failed'):
            self.run_flow(owner, events, [stacked, clear])
        self.assertFalse(owner.in_hand)
        self.assertEqual(2, owner.level)
        self.assertEqual(2, len(owner._pending_records))
        self.assertFalse(any(e[0] == 'record' for e in events))
        self.assertEqual(1, sum(c.args[1] is False for c in owner.motion.drawer.call_args_list))
        owner.motion.drawer.side_effect = lambda *a, **kw: events.append(('drawer', a, kw))
        owner.close()  # Mock 환경의 명시적 복구. 제품이 자동 재시도한 것이 아닙니다.
        records = [e for e in events if e[0] == 'record']
        self.assertEqual(2, len(records))
        self.assertEqual(2, len({e[1][0] for e in records}))
        call_count = owner.motion.drawer.call_count
        owner.close()
        self.assertEqual(call_count, owner.motion.drawer.call_count)
        self.assertEqual(records, [e for e in events if e[0] == 'record'])

    def test_initial_clear_keeps_original_body_and_does_not_start_a_session(self):
        owner, events, _, clear, _ = session_fixture()
        vision, dialog = Mock(), Mock()
        vision.observe_tray.return_value = clear
        def normal(observation, record):
            owner.motion.store_items_planned(observation.scan_detections, (2,), owner.floors, owner.vision, None, -10., record)
        original = LabMotion.store_items_planned
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_entry.time.sleep'), patch('lab_tray_original.overlap_execution_poses', side_effect=AssertionError('normal offset')), \
                redirect_stdout(io.StringIO()):
            result = store_tray(vision, owner.motion.robot, None, owner.motion.teaching, dialog, owner, normal, item_grasp_depth, -10.)
        self.assertTrue(result.complete)
        self.assertEqual(1, body.call_count)
        self.assertFalse(owner.session_active)
        self.assertEqual([(2, True), (2, False)], [(c.args[0], c.args[1]) for c in owner.motion.drawer.call_args_list])
        self.assertFalse(owner._pending_records)

    def test_no_space_for_lower_closes_and_flushes_already_placed_upper(self):
        owner, events, stacked, clear, _ = session_fixture()
        empty = owner.vision.observe_drawer.return_value
        full = space.DrawerObservation(empty.points + [0., 0., 100.], [], len(empty.points), 0, [])
        owner.vision.observe_drawer.side_effect = [empty, full]
        result, _, dialog, _, _ = self.run_flow(owner, events, [stacked, clear])
        self.assertFalse(result.complete)
        self.assertEqual(('candy_can',), result.stored)
        self.assertEqual(('ear_phone_case',), result.deferred)
        self.assertEqual(['candy_can'], [e[1][0] for e in events if e[0] == 'record'])
        dialog.wait_for_rearrangement.assert_not_called()
        self.assertFalse(owner._pending_records)


if __name__ == '__main__':
    unittest.main()
