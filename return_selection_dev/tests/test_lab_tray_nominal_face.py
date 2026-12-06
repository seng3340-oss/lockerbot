"""넓은 면 눕힘/기울임의 고정 실측 모델 회귀. 실제 장비·모델을 사용하지 않습니다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'scripts'), str(Path(__file__).resolve().parent)]
from lab_entry import item_grasp_depth, tcp_for_contact, LabMotion
from lab_entry_vision import ItemDetection
from lab_tray_motion import TrayMotion
from lab_tray_flow import store_tray
import lab_drawer_space as space
from test_lab_tray_overlap import scene
from lab_tray_types import DIMENSIONS_MM, SurfaceSample, TrayUncertain
from lab_tray_overlap import estimate_item_pose, fit_surface, analyze_overlap
from lab_tray_grasp import make_grasp_plan
from lab_tray_original import overlap_execution_poses
from test_lab_tray_observation import virtual_camera, TEACHING as CAMERA_TEACHING, CALIBRATION

TEACHING = {**CAMERA_TEACHING, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]},
            # 합성 자료: 최신 수납의 손목 비용 계산에 필요한 관절 키만 보완한다.
            "tray_scan": {"tcp": [150., 150., 250., 0., 180., 0.], "joints": [0.] * 6}}
from test_lab_tray_dispatch_regressions import camera_scene


def observed_face(label, *, scale=(1., 1.), tilt=20., side_strip=False):
    width, length, _ = DIMENSIONS_MM[label]
    xs = np.linspace(-width / 2, -width / 4, 31) if side_strip else np.linspace(-width * scale[0] / 2, width * scale[0] / 2, 31)
    x, y = np.meshgrid(xs, np.linspace(-length * scale[1] / 2, length * scale[1] / 2, 41))
    rotation = Rotation.from_euler('y', tilt, degrees=True)
    center = np.array([150., 150., 50.])
    points = rotation.apply(np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))) + center
    return SurfaceSample(label, center.copy(), points, np.array([150., 150., 500.]), np.empty((0, 3)))


def original_body_fixture():
    motion = object.__new__(LabMotion)
    motion.teaching = {**TEACHING, 'tray_pick_axis': {'tcp': [150., 150., 0., 0., 180., 0.]}}
    motion.robot = Mock()
    motion.robot.tcp.return_value = ([150., 150., 250., 0., 180., 0.], 0)
    motion.robot.camera_target_joints.side_effect = lambda *_: np.zeros(6)
    motion.wall_push, motion.place_gap_mm = False, 2.
    events = []
    for name in ('joint', 'taught', 'line', 'open_for_item', 'grip_item', 'lower_to_place',
                 'save_occupancy_image', 'save_observation', 'report_push_result'):
        setattr(motion, name, Mock(side_effect=lambda *a, _name=name, **kw: events.append((_name, a, kw))))
    motion.drawer = Mock(side_effect=lambda *a, **kw: events.append(('drawer', a, kw)))
    motion.pose_reachable = Mock(return_value=True)
    floor = {'corners_base_mm': [[0., 0., 0.], [250., 0., 0.], [250., 160., 0.], [0., 160., 0.]], 'observe_joints': [0.] * 6}
    x, y = np.meshgrid(np.arange(0., 251., 2.), np.arange(0., 161., 2.))
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    vision = Mock()
    vision.observe_drawer.return_value = space.DrawerObservation(points, [], len(points), 0, [])
    record = Mock(side_effect=lambda *a: events.append(('record', a, {})))
    return TrayMotion(motion, vision, None, {2: floor}, (2,), record), events


def original_detection(sample):
    width, length, _ = DIMENSIONS_MM[sample.label]
    footprint = ((-width / 2, -length / 2), (width / 2, -length / 2),
                 (width / 2, length / 2), (-width / 2, length / 2))
    return ItemDetection(sample.label, tuple(sample.center), width, 0., footprint)


class NominalFaceTests(unittest.TestCase):
    def test_every_class_uses_fixed_width_length_thickness_for_small_or_large_observation(self):
        for label, expected in DIMENSIONS_MM.items():
            for scale in ((.25, 1.), (1.5, 1.4)):
                with self.subTest(label=label, scale=scale):
                    sample = observed_face(label, scale=scale)
                    pose = estimate_item_pose(sample)
                    self.assertEqual(expected, (pose.width, pose.length, pose.thickness))
                    np.testing.assert_allclose(pose.normal, Rotation.from_euler('y', 20., degrees=True).apply([0., 0., 1.]), atol=1e-8)
                    plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=sample.center)
                    self.assertEqual(expected[0] + 22., plan.opening_mm)
                    self.assertEqual(expected[0], plan.width_mm)
                    self.assertIsNotNone(pose.size_diagnostic)

    def test_candy_strip_never_selects_a_different_face_or_depth_cap(self):
        sample = observed_face('candy_can', side_strip=True)
        pose = estimate_item_pose(sample)
        self.assertEqual((40., 76., 20.), (pose.width, pose.length, pose.thickness))
        depth_fn = Mock(return_value=45.)
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., depth_fn, source_xyz=sample.center)
        depth_fn.assert_called_once_with(float(sample.center[2]), 0., -10.)
        offset = float((sample.center - pose.top) @ pose.normal)
        self.assertAlmostEqual(offset + 20. - 6., plan.depth_mm, places=7)
        self.assertEqual(62., plan.opening_mm)
        self.assertAlmostEqual(6., -float(np.min(plan.stored_vertices[:, 2])), places=7)

    def test_source_position_stays_original_and_extra_twenty_only_changes_execution_pose(self):
        sample = observed_face('candy_can', side_strip=True)
        pose = estimate_item_pose(sample)
        source = sample.center + [1., 2., 3.]
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=source)
        expected = tcp_for_contact(source, plan.pick[3:], -plan.depth_mm)
        np.testing.assert_allclose(plan.pick, expected, atol=1e-10)
        arrays = [a.copy() for a in (plan.object_in_tcp, plan.stored_vertices, plan.footprint)]
        pick, lift, aligned = overlap_execution_poses(plan)
        axis = Rotation.from_euler('ZYZ', plan.pick[3:], degrees=True).apply([0., 0., 1.])
        np.testing.assert_allclose(np.subtract(pick[:3], plan.pick[:3]), axis * 20., atol=1e-12)
        self.assertEqual(lift[:2], pick[:2])
        self.assertEqual(lift[2], plan.lift[2])
        self.assertEqual(aligned[:3], lift[:3])
        self.assertEqual((pick, lift, aligned), overlap_execution_poses(plan))
        for before, after in zip(arrays, (plan.object_in_tcp, plan.stored_vertices, plan.footprint)):
            np.testing.assert_array_equal(before, after)

    def test_original_closing_yaw_is_kept_when_mapped_to_observed_plane(self):
        sample = replace(observed_face('car_key', side_strip=True), closing_axis_deg=35.)
        pose = estimate_item_pose(sample)
        self.assertAlmostEqual(0., float(pose.closing @ pose.normal), places=9)
        angle = np.degrees(np.arctan2(pose.closing[1], pose.closing[0]))
        self.assertAlmostEqual(0., float(np.remainder(angle - 35. + 90., 180.) - 90.), places=7)
        expected_top = sample.center - pose.normal * float((sample.center - sample.points[0]) @ pose.normal)
        np.testing.assert_allclose(pose.top, expected_top, atol=1e-8)
        self.assertEqual((40., 83., 17.), (pose.width, pose.length, pose.thickness))

    def test_depth_extent_variation_is_diagnostic_but_normal_and_position_variation_still_hold(self):
        sample = replace(observed_face('candy_can', side_strip=True), width_spread_mm=100.)
        pose = estimate_item_pose(sample)
        self.assertEqual((40., 76., 20.), (pose.width, pose.length, pose.thickness))
        for field, value in (('normal_spread_deg', 20.), ('position_spread_mm', 20.), ('axis_spread_deg', 40.)):
            with self.subTest(field=field), self.assertRaises(TrayUncertain):
                estimate_item_pose(replace(sample, **{field: value}))

    def test_actual_original_body_keeps_twenty_lift_align_height_and_close_then_record(self):
        owner, events = original_body_fixture()
        sample = observed_face('candy_can', side_strip=True)
        plan = make_grasp_plan(estimate_item_pose(sample), [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=sample.center)
        original = LabMotion.store_items_planned
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
            stored = owner.store_overlap([plan], scene(sample), -10.)
        self.assertEqual('candy_can', stored)
        self.assertEqual(1, body.call_count)
        self.assertFalse(owner.in_hand)
        self.assertIsNone(owner.level)
        expected = overlap_execution_poses(plan)
        lines = [call.args[0] for call in owner.motion.line.call_args_list]
        for index in range(3):
            np.testing.assert_allclose(lines[index], expected[index])
        self.assertAlmostEqual(8., owner.motion.lower_to_place.call_args.args[0][2], places=7)
        close = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][1] is False)
        self.assertLess(close, next(i for i, e in enumerate(events) if e[0] == 'record'))

    def test_original_body_gripper_failure_propagates_without_release_close_or_record(self):
        owner, _ = original_body_fixture()
        sample = observed_face('candy_can')
        plan = make_grasp_plan(estimate_item_pose(sample), [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=sample.center)
        owner.motion.grip_item.side_effect = RuntimeError('RG2 failure')
        with patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, 'RG2 failure'):
            owner.store_overlap([plan], scene(sample), -10.)
        self.assertTrue(owner.in_hand)
        owner.record.assert_not_called()
        owner.motion.robot.gripper.assert_not_called()
        self.assertFalse(any(call.args[1] is False for call in owner.motion.drawer.call_args_list))

    def test_real_eight_frame_depth_extent_variation_does_not_change_nominal_overlap_classification(self):
        vision, robot, _, _ = virtual_camera(item=False)
        transform = vision._tracker.transform_points
        vision._tracker.transform_points = lambda points, *args: transform(points, *args) + [0., 0., 20.]
        mask = np.zeros((480, 640), np.uint8)
        mask[192:288, 295:346] = 255
        frames = []
        for width in (19, 22, 31, 35, 21, 34, 23, 33):
            depth = np.full(mask.shape, 520., np.float32)
            depth[mask > 0] = 0.
            depth[194:286, 297:297 + width] = 480.
            frames.append(depth)
        image = vision._read()[0]
        vision._read = Mock(side_effect=[(image, d) for d in frames])
        found = [{'label': 'candy_can', 'conf': .95, 'mask': mask}]
        with patch('lab_entry_vision._predict', return_value=found) as predict, redirect_stdout(io.StringIO()):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING, method='center_normal')
        self.assertEqual(8, vision._read.call_count)
        self.assertEqual(8, predict.call_count)
        self.assertTrue(observation.overlap_detected)
        self.assertGreater(observation.items[0].width_spread_mm, 5.)
        self.assertEqual('overlap', analyze_overlap(observation, 0.).state)
        owner, _ = original_body_fixture()
        outer, dialog, normal = Mock(), Mock(), Mock()
        empty = replace(observation, items=(), detected_labels=(), scan_detections=[],
                        points=np.empty((0, 3)), point_labels=np.array([], dtype=str),
                        overlap_detected=False, overlap_relations=(), issues=())
        outer.observe_tray.side_effect = [observation, empty]
        original = LabMotion.store_items_planned
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
            result = store_tray(outer, owner.motion.robot, None, owner.motion.teaching, dialog,
                                owner, normal, item_grasp_depth, -10., method='center_normal')
        self.assertTrue(result.complete)
        self.assertEqual(('candy_can',), result.stored)
        self.assertEqual(1, body.call_count)
        normal.assert_not_called()
        dialog.wait_for_rearrangement.assert_not_called()

    def test_clear_scene_calls_actual_original_body_once_with_observed_width_and_zero_extra_offset(self):
        owner, _ = original_body_fixture()
        sample = observed_face('candy_can', tilt=0.)
        sample = replace(sample, center=sample.center - [0., 0., 30.], points=sample.points - [0., 0., 30.])
        detection = replace(original_detection(sample), width_mm=37.)
        observation = replace(scene(sample), overlap_detected=False, scan_detections=[detection])
        vision, dialog = Mock(), Mock()
        vision.observe_tray.return_value = observation
        def normal(obs, record):
            owner.motion.store_items_planned(obs.scan_detections, (2,), owner.floors, owner.vision, None, -10., record)
        original = LabMotion.store_items_planned
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_tray_original.overlap_execution_poses', side_effect=AssertionError('clear extra offset')), \
                patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
            result = store_tray(vision, owner.motion.robot, None, owner.motion.teaching, dialog, owner, normal, item_grasp_depth, -10.)
        self.assertTrue(result.complete)
        self.assertEqual(1, body.call_count)
        self.assertIs(observation.scan_detections, body.call_args.args[1])
        self.assertEqual(590, owner.motion.open_for_item.call_args.args[0])
        dialog.wait_for_rearrangement.assert_not_called()

    def test_actual_body_upper_close_record_then_rescan_and_original_lower_storage(self):
        owner, events = original_body_fixture()
        upper = observed_face('candy_can', side_strip=True)
        lower = observed_face('ear_phone_case', tilt=0.)
        lower = replace(lower, center=lower.center - [0., 0., 28.], points=lower.points - [0., 0., 28.])
        stacked = scene(upper, lower)
        clear = replace(scene(lower), overlap_detected=False, scan_detections=[original_detection(lower)])
        vision, dialog = Mock(), Mock()
        def observe(*args, **kwargs):
            events.append(('rescan', (), {}))
            return stacked if vision.observe_tray.call_count == 1 else clear
        vision.observe_tray.side_effect = observe
        original = LabMotion.store_items_planned
        normal = Mock()
        with patch.object(LabMotion, 'store_items_planned', autospec=True, side_effect=original) as body, \
                patch('lab_entry.time.sleep'), redirect_stdout(io.StringIO()):
            result = store_tray(vision, owner.motion.robot, None, owner.motion.teaching, dialog, owner, normal, item_grasp_depth, -10.)
        self.assertTrue(result.complete)
        self.assertEqual(('candy_can', 'ear_phone_case'), result.stored)
        self.assertEqual(2, body.call_count)
        self.assertEqual(2, vision.observe_tray.call_count)
        normal.assert_not_called()
        names = [e[0] for e in events]
        first_record = names.index('record')
        second_scan = [i for i, e in enumerate(events) if e[0] == 'rescan'][1]
        first_close = next(i for i, e in enumerate(events) if e[0] == 'drawer' and e[1][1] is False)
        # 이전 물품별 닫기/기록 기대는 보관합니다. 이제 같은 서랍을 유지하고 마지막에 닫습니다.
        # self.assertLess(first_record, second_scan)
        self.assertLess(second_scan, first_close)
        self.assertLess(first_close, first_record)

    def test_missing_depth_unstable_normal_and_original_maximum_opening_still_reject(self):
        sample = observed_face('candy_can')
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(replace(sample, points=sample.points[:10]))
        with self.assertRaises(TrayUncertain):
            estimate_item_pose(replace(sample, normal_spread_deg=20.))
        pose = estimate_item_pose(sample)
        with self.assertRaisesRegex(TrayUncertain, '110'):
            make_grasp_plan(replace(pose, width=90.), [0., 180., 0.], 42., -10., item_grasp_depth, source_xyz=sample.center)

    def test_rejected_reflection_boundary_is_not_an_active_clear_bypass(self):
        vision, robot, _, depth = virtual_camera(item=False)
        transform = vision._tracker.transform_points
        vision._tracker.transform_points = lambda points, *args: transform(points, *args) + [0., 0., 20.]
        depth[:] = 520.
        mask = np.zeros(depth.shape, np.uint8)
        mask[192:288, 295:346] = 255
        depth[mask > 0] = 0.
        depth[194:286, 297:332] = 480.
        found = [{'label': 'candy_can', 'conf': .95, 'mask': mask}]
        with patch('lab_entry_vision._predict', return_value=found), redirect_stdout(io.StringIO()):
            observation = vision.observe_tray(robot, CALIBRATION, TEACHING)
        self.assertTrue(observation.overlap_detected)
        self.assertIn(('candy_can', None), observation.overlap_relations)
        self.assertFalse(observation.scan_error)
        self.assertTrue(observation.items)


if __name__ == '__main__':
    unittest.main()
