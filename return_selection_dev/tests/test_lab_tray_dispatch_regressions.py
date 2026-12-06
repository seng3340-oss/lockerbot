"""일반 출근 보존과 겹침 분기 회귀 검사. 가상 깊이/장비 Mock만 사용한다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(Path(__file__).resolve().parent)]

import lab_drawer_space as space
from lab_entry import LabMotion, item_grasp_depth
from lab_tray_flow import store_tray
from lab_tray_grasp import make_grasp_plan
from lab_tray_motion import TrayMotion
from lab_tray_overlap import detect_overlap
from lab_tray_test import normal_store
from lab_tray_types import ItemPose, TrayPolicy, TrayUncertain
from test_lab_tray_observation import TEACHING, virtual_camera, CALIBRATION


def camera_scene(kind="normal_single", *, slope=0., offset=0., holes=False):
    vision, robot, _, depth = virtual_camera(item=False)
    u = np.indices(depth.shape)[1]
    denominator = 1. + slope * (u - 320.) / 600.
    depth[:] = 500. / denominator
    found = []

    def add(label, box, height):
        mask = np.zeros(depth.shape, np.uint8)
        y0, y1, x0, x1 = box
        mask[y0:y1, x0:x1] = 255
        values = (500. - height) / denominator
        depth[mask > 0] = values[mask > 0]
        found.append({"label": label, "mask": mask, "conf": .95})

    if kind == "normal_single":
        add("candy_can", (191, 290, 294, 347), 20. * np.sqrt(1. + slope * slope))
    elif kind in ("normal_multi", "nonplanar_multi"):
        add("candy_can", (190, 288, 220, 272), 20.)
        add("ear_phone_case", (205, 273, 380, 448), 22.)
        if kind == "nonplanar_multi":
            rr, cc = np.indices(depth.shape)
            noise = 4. * np.sin(rr / 7.) * np.cos(cc / 7.)
            for item in found:
                depth[item["mask"] > 0] += noise[item["mask"] > 0]
            depth[100:150, 300:340] = 480.  # 트레이 안·물품 밖의 측정 높이도 일반 파지 조건으로 추가하지 않는다.
    elif kind == "normal_side":
        add("candy_can", (190, 289, 307, 334), 40.)
    elif kind == "normal_upright":
        add("candy_can", (212, 268, 306, 334), 76.)
    elif kind == "hidden_stack":
        add("candy_can", (191, 290, 294, 347), 38.)
    elif kind in ("visible_stack", "tilted_stack"):
        add("lip_balm", (194, 287, 339, 362), 18.)
        height = 20. + (u - 294.) * 22. / 52. if kind == "tilted_stack" else 38.
        add("candy_can", (191, 290, 294, 347), height)
        found[0]["mask"][found[1]["mask"] > 0] = 0
    elif kind == "concave_gap":
        add("car_key", (185, 295, 280, 332), 17.)
        # C형 윤곽의 열린 부분은 실제 바닥 깊이이며 다른 물품과 닿지 않는다.
        found[0]["mask"][198:282, 291:332] = 0
        depth[198:282, 291:332] = 500.
        add("ear_phone_case", (207, 275, 305, 373), 22.)
        assert not np.any((found[0]["mask"] > 0) & (found[1]["mask"] > 0))
    elif kind == "depthless":
        add("candy_can", (191, 290, 294, 347), 20.)
        depth[found[0]["mask"] > 0] = 0.
    else:
        raise ValueError(kind)

    if holes:
        union = np.zeros(depth.shape, bool)
        for item in found:
            union |= item["mask"] > 0
        depth[(u >= 291) & ~union] = 0.
    if offset:
        transform = vision._tracker.transform_points
        vision._tracker.transform_points = lambda points, *args: transform(points, *args) + [0., 0., offset]
    return vision, robot, found, depth


class DispatchRegressionTests(unittest.TestCase):
    def run_flow(self, kind="normal_single", **options):
        vision, robot, found, _ = camera_scene(kind, **options)
        teaching = {**TEACHING, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}
        executor, motion, dialog = Mock(), Mock(), Mock()
        executor.in_hand = False
        executor.reason = "mock: 수납 공간 없음"
        # 이전 별도 계획 경로 대신 원본 본체 어댑터의 공간 부족 반환을 모의한다.
        # executor.find_slots.return_value = None
        executor.store_overlap.return_value = None
        dialog.wait_for_rearrangement.return_value = "timeout"
        baseline_motion = object.__new__(LabMotion)
        baseline_motion.teaching = teaching
        received, prepared = [], []

        def original_store(detections, levels, floors, current_vision, calibration, correction, record):
            picks, _ = baseline_motion.prepare_picks(detections, correction)
            prepared.extend(picks)
            for detection in detections:
                record(detection.label, "BELONGING", "drawer:main:level:2")

        motion.store_items_planned.side_effect = original_store

        def normal(observation, record):
            received.append(observation)
            normal_store(motion, vision, robot, CALIBRATION, teaching, {}, (2, 1), -10., observation, record)

        normal = Mock(side_effect=normal)
        output = io.StringIO()
        policy = replace(TrayPolicy(), additional_requests=0, rearrange_seconds=0.)
        with redirect_stdout(output), patch("lab_entry_vision._predict", return_value=found), \
                patch("lab_tray_flow.time.sleep"), patch("lab_tray_flow.make_grasp_plan", wraps=make_grasp_plan) as new_grasp:
            result = store_tray(vision, robot, CALIBRATION, teaching, dialog, executor, normal,
                                item_grasp_depth, -10., policy=policy)
        return result, normal, new_grasp, dialog, executor, motion, received, prepared, output.getvalue()

    def assert_original_route(self, kind="normal_single", **options):
        vision, robot, found, _ = camera_scene(kind, **options)
        with redirect_stdout(io.StringIO()), patch("lab_entry_vision._predict", return_value=found):
            baseline = vision.scan_items(robot, CALIBRATION)
        reference = object.__new__(LabMotion)
        reference.teaching = {**TEACHING, "tray_pick_axis": {"tcp": [150., 150., 0., 0., 180., 0.]}}
        with redirect_stdout(io.StringIO()):
            expected, _ = reference.prepare_picks(baseline, -10.)
        result, normal, new_grasp, dialog, executor, motion, received, prepared, _ = self.run_flow(kind, **options)
        self.assertTrue(result.complete)
        normal.assert_called_once()
        new_grasp.assert_not_called()
        dialog.wait_for_rearrangement.assert_not_called()
        executor.find_slots.assert_not_called()
        executor.store_overlap.assert_not_called()
        executor.execute.assert_not_called()
        self.assertEqual(expected, prepared)
        self.assertIs(received[0].scan_detections, motion.store_items_planned.call_args.args[0])

    def test_sloped_floor_with_one_sided_depth_uses_original_route(self):
        self.assert_original_route(slope=.15, holes=True)

    def test_shared_coordinate_offset_does_not_change_normal_dispatch(self):
        self.assert_original_route("normal_multi", offset=15.)

    def test_nonplanar_candy_and_earphone_keep_original_pick_values(self):
        self.assert_original_route("nonplanar_multi")

    def test_concave_empty_gap_is_not_a_support_relationship(self):
        self.assert_original_route("concave_gap")

    def test_side_and_upright_items_are_not_hidden_stacks(self):
        for kind in ("normal_side", "normal_upright"):
            with self.subTest(kind=kind):
                self.assert_original_route(kind)

    def test_original_depth_error_remains_a_hold(self):
        result, normal, new_grasp, dialog, executor, _, _, _, output = self.run_flow("depthless")
        self.assertFalse(result.complete)
        self.assertEqual(("candy_can",), result.deferred)
        normal.assert_not_called()
        new_grasp.assert_not_called()
        executor.execute.assert_not_called()
        self.assertEqual(3, output.count("[자동 재관측"))
        self.assertIn("depth is unusable", dialog.wait_for_rearrangement.call_args.args[0])

    def test_true_hidden_visible_and_tilted_stacks_reach_overlap_planning(self):
        for kind in ("hidden_stack", "visible_stack", "tilted_stack"):
            with self.subTest(kind=kind):
                result, normal, new_grasp, dialog, executor, _, _, _, _ = self.run_flow(kind)
                normal.assert_not_called()
                self.assertGreater(new_grasp.call_count, 0)
                # executor.find_slots.assert_called_once()  # 이전 별도 계획 경로 기대 보관
                executor.find_slots.assert_not_called()
                executor.store_overlap.assert_called_once()
                executor.execute.assert_not_called()  # 실제 동작 없이 수납 공간 없음으로 종료한다.
                dialog.wait_for_rearrangement.assert_not_called()
                self.assertFalse(result.complete)
                self.assertEqual("mock: 수납 공간 없음", result.reason)

    def test_confirmed_height_evidence_is_not_lost_when_upper_surface_fails(self):
        # 실제 기준면과 실측 면 치수로 높이 초과가 확인된 장면이다.
        # 표면 계산 실패는 일반 수납 허용으로 바뀌지 않고 상부 파지를 보류해야 한다.
        with patch("lab_tray_overlap.estimate_item_pose", side_effect=TrayUncertain("검증용 상부 표면 계산 실패")):
            result, normal, new_grasp, dialog, executor, _, _, _, _ = self.run_flow("hidden_stack")
        self.assertFalse(result.complete)
        normal.assert_not_called()
        new_grasp.assert_not_called()
        executor.execute.assert_not_called()
        dialog.wait_for_rearrangement.assert_called_once()
        self.assertIn("검증용 상부 표면 계산 실패", result.reason)

    def test_evidence_for_different_items_cannot_be_combined_into_five_frames(self):
        frames = []
        for frame in range(8):
            vision, _, found, depth = camera_scene("normal_multi")
            if frame < 3:
                depth[found[0]["mask"] > 0] = 462.  # 캔디통 상승 3프레임
            elif frame < 6:
                depth[found[1]["mask"] > 0] = 456.  # 이어폰 상승 3프레임
            frames.append((depth.copy(), [0.] * 6, found, float(frame)))
        self.assertFalse(detect_overlap(frames, vision._source.intr, vision._tracker.transform_points,
                                        None, np.array([0., 0.]), np.array([300., 300.])))

    def test_five_frames_for_the_same_item_confirm_overlap(self):
        frames = []
        for frame in range(8):
            vision, _, found, depth = camera_scene("normal_multi")
            if frame < 5:
                depth[found[0]["mask"] > 0] = 462.
            frames.append((depth.copy(), [0.] * 6, found, float(frame)))
        self.assertTrue(detect_overlap(frames, vision._source.intr, vision._tracker.transform_points,
                                       None, np.array([0., 0.]), np.array([300., 300.])))

    def test_depth_holes_are_free_but_measured_heights_and_outlines_remain_occupied(self):
        floor = {"corners_base_mm": [[0., 0., 0.], [100., 0., 0.], [100., 100., 0.], [0., 100., 0.]]}
        x, y = np.meshgrid(np.arange(0., 101., 2.), np.arange(0., 101., 2.))
        points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
        hole = ((points[:, 0] >= 60.) & (points[:, 0] <= 90.)
                & (points[:, 1] >= 60.) & (points[:, 1] <= 90.))
        points = points[~hole]
        tall = ((points[:, 0] >= 10.) & (points[:, 0] <= 34.)
                & (points[:, 1] >= 10.) & (points[:, 1] <= 34.))
        points[tall, 2] = 20.
        polygon = np.array([[40., 40.], [54., 40.], [54., 54.], [40., 54.]])
        observation = space.DrawerObservation(points, [polygon], len(points), 0, ["lip_balm"])
        original = space.build_occupancy(floor, observation, unknown_blocks=False)
        executor = TrayMotion(Mock(), Mock(), None, {2: floor}, (2,), Mock())
        added = executor.build_occupancy(floor, observation)
        np.testing.assert_array_equal(original.occupied, added.occupied)
        for xy, expected in (((75., 75.), False), ((20., 20.), True), ((46., 46.), True)):
            px = np.rint(original.grid.to_px(np.array([xy]))[0]).astype(int)
            self.assertEqual(expected, bool(added.occupied[px[1], px[0]]), xy)

    @staticmethod
    def logged_overlap_plan():
        """실제 명령 자세와 실측 캔디 치수로 재구성한다. 저장 RGB-D 추정 결과는 아니다."""
        import cv2
        pick = np.array([359.8026916151057, -1.232737535353755, 34.50416842451741])
        orientation = [150.31077143374844, 170.24215088539276, 101.9893751538305]
        rotation = Rotation.from_euler("ZYZ", orientation, degrees=True)
        axis = rotation.apply([0., 0., 1.])
        normal, closing = -axis, rotation.apply([1., 0., 0.])
        center_z = 127.57103427908902 - 80.
        depth = (pick[2] - center_z) / axis[2]
        center = pick - axis * depth
        # 이전 cap이 활성인 실제 로그의 반올림 전 깊이를 재현한다.
        top = center - (depth - (20. - 6.)) * normal
        long_axis = np.cross(normal, closing)
        corners = np.array([top + sx * 20. * closing + sy * 38. * long_axis
                            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        vertices = np.vstack((corners, corners - normal * 20.))
        footprint = cv2.convexHull(vertices[:, :2].astype(np.float32)).reshape(-1, 2)
        pose = ItemPose("candy_can", top, normal, closing, 40., 76., 20., vertices, footprint, 0., 40.)
        plan = make_grasp_plan(pose, [0., 180., 0.], 42., -10., item_grasp_depth,
                               source_xyz=center, table_z=0.)
        np.testing.assert_allclose(plan.pick, [*pick, *orientation], atol=1e-10)
        return plan, center

    def test_overlap_pick_position_moves_exactly_twenty_in_logged_tcp_axis_once(self):
        from lab_tray_original import overlap_execution_poses
        plan, _ = self.logged_overlap_plan()
        arrays = [a.copy() for a in (plan.object_in_tcp, plan.stored_vertices, plan.footprint)]
        pick, lift, aligned = overlap_execution_poses(plan)
        axis = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True).apply([0., 0., 1.])
        delta = np.subtract(pick[:3], plan.pick[:3])
        np.testing.assert_allclose(delta, axis * 20., atol=1e-12)
        self.assertAlmostEqual(20., float(np.linalg.norm(delta)), places=11)
        self.assertAlmostEqual(-20., float(delta @ -axis), places=11)
        np.testing.assert_allclose(pick[:3], [356.8579840916264, .4461603548456172, 14.793511421884333], atol=1e-10)
        np.testing.assert_allclose(pick[3:], plan.pick[3:], atol=1e-12)
        np.testing.assert_array_equal(pick[:2], lift[:2])
        np.testing.assert_array_equal(lift[:3], aligned[:3])
        self.assertEqual(plan.lift[2], lift[2])
        self.assertAlmostEqual(127.57103427908902, lift[2], places=10)
        np.testing.assert_allclose(np.cross(np.subtract(plan.approach[:3], pick[:3]), -axis), 0., atol=1e-11)
        self.assertEqual((pick, lift, aligned), overlap_execution_poses(plan))
        for old, current in zip(arrays, (plan.object_in_tcp, plan.stored_vertices, plan.footprint)):
            np.testing.assert_array_equal(old, current)

    def test_additional_five_from_fifteen_is_tcp_axis_only_and_does_not_accumulate(self):
        from lab_tray_original import overlap_execution_poses
        plan, _ = self.logged_overlap_plan()
        arrays = [a.copy() for a in (plan.object_in_tcp, plan.stored_vertices, plan.footprint)]
        # 직전 실물 보정 15 mm와 사용자 요청 후 20 mm를 메모리에서만 비교합니다.
        with patch("lab_tray_original.OVERLAP_PICK_POSITION_OFFSET_MM", 15.):
            before = overlap_execution_poses(plan)
        after = overlap_execution_poses(plan)
        axis = Rotation.from_euler("ZYZ", plan.pick[3:], degrees=True).apply([0., 0., 1.])
        delta = np.subtract(after[0][:3], before[0][:3])
        np.testing.assert_allclose(delta, axis * 5., atol=1e-12)
        self.assertAlmostEqual(5., float(np.linalg.norm(delta)), places=11)
        self.assertAlmostEqual(-5., float(delta @ -axis), places=11)
        self.assertNotAlmostEqual(-5., delta[2], places=4)
        self.assertEqual(before[0][3:], after[0][3:])
        self.assertEqual(before[1][2:], after[1][2:])
        self.assertEqual(before[2][2:], after[2][2:])
        self.assertEqual(after[0][:2], after[1][:2])
        self.assertEqual(after[1][:3], after[2][:3])
        self.assertEqual(after, overlap_execution_poses(plan))
        for old, current in zip(arrays, (plan.object_in_tcp, plan.stored_vertices, plan.footprint)):
            np.testing.assert_array_equal(old, current)

    def test_overlap_position_offset_does_not_lower_original_store_or_hover(self):
        from lab_tray_original import OverlapStoreAdapter
        plan, center = self.logged_overlap_plan()
        motion = object.__new__(LabMotion)
        motion.teaching = {"tray_corner_a": {"tcp": [300., -125., 0.]},
                           "tray_corner_b": {"tcp": [535., 125., 0.]},
                           "tray_pick_axis": {"tcp": [350., 0., 0., 0., 180., 0.]}}
        owner = SimpleNamespace(motion=motion, trace=None, in_hand=False, level=None)
        output = io.StringIO()
        with redirect_stdout(output), patch("lab_tray_original.overlap_execution_poses", return_value=(plan.pick, plan.lift, plan.aligned)):
            before_adapter = OverlapStoreAdapter(owner, plan, center)
            before = before_adapter.prepare_picks([before_adapter.item], -10.)[0][0]
        with redirect_stdout(output):
            after_adapter = OverlapStoreAdapter(owner, plan, center)
            after = after_adapter.prepare_picks([after_adapter.item], -10.)[0][0]
            repeated = after_adapter.prepare_picks([after_adapter.item], -10.)[0][0]
        self.assertEqual(after["pick"], repeated["pick"])
        for field in ("hold_offset", "angles", "opening", "above"):
            self.assertEqual(before[field], after[field], field)
        np.testing.assert_array_equal(before["item"].footprint, after["item"].footprint)
        self.assertAlmostEqual(6., after["hold_offset"], places=11)
        self.assertAlmostEqual(13.258681182292452, plan.depth_mm, places=10)
        # 실제 세션의 원본 식: 관측 서랍면 + nominal hold_offset + 기존 놓기 여유.
        release_z = 57.11051902782711 + after["hold_offset"] - 3.
        self.assertAlmostEqual(60.11051902782711, release_z, places=10)
        self.assertAlmostEqual(72.11051902782711, release_z + 12., places=10)
        self.assertIn("계산 깊이", output.getvalue())
        self.assertIn("물체 방향 위치 보정 +20 mm", output.getvalue())
        self.assertIn("최종 pick=", output.getvalue())
        self.assertIn("수납 hold_offset=6.000 mm 유지", output.getvalue())

    def test_clear_route_never_uses_overlap_position_offset(self):
        with patch("lab_tray_original.overlap_execution_poses", side_effect=AssertionError("일반 경로의 추가 파지 오프셋")):
            self.assert_original_route("normal_multi")


if __name__ == "__main__":
    unittest.main()
