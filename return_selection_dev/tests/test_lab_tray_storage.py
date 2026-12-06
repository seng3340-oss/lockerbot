"""실제 기존 배치/점유 함수로 연결을 검증. 로봇·카메라만 모의 객체로 대체한다."""
from dataclasses import replace
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker"), str(Path(__file__).resolve().parent)]
import lab_drawer_space as space
from lab_entry import item_grasp_depth
from lab_tray_grasp import make_grasp_plan
from lab_tray_motion import TrayMotion
from lab_tray_overlap import estimate_item_pose
from lab_tray_types import SurfaceSample, TrayUncertain
from test_lab_tray_overlap import surface


def plan(item):
    return make_grasp_plan(estimate_item_pose(item), [0., 180., 0.], 42., -10., item_grasp_depth)


def adapter(width=120, height=100, *, wall_push=False):
    floor = {"corners_base_mm": [[0, 0, 0], [width, 0, 0], [width, height, 0], [0, height, 0]],
             "observe_joints": [0.] * 6}
    x, y = np.meshgrid(np.arange(0, width + 1, 2), np.arange(0, height + 1, 2))
    points = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    observation = space.DrawerObservation(points, [], len(points), 0, [])
    motion = Mock(place_gap_mm=-3., wall_push=wall_push)
    motion.teaching = {"tray_corner_a": {"tcp": [0., 0., 0.]},
                       "tray_corner_b": {"tcp": [300., 300., 0.]}}
    motion.pose_reachable.return_value = True
    vision = Mock()
    vision.observe_drawer.return_value = observation
    executor = TrayMotion(motion, vision, None, {2: floor}, (2,), Mock())
    return executor, observation


def tall_candy():
    x, y = np.meshgrid(np.linspace(-10, 10, 31), np.linspace(-20, 20, 41))
    points = np.column_stack((150 + x.ravel(), 150 + y.ravel(), np.full(x.size, 100.)))
    return SurfaceSample("candy_can", np.array([150., 150., 100.]), points,
                         np.array([150., 150., 500.]), np.empty((0, 3)), hits=8)


class RealPlannerIntegrationTests(unittest.TestCase):
    def test_one_available_place_stays_available_when_replanned(self):
        for wall_push in (False, True):
            with self.subTest(wall_push=wall_push), patch("lab_tray_motion.time.sleep"):
                executor, observation = adapter(wall_push=wall_push)
                selected = plan(surface("ear_phone_case", (150., 150., 44.)))
                original_points = observation.points.copy()
                reservation = executor.find_slot(selected)
                self.assertIsNotNone(reservation)
                self.assertIs(reservation.observation, observation)
                for _ in range(3):
                    updated = executor.refresh_slot(selected, reservation)
                    self.assertEqual(reservation.placement.xy, updated.placement.xy)
                    self.assertEqual(0, int(updated.occupancy.occupied.sum()))
                    self.assertFalse(updated.occupancy.objects)
                np.testing.assert_array_equal(observation.points, original_points)
                self.assertFalse(observation.item_polygons)

    def test_original_multi_item_planner_skips_large_unstorable_candidate(self):
        executor, _ = adapter(88, 100)
        ear = plan(surface("ear_phone_case", (80., 150., 50.)))
        lip = plan(surface("lip_balm", (230., 150., 40.)))
        with patch("lab_tray_motion.time.sleep"):
            choice = executor.find_slots([ear, lip])
        self.assertIsNotNone(choice)
        selected, reservation = choice
        self.assertEqual("lip_balm", selected.label)
        self.assertIn("ear_phone_case", executor.rejected)
        self.assertEqual(0, int(reservation.occupancy.occupied.sum()))

    def test_original_height_range_is_checked_on_refresh_and_before_robot_calls(self):
        executor, _ = adapter(250, 160)
        initial = plan(surface("candy_can", (150., 150., 44.)))
        tall = plan(tall_candy())
        # 기존 prepare_picks가 허용하는 바닥 위 130 mm를 넘는 새 대표점.
        tall = replace(tall, pick=(*tall.pick[:2], tall.pick[2] + 40., *tall.pick[3:]))
        self.assertEqual(20., np.ptp(initial.stored_vertices[:, 2]))
        # 이전 관측면 선택 기대 보관: 세운 면을 골라 두께 76 mm로 바꾸던 모델.
        # self.assertEqual(76., np.ptp(tall.stored_vertices[:, 2]))
        self.assertEqual(20., np.ptp(tall.stored_vertices[:, 2]))  # 현재 눕힘 모델 두께 고정
        with patch("lab_tray_motion.time.sleep"):
            reservation = executor.find_slot(initial)
        with patch("lab_tray_motion.space.plan_items", wraps=space.plan_items) as planning:
            with self.assertRaisesRegex(TrayUncertain, "높이"):
                executor.refresh_slot(tall, reservation)
            planning.assert_not_called()
        executor.motion.robot.reset_mock()
        with self.assertRaises(TrayUncertain):
            executor.execute(tall, reservation, None, None, 0., None)
        executor.motion.robot.request.assert_not_called()
        executor.motion.grip_item.assert_not_called()

    def test_invalid_height_candidate_does_not_block_valid_other(self):
        executor, _ = adapter(250, 160)
        tall, lip = plan(tall_candy()), plan(surface("lip_balm", (230., 150., 40.)))
        tall = replace(tall, pick=(*tall.pick[:2], tall.pick[2] + 40., *tall.pick[3:]))
        with patch("lab_tray_motion.time.sleep"):
            selected, _ = executor.find_slots([tall, lip])
        self.assertEqual("lip_balm", selected.label)
        self.assertIn("candy_can", executor.rejected)

    # 이전 별도 서랍 높이 예산 기대(비교/복구용). 기존 출근 기준으로 바꾸며 실행하지 않는다.
    # def test_height_uses_existing_drawer_budget_and_keeps_contact_descent(self):
    #     executor, _ = adapter()
    #     selected = plan(surface("lip_balm", (150., 150., 35.)))
    #     config = json.loads((ROOT / "return_selection_dev/drawer_storage_config.json").read_text())
    #     maximum = (config["drawers"]["2"]["interior_height_mm"] - config["release_gap_mm"]
    #                - config["drawers"]["2"]["position_uncertainty_mm"])
    #     vertices = selected.stored_vertices.copy()
    #     vertices[4:, 2] = vertices[:4, 2] - maximum
    #     executor.validate_plan(replace(selected, stored_vertices=vertices), 2)
    #     vertices[4:, 2] -= .01
    #     with self.assertRaises(TrayUncertain):
    #         executor.validate_plan(replace(selected, stored_vertices=vertices), 2)
    #     self.assertEqual(-3., executor.motion.place_gap_mm)

    def test_no_external_height_budget_is_loaded_and_contact_descent_is_unchanged(self):
        executor, _ = adapter()
        selected = plan(surface("lip_balm", (150., 150., 35.)))
        with patch("lab_tray_motion.json.loads", side_effect=AssertionError("extra config read")):
            executor.validate_plan(selected, 2)
            executor.validate_plan(plan(tall_candy()), 2)
        self.assertEqual(-3., executor.motion.place_gap_mm)


if __name__ == "__main__":
    unittest.main()
