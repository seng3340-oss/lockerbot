"""1층 중앙 밀기·힘 유지·정지 실패 차단. 합성 영상과 모의 서비스만 사용한다."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "scripts/card_tracker")]
import lab_drawer_space as space
import lab_return_press as press
from lab_entry_vision import ItemDetection
from lab_push_monitor import PushForceMonitor, PushMotionGuard, PushStopped, PushStopFailed, PushUnavailable
from test_lab_drawer_space import box, floor_points, record


class Clock:
    def __init__(self):
        self.value = 0.

    def __call__(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


def force_response(x=0., y=0., z=0.):
    return SimpleNamespace(tool_force=[x, y, z, 0., 0., 0.])


class ForceMonitorTests(unittest.TestCase):
    def test_existing_median_baseline_and_fixed_vertical_limit_are_reused(self):
        read = Mock(side_effect=[force_response()] * 7 + [force_response(2.5)] + [force_response(z=8.)] * 2)
        monitor = PushForceMonitor(read, horizontal_n=20., sleep=lambda _: None)
        np.testing.assert_array_equal(monitor.establish_baseline(), [0., 0., 0.])
        self.assertEqual(8, read.call_count)
        self.assertEqual(7., monitor.vertical_n)
        self.assertFalse(monitor.sample())
        self.assertTrue(monitor.sample())

    def test_missing_or_unstable_baseline_blocks_before_motion(self):
        for samples in ([force_response(), RuntimeError("연결 실패")],
                        [force_response()] * 7 + [force_response(z=4.)]):
            monitor = PushForceMonitor(Mock(side_effect=samples), sleep=lambda _: None)
            with self.assertRaises(PushUnavailable):
                monitor.establish_baseline()
            self.assertIsNone(monitor.baseline)

    def test_a_normal_sample_resets_over_limit_count(self):
        samples = [force_response()] * 8 + [force_response(11.), force_response(), force_response(11.), force_response(11.)]
        monitor = PushForceMonitor(Mock(side_effect=samples), sleep=lambda _: None)
        monitor.establish_baseline()
        self.assertEqual([False, False, False, True], [monitor.sample() for _ in range(4)])


class GuardTests(unittest.TestCase):
    def setUp(self):
        modules = {"track_card_v2": SimpleNamespace(ACCELERATION=(70., 20.), ROTATION_SPEED=20.),
                   "track_card_v4": SimpleNamespace(QUICK_STOP=1, STANDBY_WAIT_SECONDS=3.)}
        patcher = patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)

    def make(self, forces, *, stop_fails=False):
        clock, robot = Clock(), Mock()
        state = {"stopped": False, "target": None}
        readings = iter(forces)
        calls = []

        def request(key, **kwargs):
            calls.append((key, kwargs))
            if key == "move":
                state["target"] = kwargs["pos"]
                return SimpleNamespace(success=True)
            if key == "departure_force":
                value = next(readings)
                if isinstance(value, Exception):
                    raise value
                return value
            if key == "move_stop":
                if stop_fails:
                    raise RuntimeError("정지 응답 실패")
                state["stopped"] = True
                return SimpleNamespace(success=True)
            if key == "state":
                return SimpleNamespace(robot_state=1 if state["stopped"] else 2)
            raise AssertionError(key)

        robot.request.side_effect = request
        robot.tcp.return_value = ([0., 0., 40., 0., 180., 0.], 0)
        robot.check_segments.return_value = True
        monitor = PushForceMonitor(lambda: robot.request("departure_force"), sleep=clock.sleep)
        monitor.baseline = np.zeros(3)
        monitor.existing.calibrate([[0., 0., 0.]] * 8)
        motion = SimpleNamespace(robot=robot)
        guard = PushMotionGuard(motion, monitor, clock=clock, sleep=clock.sleep)
        return guard, calls

    def test_two_excess_readings_stop_a_move_that_was_started_async(self):
        guard, calls = self.make([force_response(11.), force_response(11.)])
        with self.assertRaises(PushStopped):
            guard.line([15., 0., 40., 0., 180., 0.])
        self.assertEqual(1, calls[0][1]["sync_type"])
        self.assertEqual(2, sum(key == "departure_force" for key, _ in calls))
        self.assertEqual(["move_stop", "state"], [key for key, _ in calls[-2:]])

    def test_force_read_failure_also_stops_during_the_move(self):
        guard, calls = self.make([RuntimeError("외력 조회 실패")])
        with self.assertRaises(PushStopped):
            guard.line([15., 0., 40., 0., 180., 0.])
        self.assertIn("move_stop", [key for key, _ in calls])

    def test_stop_failure_sends_no_further_requests(self):
        guard, calls = self.make([force_response(11.), force_response(11.)], stop_fails=True)
        with self.assertRaises(PushStopFailed):
            guard.line([15., 0., 40., 0., 180., 0.])
        self.assertEqual("move_stop", calls[-1][0])

    def test_height_limit_stops_even_without_excess_force(self):
        guard, calls = self.make([force_response(z=3.)])
        guard.robot.tcp.return_value = ([0., 0., 37.9, 0., 180., 0.], 0)
        with self.assertRaises(PushStopped):
            guard.line([15., 0., 40., 0., 180., 0.], force_z=True, min_z=38.)
        self.assertIn("move_stop", [key for key, _ in calls])

class CenterPlanTests(unittest.TestCase):
    def test_restore_can_use_a_6mm_final_stroke_and_rejects_obstacles_on_the_whole_path(self):
        polygon = box(14., 20.) + [100., 75.]
        item = ItemDetection("lip_balm", (100., 75., 40.), 14., 0., tuple(map(tuple, box(14., 20.))))
        observation = space.DrawerObservation(floor_points(), [polygon], item_labels=["lip_balm"])
        occupancy = space.build_occupancy(record(), observation)
        plan = press.plan_press_to(occupancy, item, (94., 75.))
        self.assertIsNotNone(plan)
        self.assertEqual(6., plan.distance_mm)
        occupancy.add_item(box(14., 20.) + [70., 75.], "car_key")
        self.assertIsNone(press.plan_press_to(occupancy, item, (45., 75.)))

    def test_wall_objects_can_move_in_both_x_and_y_toward_center(self):
        for center, dimensions, axis in (((20., 75.), (40., 30.), 0), ((100., 30.), (40., 60.), 1)):
            polygon = box(*dimensions) + center
            observation = space.DrawerObservation(floor_points(), [polygon], item_labels=["car_key"])
            occupancy = space.build_occupancy(record(), observation)
            item = ItemDetection("car_key", (*center, 40.), 20., 0., tuple(map(tuple, box(*dimensions))))
            plan = press.plan_center_press(occupancy, item)
            self.assertIsNotNone(plan)
            self.assertGreater(plan.end[axis], plan.start[axis])
            self.assertLessEqual(plan.distance_mm, 60.)

    def test_unknown_depth_never_creates_a_press_plan(self):
        occupancy = SimpleNamespace(trusted=False)
        self.assertIsNone(press.plan_center_press(occupancy, SimpleNamespace(footprint=((0, 0),))))


class PressControlTests(unittest.TestCase):
    def make(self, z=40.):
        clock, activity = Clock(), Mock()
        motion = activity.motion
        motion.soft_grip = False
        motion.pose_reachable.return_value = True
        motion.robot.tcp.return_value = ([30., 75., z, 0., 180., 0.], 0)
        motion.robot.request.return_value = SimpleNamespace(robot_state=1, success=True)
        guard = activity.guard
        guard.monitor.max_vertical, guard.monitor.max_horizontal = 3., 0.
        guard.monitor.last_delta = np.asarray([0., 0., 3.])
        guard.monitor.sample.return_value = False
        pusher = press.CenterPressPusher(motion, clock=clock, sleep=clock.sleep)
        pusher.prepare_services = Mock()
        plan = press.CenterPressPlan((30., 75.), (70., 75.), 40., box(20., 30.))
        item = ItemDetection("car_key", (30., 75., 40.), 20., 0., tuple(map(tuple, box(20., 30.))))
        return pusher, activity, guard, plan, item

    def run_push(self, fixture):
        pusher, activity, guard, plan, item = fixture
        with patch.object(press, "plan_center_press", return_value=plan), patch.object(PushMotionGuard, "connect", return_value=guard):
            return pusher.push(record(), item, Mock(), [0., 180., 0.])

    def test_3n_force_control_is_released_before_lifting(self):
        fixture = self.make()
        self.assertTrue(self.run_push(fixture))
        _, activity, guard, _, _ = fixture
        target = next(c for c in activity.motion.robot.request.call_args_list if c.args[0] == "press_target")
        self.assertEqual([0., 0., -3., 0., 0., 0.], target.kwargs["fd"])
        self.assertEqual([0, 0, 1, 0, 0, 0], target.kwargs["dir"])
        self.assertEqual(0, target.kwargs["ref"])
        names = [c[0] for c in activity.mock_calls]
        lift = names.index("motion.line")
        releases = [i for i, c in enumerate(activity.mock_calls) if c[0] == "motion.robot.request"
                    and c.args[0] in ("press_release", "press_release_compliance")]
        self.assertEqual(2, len(releases))
        self.assertTrue(all(i < lift for i in releases))
        strokes = [c for c in guard.line.call_args_list if c.kwargs.get("force_z")]
        self.assertEqual(3, len(strokes))
        self.assertTrue(all(c.kwargs["min_z"] == 38. for c in strokes))

    def test_2mm_limit_stops_then_releases_before_lift(self):
        fixture = self.make(z=37.9)
        self.assertFalse(self.run_push(fixture))
        fixture[2].stop_and_confirm.assert_called_once()
        self.assertFalse(any(c.kwargs.get("force_z") for c in fixture[2].line.call_args_list))

    def test_stop_failure_never_lifts_or_retries(self):
        fixture = self.make()
        fixture[2].line.side_effect = PushStopFailed("정지 실패")
        with self.assertRaises(PushStopFailed):
            self.run_push(fixture)
        fixture[1].motion.line.assert_not_called()

    def test_force_release_failure_never_lifts(self):
        fixture = self.make()
        def request(key, **kwargs):
            if key == "press_release":
                raise RuntimeError("힘 해제 실패")
            return SimpleNamespace(robot_state=1, success=True)
        fixture[1].motion.robot.request.side_effect = request
        with self.assertRaises(PushStopFailed):
            self.run_push(fixture)
        fixture[1].motion.line.assert_not_called()

    def test_second_drawer_is_blocked_before_gripper_commands(self):
        pusher, activity, _, _, item = self.make()
        with self.assertRaises(PushUnavailable):
            pusher.push(record(level=2), item, Mock(), [0., 180., 0.])
        activity.motion.robot.gripper.assert_not_called()


if __name__ == "__main__":
    unittest.main()
