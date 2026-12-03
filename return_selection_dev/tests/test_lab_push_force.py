"""External-force guard for the wall push: baseline/limits (pure) and the watched move (fake robot)."""

import itertools
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry as lab
import lab_push_force as pf

REST = [[0.5, -0.2, 9.0]] * 8


def monitor(limit=10.):
    m = pf.ForceMonitor(limit)
    m.calibrate(REST)
    return m


class ForceMonitorTests(unittest.TestCase):
    def test_readings_near_the_baseline_never_stop_the_push(self):
        m = monitor()
        for force in ([0.5, -0.2, 9.0], [1.5, 0.4, 9.8], [-1., 0.3, 8.4]):
            self.assertIsNone(m.update(force))
        self.assertFalse(m.touched)

    def test_a_sideways_force_change_over_the_limit_stops_after_two_readings(self):
        m = monitor()
        self.assertIsNone(m.update([12., -0.2, 9.0]))  # one noisy spike is not enough
        self.assertIn("외력 한계 초과", m.update([12.5, -0.2, 9.0]))

    def test_a_spike_followed_by_a_normal_reading_resets_the_count(self):
        m = monitor()
        self.assertIsNone(m.update([12., 0., 9.]))
        self.assertIsNone(m.update([1., 0., 9.]))
        self.assertIsNone(m.update([12., 0., 9.]))

    def test_pressing_down_has_a_lower_limit_than_pushing_sideways(self):
        m = monitor(10.)
        self.assertAlmostEqual(7., m.limit_z)
        # 8 N of extra vertical force is below the sideways limit but above the vertical one; the sign does not matter
        for z in (17.0, 1.0):
            m = monitor(10.)
            m.update([0.5, -0.2, z])
            self.assertIsNotNone(m.update([0.5, -0.2, z]), z)

    def test_the_baseline_is_subtracted_so_a_heavy_tool_does_not_trip_it(self):
        m = pf.ForceMonitor(10.)
        m.calibrate([[3., 4., 30.]] * 6)  # a large constant load
        self.assertIsNone(m.update([3., 4., 30.]))
        self.assertIsNone(m.update([3.5, 4.2, 30.4]))

    def test_contact_is_reported_once_the_sideways_change_reaches_a_couple_of_newtons(self):
        m = monitor()
        m.update([3.5, -0.2, 9.0])
        self.assertTrue(m.touched)
        self.assertAlmostEqual(3., m.peak_xy)

    def test_an_unstable_or_missing_rest_reading_cannot_be_used_as_a_baseline(self):
        m = pf.ForceMonitor(10.)
        with self.assertRaisesRegex(ValueError, "불안정"):
            m.calibrate([[0., 0., 0.], [5., 0., 0.], [0., 0., 0.], [0., 4., 0.]])
        with self.assertRaises(ValueError):
            m.calibrate([[float("nan"), 0., 0.]] * 4)
        with self.assertRaises(ValueError):
            m.calibrate([[0., 0., 0.]])
        with self.assertRaises(RuntimeError):
            pf.ForceMonitor(10.).update([0., 0., 0.])  # never calibrated

    def test_a_force_that_cannot_be_read_counts_as_a_stop_reason(self):
        self.assertIn("읽지 못했습니다", monitor().update([float("nan"), 0., 0.]))

    def test_nonsense_limits_are_refused(self):
        for bad in (0., -3., float("nan")):
            with self.assertRaises(ValueError):
                pf.ForceMonitor(bad)


class GuardedLineTests(unittest.TestCase):
    """The move is started asynchronously and force is read each cycle; an over-limit reading stops the robot."""

    def make(self, forces, states):
        motion = object.__new__(lab.LabMotion)
        robot = Mock()
        robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        robot.check_segments.return_value = True
        forces, states = iter(forces), itertools.chain(states, itertools.repeat(1))

        def request(key, **fields):
            if key == "tool_force":
                return SimpleNamespace(tool_force=next(forces) + [0., 0., 0.])
            if key == "state":
                return SimpleNamespace(robot_state=next(states))
            if key == "move":
                robot.tcp.return_value = (list(fields["pos"]), 0)  # the fake robot arrives at once
            return SimpleNamespace(success=True)
        robot.request.side_effect = request
        robot.client = {"tool_force": (Mock(), Mock())}
        motion.robot = robot
        modules = {"track_card_v2": SimpleNamespace(ACCELERATION=(70., 20.), ROTATION_SPEED=20.),
                   "track_card_v4": SimpleNamespace(MOVING=2, QUICK_STOP=1, verify_move_arrival=Mock())}
        return motion, robot, modules

    def keys(self, robot):
        return [c.args[0] for c in robot.request.call_args_list]

    def test_a_clean_move_is_started_async_watched_and_verified(self):
        motion, robot, modules = self.make([[0.5, -0.2, 9.0]] * 6, [2, 2, 1, 1, 1])
        with patch.dict(sys.modules, modules), patch.object(lab.time, "sleep"):
            motion.guarded_line([10., 0., 100., 0., 180., 0.], speed=8., monitor=monitor())
        move = next(c for c in robot.request.call_args_list if c.args[0] == "move")
        self.assertEqual(1, move.kwargs["sync_type"])  # returns at once so the force can be watched
        self.assertNotIn("move_stop", self.keys(robot))
        modules["track_card_v4"].verify_move_arrival.assert_called_once()

    def test_over_limit_force_stops_the_robot_and_raises(self):
        motion, robot, modules = self.make([[0.5, -0.2, 9.0], [14., -0.2, 9.0], [14., -0.2, 9.0]], [2, 2, 1, 1, 1, 1])
        with patch.dict(sys.modules, modules), patch.object(lab.time, "sleep"), self.assertRaises(pf.PushForceExceeded):
            motion.guarded_line([10., 0., 100., 0., 180., 0.], speed=8., monitor=monitor())
        self.assertIn("move_stop", self.keys(robot))
        modules["track_card_v4"].verify_move_arrival.assert_not_called()

    def test_a_force_service_failure_during_the_move_also_stops_the_robot(self):
        motion, robot, modules = self.make([[0.5, -0.2, 9.0]], [2, 2, 1, 1, 1, 1])
        # the second force read fails: the iterator ends -> StopIteration is turned into a RuntimeError by request()
        original = robot.request.side_effect

        def flaky(key, **fields):
            if key == "tool_force" and getattr(flaky, "seen", False):
                raise RuntimeError("tool_force 서비스 응답 시간 초과")
            if key == "tool_force":
                flaky.seen = True
            return original(key, **fields)
        robot.request.side_effect = flaky
        with patch.dict(sys.modules, modules), patch.object(lab.time, "sleep"), self.assertRaises(RuntimeError):
            motion.guarded_line([10., 0., 100., 0., 180., 0.], speed=8., monitor=monitor())
        self.assertIn("move_stop", self.keys(robot))

    def test_a_blocked_path_check_never_starts_the_move(self):
        motion, robot, modules = self.make([], [])
        robot.check_segments.return_value = False
        with patch.dict(sys.modules, modules), self.assertRaises(RuntimeError):
            motion.guarded_line([10., 0., 100., 0., 180., 0.], speed=8., monitor=monitor())
        self.assertNotIn("move", self.keys(robot))

    def test_a_state_flag_that_never_says_moving_does_not_end_the_watch_while_the_robot_is_still_coming(self):
        motion, robot, modules = self.make([[0.5, -0.2, 9.0]] * 200, [1] * 200)  # the flag stays "standby" the whole time
        positions = iter([100., 99., 98., 97., 96., 95., 94., 93., 92., 91., 90.])
        robot.request.side_effect = lambda key, **f: (
            SimpleNamespace(tool_force=[0.5, -0.2, 9.0, 0., 0., 0.]) if key == "tool_force"
            else SimpleNamespace(robot_state=1) if key == "state" else SimpleNamespace(success=True))
        robot.tcp.side_effect = lambda: ([0., 0., next(positions, 90.), 0., 180., 0.], 0)
        with patch.dict(sys.modules, modules), patch.object(lab.time, "sleep"):
            motion.guarded_line([0., 0., 90., 0., 180., 0.], speed=5., monitor=monitor())
        self.assertNotIn("move_stop", self.keys(robot))
        forces_read = self.keys(robot).count("tool_force")
        self.assertGreaterEqual(forces_read, 8)  # the force stayed watched until the tool really arrived
        modules["track_card_v4"].verify_move_arrival.assert_called_once()

    def test_a_robot_that_stopped_short_is_stopped_and_reported(self):
        from lab_push_force import MoveStoppedShort
        motion, robot, modules = self.make([[0.5, -0.2, 9.0]] * 500, [2, 2])
        robot.request.side_effect = lambda key, **f: (
            SimpleNamespace(tool_force=[0.5, -0.2, 9.0, 0., 0., 0.]) if key == "tool_force"
            else SimpleNamespace(robot_state=1) if key == "state" else SimpleNamespace(success=True))
        robot.tcp.return_value = ([0., 0., 95., 0., 180., 0.], 0)  # frozen 5 mm short of a 90 mm target
        modules["track_card_v4"].verify_move_arrival.side_effect = RuntimeError("도착 확인 실패")
        with patch.dict(sys.modules, modules), patch.object(lab.time, "sleep"), \
                patch.object(lab, "GUARDED_STALL_SECONDS", 0.05), self.assertRaises(MoveStoppedShort):
            motion.guarded_line([0., 0., 90., 0., 180., 0.], speed=5., monitor=monitor())
        self.assertIn("move_stop", self.keys(robot))


class ToolForceReadingTests(unittest.TestCase):
    def test_invalid_force_values_are_refused(self):
        motion = object.__new__(lab.LabMotion)
        motion.robot = Mock()
        motion.robot.client = {"tool_force": (Mock(), Mock())}
        motion.robot.request.return_value = SimpleNamespace(tool_force=[1., float("nan"), 3., 0., 0., 0.])
        with self.assertRaisesRegex(RuntimeError, "유효하지"):
            motion.tool_force()
        motion.robot.request.return_value = SimpleNamespace(tool_force=[1., 2., 3., 0., 0., 0.])
        self.assertEqual([1., 2., 3.], motion.tool_force())


if __name__ == "__main__":
    unittest.main()
