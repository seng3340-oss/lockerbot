"""Teaching the unknown-object bin corners by direct teaching (fake robot, no ROS)."""

import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_entry as lab

# the teaching function imports the Doosan service type; without ROS sourced a stub is enough
if "dsr_msgs2.srv" not in sys.modules:
    import types
    sys.modules.setdefault("dsr_msgs2", types.ModuleType("dsr_msgs2"))
    sys.modules["dsr_msgs2.srv"] = types.SimpleNamespace(GetRobotMode=object)
if "track_card_v5" not in sys.modules:   # the real module needs ROS; the tests replace HandoverRobot anyway
    import types
    sys.modules["track_card_v5"] = types.SimpleNamespace(HandoverRobot=None)

DOWN = [0., 180., 0.]                       # ZYZ: tool z straight down
TILTED = [0., 170., 0.]                     # 10 deg off vertical
SQUARE = [[400., -480., -88.], [400., -330., -88.], [550., -330., -87.], [550., -480., -88.]]


class FakeRobot:
    def __init__(self, poses, states):
        self.poses, self.states = list(poses), list(states)
        self.modes = []
        self.moves = []
        self.paths = []
        self.last = None
        self.mode = 1
        self.closed = False
        self.client = {"manual": (SimpleNamespace(srv_name="/dsr01/dsr_controller2/system/set_robot_mode"), None)}
        self.node = SimpleNamespace(create_client=lambda *a: SimpleNamespace(wait_for_service=lambda timeout_sec: True))

    def request(self, key, **fields):
        if key == "view_mode":
            return SimpleNamespace(robot_mode=self.mode)
        if key == "manual":
            self.mode = fields["robot_mode"]
            self.modes.append(self.mode)
            return SimpleNamespace(success=True)
        if key == "state":
            return SimpleNamespace(robot_state=self.states.pop(0) if self.states else 1)
        if key == "tcp_name":
            return SimpleNamespace(info="grip")
        if key == "joints":
            return SimpleNamespace(pos=[0., 10., 90., 0., 80., 0.])
        raise KeyError(key)

    def tcp(self):
        self.current_pose = self.poses.pop(0) if self.poses else self.last
        return self.current_pose, 2

    def require_standby(self):
        pass

    def check_path(self, start, destination, deadline):
        return self.check_segments(start, (destination,), deadline)

    def check_segments(self, start, destinations, deadline):
        if math.dist(self.current_pose[:3], start[:3]) > 2.0:
            raise RuntimeError("검사 출발점과 현재 TCP가 다릅니다.")
        self.paths.append((start, destinations))
        return getattr(self, "path_allowed", True)

    def move(self, destination, *, speed_mm_s):
        self.moves.append(list(destination))
        self.last = destination

    def close(self):
        self.closed = True


class UnknownBinTeachingTests(unittest.TestCase):
    def run_teach(self, robot, answers):
        keys = ["\n" if a == "" else a for a in answers]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bin.json"
            args = SimpleNamespace(unknown_bin_file=path, prefix="/dsr01/dsr_controller2")
            with patch.object(sys.modules["track_card_v5"], "HandoverRobot", return_value=robot), \
                    patch.object(lab, "_read_key", side_effect=keys), \
                    patch("sys.stdin", SimpleNamespace(isatty=lambda: True)):
                lab.teach_unknown_bin(args)
            return json.loads(path.read_text())

    def test_four_vertical_corners_are_saved_and_the_mode_restored(self):
        poses = [[*p, *DOWN] for p in SQUARE]
        robot = FakeRobot(poses, [1, 1, 1, 1])
        record = self.run_teach(robot, ["", "", "", ""])
        self.assertEqual(record["corners_base_mm"], SQUARE)
        self.assertEqual(record["geometry"]["size_mm"], [150.0, 150.0])
        self.assertEqual(record["warnings"], [])
        self.assertEqual(robot.modes, [0, 1])              # manual for teaching, autonomous again afterwards
        self.assertTrue(robot.closed)

    def test_a_tilted_gripper_or_a_held_button_is_not_recorded(self):
        poses = [[*SQUARE[0], *TILTED], [*SQUARE[0], *DOWN], *[[*p, *DOWN] for p in SQUARE[1:]]]
        # first Enter: button still held (state 4) -> nothing read; second: tilted -> rejected; then four good ones
        robot = FakeRobot(poses, [4, 1, 1, 1, 1, 1])
        record = self.run_teach(robot, ["", "", "", "", "", ""])
        self.assertEqual(record["corners_base_mm"], SQUARE)
        self.assertTrue(all(c["tilt_deg"] < 1 for c in record["corners"]))

    def test_r_removes_the_last_corner(self):
        wrong = [999., 999., -88.]
        poses = [[*SQUARE[0], *DOWN], [*wrong, *DOWN], *[[*p, *DOWN] for p in SQUARE[1:]]]
        record = self.run_teach(FakeRobot(poses, []), ["", "", "r", "", "", ""])
        self.assertEqual(record["corners_base_mm"], SQUARE)

    def test_q_cancels_without_saving_and_still_restores_the_mode(self):
        robot = FakeRobot([], [])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bin.json"
            with patch.object(sys.modules["track_card_v5"], "HandoverRobot", return_value=robot), \
                    patch.object(lab, "_read_key", side_effect=["q"]), \
                    patch("sys.stdin", SimpleNamespace(isatty=lambda: True)):
                with self.assertRaises(RuntimeError):
                    lab.teach_unknown_bin(SimpleNamespace(unknown_bin_file=path, prefix="/dsr01/dsr_controller2"))
            self.assertFalse(path.exists())
        self.assertEqual(robot.modes, [0, 1])

    def test_v_points_the_tool_straight_down_in_place_and_returns_to_teaching(self):
        tilted = [*SQUARE[0][:2], -60., 30., 165., 10.]     # 15 deg off vertical, somewhere above the plate
        poses = [tilted, tilted] + [[*p, *DOWN] for p in SQUARE]
        robot = FakeRobot(poses, [1, 1, 1, 1, 1, 1])
        record = self.run_teach(robot, ["v", "", "", "", ""])
        vertical, = robot.moves
        self.assertEqual(tilted[:3], vertical[:3])
        self.assertLess(lab.tool_tilt_deg(vertical), 1e-6)
        self.assertEqual(robot.modes, [0, 1, 0, 1])          # teach -> auto for the move -> teach -> restore
        self.assertEqual(robot.paths, [(tilted, (vertical,))])
        self.assertEqual(len(record["corners"]), 4)

    def test_v_rejected_path_keeps_teaching_without_moving(self):
        tilted = [*SQUARE[0][:2], -60., *TILTED]
        robot = FakeRobot([tilted, *[[*p, *DOWN] for p in SQUARE]], [])
        robot.path_allowed = False
        record = self.run_teach(robot, ["v", "", "", "", ""])
        self.assertEqual(robot.moves, [])
        self.assertEqual(robot.modes, [0, 1, 0, 1])
        self.assertEqual(record["corners_base_mm"], SQUARE)

    def test_a_refused_alignment_prints_the_reason_and_the_teaching_goes_on(self):
        class PathRejected(RuntimeError):
            pass

        tilted = [*SQUARE[0][:2], -60., 30., 165., 10.]
        poses = [tilted] + [[*p, *DOWN] for p in SQUARE]
        robot = FakeRobot(poses, [1] * 8)

        def refuse(start, destination, deadline):
            raise PathRejected("구간 1, 경로 3/9: J5 손목 특이점에 가까워 직선 이동을 보류했어.")

        robot.check_path = refuse
        record = self.run_teach(robot, ["v", "", "", "", ""])
        self.assertEqual(robot.moves, [])                      # nothing moved
        self.assertEqual(len(record["corners"]), 4)            # the command did not end
        self.assertEqual(robot.modes, [0, 1, 0, 1])            # back to direct teaching, restored at the end

    def test_standby_is_awaited_after_the_mode_change(self):
        robot = FakeRobot([], [4, 4, 1])
        with patch.object(lab.time, "sleep"):
            lab.wait_for_standby(robot)
        robot = FakeRobot([], [4] * 100)
        with patch.object(lab.time, "sleep"), patch.object(lab.time, "monotonic", side_effect=[0., 1., 6.]):
            with self.assertRaisesRegex(RuntimeError, "대기 상태"):
                lab.wait_for_standby(robot)

    def test_vertical_pose_keeps_the_heading(self):
        from scipy.spatial.transform import Rotation
        pose = [0., 0., 0., 40., 170., 0.]
        target = lab.vertical_pose(pose)
        before = Rotation.from_euler("ZYZ", pose[3:], degrees=True).as_matrix()[:, 0]
        after = Rotation.from_euler("ZYZ", target[3:], degrees=True).as_matrix()[:, 0]
        heading = lambda v: math.degrees(math.atan2(v[1], v[0]))
        self.assertAlmostEqual(heading(before), heading(after), places=6)
        self.assertLess(lab.tool_tilt_deg(target), 1e-6)

    def test_a_wrong_active_tcp_stops_before_any_mode_change(self):
        robot = FakeRobot([], [])
        robot.request_tcp = ""
        original = robot.request

        def request(key, **fields):
            return SimpleNamespace(info="") if key == "tcp_name" else original(key, **fields)

        robot.request = request
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(sys.modules["track_card_v5"], "HandoverRobot", return_value=robot), \
                    patch("sys.stdin", SimpleNamespace(isatty=lambda: True)):
                with self.assertRaisesRegex(RuntimeError, "grip"):
                    lab.teach_unknown_bin(SimpleNamespace(unknown_bin_file=Path(folder) / "b.json", prefix="/dsr01/dsr_controller2"))
        self.assertEqual(robot.modes, [])               # the mode was never touched, so nothing to restore
        self.assertTrue(robot.closed)

    def test_crossed_order_is_flagged(self):
        crossed = [SQUARE[0], SQUARE[2], SQUARE[1], SQUARE[3]]
        geometry = lab.unknown_bin_geometry(crossed)
        self.assertFalse(geometry["convex_in_order"])


if __name__ == "__main__":
    unittest.main()
