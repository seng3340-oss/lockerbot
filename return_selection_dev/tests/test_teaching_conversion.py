"""티칭 단위·회전 규약과 잘못된 관절/상대 좌표의 거절을 오프라인에서 검증한다."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
import unittest

from _support import DEV_ROOT
from lockerbot_return_selection.doosan_driver import (
    doosan_posx, rotation_error_degrees, rotation_from_zyz,
)
from lockerbot_return_selection.teaching import TaughtPose, load_teaching
from lockerbot_return_selection.teaching_conversion import teaching_entry_from_dsr


class TeachingConversionTests(unittest.TestCase):
    def convert(self, pose, **changes):
        options = dict(space="task", mode="absolute", reference="base")
        options.update(changes)
        return teaching_entry_from_dsr(pose, **options)

    def test_millimetres_to_metres_and_unconfirmed_by_default(self):
        entry = self.convert([100, -200, 300, 0, 0, 0])
        self.assertEqual([.1, -.2, .3], entry["position"])
        self.assertEqual([0., 0., 0., 1.], entry["orientation"])
        self.assertFalse(entry["taught"])

    def test_known_zyz_axes_and_downward_tcp(self):
        for angles, quaternion in (([90, 0, 0], [0, 0, math.sqrt(.5), math.sqrt(.5)]),
                                   ([0, 180, 0], [0, 1, 0, 0])):
            entry = self.convert([0, 0, 0, *angles])
            for actual, expected in zip(entry["orientation"], quaternion):
                self.assertAlmostEqual(expected, actual)

    def test_legacy_pose_formula_round_trips_without_copying_coordinates_to_config(self):
        # 1차 자료의 작업 자세와 경계각을 수학 검증에만 사용한다. 장비 명령 없음.
        for pose in ([426.73, 252.72, 379.41, 30.09, 179.36, 28.13],
                     [426.73, 252.72, 379.41, 97.11, -180, 97.02],
                     [12, 34, 56, 21, 73, -122]):
            entry = self.convert(pose)
            converted = doosan_posx(TaughtPose("offline", "base", "tcp",
                                             tuple(entry["position"]), tuple(entry["orientation"])))
            for expected, actual in zip(pose[:3], converted[:3]):
                self.assertAlmostEqual(expected, actual)
            error = rotation_error_degrees(rotation_from_zyz(pose[3:]), rotation_from_zyz(converted[3:]))
            self.assertLess(error, 0.00001)

    def test_joint_relative_tool_and_user_input_are_rejected(self):
        for changes in ({"space": "joint"}, {"mode": "relative"},
                        {"reference": "tool"}, {"reference": "user"}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.convert([1, 2, 3, 4, 5, 6], **changes)

    def test_missing_nonfinite_boolean_or_text_input_is_rejected(self):
        for pose in ([1] * 5, [1] * 7, [True, 0, 0, 0, 0, 0],
                     [float("nan"), 0, 0, 0, 0, 0], [0, 0, 0, float("inf"), 0, 0],
                     ["1", 0, 0, 0, 0, 0]):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                self.convert(pose)

    def test_confirmation_is_explicit(self):
        self.assertTrue(self.convert([0] * 6, taught=True)["taught"])
        with self.assertRaises(ValueError):
            self.convert([0] * 6, taught=1)

    def test_converted_entry_is_accepted_by_current_teaching_loader(self):
        data = json.loads((DEV_ROOT / "robot_teaching.json").read_text())
        data["base_frame"], data["tcp_frame"] = "base", "grasp_tcp"
        data["drawers"]["drawer:main:level:1"]["handle"]["closed_approach"] = self.convert(
            [100, 200, 300, 0, 180, 0], taught=True,
        )
        with TemporaryDirectory(prefix="lockerbot-pose-conversion-") as directory:
            path = Path(directory) / "teaching.json"
            path.write_text(json.dumps(data))
            teaching = load_teaching(path)
            pose, = teaching.require(("handle_main_level_1_closed_approach",))
        self.assertEqual((.1, .2, .3), pose.position)
        self.assertEqual(19, len(teaching.missing()))

    def test_cli_outputs_valid_json_from_another_directory(self):
        command = [sys.executable, str(DEV_ROOT / "convert_taught_pose.py"),
                   "--pose", "100", "200", "300", "0", "180", "0",
                   "--space", "task", "--mode", "absolute", "--reference", "base"]
        result = subprocess.run(command, cwd="/tmp", capture_output=True, text=True, timeout=5)
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertFalse(json.loads(result.stdout)["taught"])
        result = subprocess.run(command[:-5] + ["joint", "--mode", "absolute", "--reference", "base"],
                                cwd="/tmp", capture_output=True, text=True, timeout=5)
        self.assertEqual(2, result.returncode)

    def test_import_has_no_ros_or_modbus_side_effects(self):
        code = ("import sys; import lockerbot_return_selection.teaching_conversion; "
                "assert 'rclpy' not in sys.modules; assert 'pymodbus' not in sys.modules")
        result = subprocess.run([sys.executable, "-c", code], cwd=DEV_ROOT,
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(0, result.returncode, result.stderr)
