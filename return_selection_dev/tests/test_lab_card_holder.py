"""Card insertion from the taught card-holder poses: file checks and the motion order (no robot)."""

from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_card_holder as holder_module
import lab_entry as lab

TAUGHT = Path(__file__).resolve().parents[1] / "config/card_holder_poses.yaml"


class CardHolderFileTests(unittest.TestCase):
    def test_the_taught_file_loads_for_all_four_team_members(self):
        holder = holder_module.load_card_holder(TAUGHT)
        self.assertEqual({"jihwan", "hojin", "soeun", "seungmuk"}, set(holder.slots))
        slot = holder.slot("jihwan")
        self.assertEqual("유지환", slot.name)
        self.assertEqual("closed", slot.place.gripper_state)
        self.assertEqual([-14.581, -420.311, 188.986, 63.427, 179.976, -118.219], list(slot.place.posx))
        self.assertEqual([-92.765, 8.233, 72.613, 0.106, 99.179, 85.529], list(slot.pre_place.posj))
        self.assertEqual(6, len(holder.view.posj))

    def test_every_taught_pair_is_a_straight_vertical_insertion_and_the_numbers_are_kept_verbatim(self):
        holder = holder_module.load_card_holder(TAUGHT)
        raw = yaml.safe_load(TAUGHT.read_text(encoding="utf-8"))["poses"]
        for user, slot in holder.slots.items():
            self.assertGreater(slot.pre_place.posx[2] - slot.place.posx[2], 30.)
            self.assertEqual(raw["card_place"][slot.name]["posx"], list(slot.place.posx))
            self.assertEqual(raw["card_pick"][slot.name]["posj"], list(slot.pick.posj))

    def test_a_user_without_taught_poses_is_refused(self):
        with self.assertRaisesRegex(holder_module.CardHolderError, "교시 파일에 없습니다"):
            holder_module.load_card_holder(TAUGHT).slot("nobody")

    def tampered(self, edit):
        data = yaml.safe_load(TAUGHT.read_text(encoding="utf-8"))
        edit(data)
        folder = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, folder)
        path = Path(folder) / "poses.yaml"
        path.write_text(yaml.safe_dump(data, allow_unicode=True))
        return path

    def test_broken_files_are_refused_before_anything_moves(self):
        cases = {
            "not user taught": lambda d: d.update(source="model"),
            "pre-place not above place": lambda d: d["poses"]["card_pre_place"]["유지환"]["posx"].__setitem__(2, 190.),
            "pre-place off to the side": lambda d: d["poses"]["card_pre_place"]["유지환"]["posx"].__setitem__(0, 40.),
            "nan": lambda d: d["poses"]["card_place"]["유지환"]["posj"].__setitem__(0, float("nan")),
            "joint out of range": lambda d: d["poses"]["card_place"]["유지환"]["posj"].__setitem__(2, 200.),
            "short pose": lambda d: d["poses"]["card_place"]["유지환"].__setitem__("posx", [1, 2, 3]),
        }
        for label, edit in cases.items():
            with self.subTest(label), self.assertRaises(holder_module.CardHolderError):
                holder_module.load_card_holder(self.tampered(edit))
        with self.assertRaises(holder_module.CardHolderError):
            holder_module.load_card_holder("/nonexistent/poses.yaml")

    def test_a_member_missing_a_pose_is_simply_not_available(self):
        path = self.tampered(lambda d: d["poses"]["card_place"].pop("소호진"))
        holder = holder_module.load_card_holder(path)
        self.assertNotIn("hojin", holder.slots)
        self.assertIn("jihwan", holder.slots)


class InsertCardTests(unittest.TestCase):
    def setUp(self):
        self.activity = Mock()
        motion = object.__new__(lab.LabMotion)
        motion.joint, motion.line, motion.robot = self.activity.joint, self.activity.line, self.activity.robot
        motion.card_holder = holder_module.load_card_holder(TAUGHT)
        motion.card_user = "soeun"
        motion.card_clear_mm = lab.CARD_APPROACH_CLEARANCE_MM
        self.activity.robot.tcp.return_value = ([0., 0., 400., 0., 180., 0.], 0)
        self.motion = motion

    def test_cards_are_inserted_straight_down_released_a_little_and_withdrawn_straight_up(self):
        slot = self.motion.card_holder.slot("soeun")
        pre = list(slot.pre_place.posx)
        raised = [*pre[:2], pre[2] + lab.CARD_APPROACH_CLEARANCE_MM, *pre[3:]]
        with patch.object(lab.time, "sleep"):
            self.motion.insert_card(slot)
        self.assertEqual([
            call.robot.tcp(),
            call.robot.move_camera_view([0., 0., 400., 0., 180., 0.], raised),
            call.line(pre, speed=lab.CARD_APPROACH_SPEED_MM_S),
            call.line(list(slot.place.posx), speed=lab.CARD_INSERT_SPEED_MM_S),
            call.robot.gripper(str(lab.CARD_RELEASE_OPENING)),
            call.line(pre, speed=lab.CARD_RETREAT_SPEED_MM_S),
            call.line(raised, speed=lab.CARD_APPROACH_SPEED_MM_S),
            call.robot.gripper(str(lab.RG2_IDLE_OPENING)),
        ], self.activity.mock_calls)
        self.assertLess(lab.CARD_RELEASE_OPENING, 1100)  # never a full open next to the neighbouring holders
        self.assertLess(lab.CARD_INSERT_SPEED_MM_S, lab.CARD_RETREAT_SPEED_MM_S)

    def test_the_approach_goes_through_a_point_directly_5cm_above_the_taught_pre_place_pose(self):
        slot = self.motion.card_holder.slot("soeun")
        with patch.object(lab.time, "sleep"):
            self.motion.insert_card(slot)
        raised = self.activity.robot.move_camera_view.call_args.args[1]
        self.assertEqual(list(slot.pre_place.posx[:2]), raised[:2])
        self.assertEqual(list(slot.pre_place.posx[3:]), raised[3:])
        self.assertAlmostEqual(50., raised[2] - slot.pre_place.posx[2])

    def test_the_holder_view_is_only_visited_when_asked(self):
        slot = self.motion.card_holder.slot("soeun")
        self.motion.visit_card_holder_view = True
        with patch.object(lab.time, "sleep"):
            self.motion.insert_card(slot)
        self.assertEqual(call.joint("카드 꽂이 관측 자세", list(self.motion.card_holder.view.posj)), self.activity.mock_calls[-1])

    def make_badge_motion(self, holder):
        motion = object.__new__(lab.LabMotion)
        motion.teaching = {}  # no card_drop_* teaching at all
        motion.robot, motion.card_holder, motion.card_user = self.activity.robot, holder, "jihwan"
        motion.card_reach_mm = 0.
        motion.choose_card_route = Mock(return_value=([0.] * 6, [1.] * 6, [2.] * 6))
        motion.enter_card = Mock()
        motion.insert_card = Mock()
        motion.taught, motion.line = Mock(), Mock()
        return motion

    def test_store_badge_inserts_into_the_holder_without_any_card_drop_teaching(self):
        motion = self.make_badge_motion(holder_module.load_card_holder(TAUGHT))
        tracker = Mock()
        tracker.check_segments.return_value = True
        tracker_module = SimpleNamespace(make_approach_plan=Mock(return_value=object()), GRIPPER_SETTLE_SECONDS=2.)
        with patch.dict(sys.modules, {"track_card_v5": tracker_module}), patch.object(lab.time, "sleep"):
            motion.store_badge(tracker, [0.] * 6, object(), -10.)
        motion.insert_card.assert_called_once_with(motion.card_holder.slot("jihwan"))
        motion.taught.assert_not_called()  # the old "drop on the cabinet top" is not used
        motion.line.assert_not_called()

    def test_without_a_holder_the_old_top_drop_still_needs_its_teaching(self):
        motion = self.make_badge_motion(None)
        tracker_module = SimpleNamespace(make_approach_plan=Mock(), GRIPPER_SETTLE_SECONDS=2.)
        with patch.dict(sys.modules, {"track_card_v5": tracker_module}), self.assertRaisesRegex(RuntimeError, "card_drop_above"):
            motion.store_badge(Mock(), [0.] * 6, object(), -10.)


if __name__ == "__main__":
    unittest.main()


class CardViaTrayTests(unittest.TestCase):
    def motion(self, teaching):
        motion = object.__new__(lab.LabMotion)
        motion.teaching, motion.robot = teaching, Mock()
        motion.robot.tcp.return_value = ([600., 50., 250., 0., 90., 0.], 2)
        return motion

    def test_goes_over_the_tray_high_with_the_holder_orientation(self):
        motion = self.motion({"tray_scan": {"tcp": [325., 0., 420., 10., 170., 20.]}})
        nxt = [-14., -420., 228., 63., 179., 30.]
        motion.card_via_tray(nxt)
        start, via = motion.robot.move_camera_view.call_args.args
        self.assertEqual(via[:3], [325., 0., 420.])
        self.assertEqual(via[3:], nxt[3:])

    def test_without_tray_scan_it_goes_straight(self):
        motion = self.motion({})
        motion.card_via_tray([0.] * 6)
        motion.robot.move_camera_view.assert_not_called()

    def test_store_badge_visits_the_tray_before_inserting(self):
        motion = self.motion({})
        motion.card_holder, motion.card_user = holder_module.load_card_holder(TAUGHT), "jihwan"
        order = Mock()
        motion.grab_card = order.grab
        motion.card_via_tray = order.via
        motion.insert_card = order.insert
        motion.store_badge(Mock(), [0.] * 6, object(), 0.)
        self.assertEqual([c[0] for c in order.mock_calls], ["grab", "via", "insert"])
