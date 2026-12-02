"""외출/퇴근의 모의 호출 순서·영속 기록·외력 실패 차단. 카메라/ROS/장비를 열지 않는다."""

from datetime import datetime, timedelta, timezone
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "return_selection_dev"),
                str(ROOT / "ws_cobot2/src/lockerbot_storage")]
import lab_departure as dep
import lab_entry as lab
from lockerbot_storage import Storage, OwnershipError, StorageError
from lockerbot_return_selection.selection import AuthenticatedSession


class DepartureTests(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.db = Storage(Path(self.tmp.name) / "lab.sqlite3")
        self.db.initialize()
        self.db.register_user("jihwan", "유지환")
        self.db.register_user("soeun", "이소은")
        self.stamp = datetime.now(timezone.utc) - timedelta(minutes=1)
        self.session = AuthenticatedSession("auth", "jihwan", dep.now() + timedelta(minutes=10), True)
        self.activity = Mock()
        self.hardware = self.activity.hardware
        self.dialog = self.activity.dialog
        self.dialog.ask_return_items.return_value = []
        self.card = self.activity.card
        def return_items(items, kept, floor, on_result, checkpoint):
            for item in items:
                try:
                    self.hardware.return_item(item, floor)
                except dep.ItemMotionError as error:
                    on_result(item, error)
                    raise
                on_result(item, None)
        self.hardware.return_items.side_effect = return_items

    def item(self, name="car_key", kind="BELONGING", owner="jihwan", location="drawer:1"):
        self.db.register_item(name, owner, name, kind, status="STORED", location=location, observed_at=self.stamp)

    def run_task(self, intent="GO_OUT", **kw):
        return dep.run_departure(self.db, self.session, intent, self.dialog, self.hardware,
                                  floors={1: {}, 2: {}}, card_handler=self.card, **kw)

    def test_outing_without_items_never_opens_drawers_or_handles_cards(self):
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.run_task()
        self.hardware.motion.drawer.assert_not_called()
        self.card.deliver.assert_not_called()
        self.assertEqual("GO_OUT", self.db.attendance_history("jihwan")[0]["event_type"])
        self.assertEqual("STORED", self.db.list_items("jihwan")[0]["status"])

    def test_checkout_returns_selected_items_closes_drawer_then_delivers_card(self):
        self.item()
        self.item("lip_balm")
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.dialog.ask_return_items.return_value = ["car_key"]
        self.run_task("CHECK_OUT")
        calls = self.activity.mock_calls
        close_index = next(i for i, c in enumerate(calls) if c == unittest.mock.call.hardware.motion.drawer(1, False))
        deliver_index = next(i for i, c in enumerate(calls) if c[0] == "card.deliver")
        self.assertLess(close_index, deliver_index)
        self.assertTrue(any(c[0] == "hardware.operator" and "서랍 닫기 이동" in c.args[0] for c in calls[close_index:deliver_index]))
        items = {r["item_id"]: r for r in self.db.list_items("jihwan")}
        self.assertEqual("ON_TRAY", items["car_key"]["status"])
        self.assertEqual("STORED", items["lip_balm"]["status"])
        self.assertEqual("WITH_USER", items["jihwan_card"]["status"])
        self.assertEqual("HANDOVER", self.db.item_history("jihwan_card")[0]["action"])

    def test_checkout_without_belongings_only_delivers_card(self):
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.run_task("CHECK_OUT")
        self.hardware.motion.drawer.assert_not_called()
        self.card.deliver.assert_called_once()

    def test_all_selected_belongings_in_two_drawers_precede_card(self):
        self.item()
        self.item("lip_balm", location="drawer:2")
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.dialog.ask_return_items.return_value = ["car_key", "lip_balm"]
        self.run_task("CHECK_OUT")
        rows = {row["item_id"]: row for row in self.db.list_items("jihwan")}
        self.assertEqual(["ON_TRAY", "ON_TRAY"], [rows[key]["status"] for key in ("car_key", "lip_balm")])
        names = [call[0] for call in self.activity.mock_calls]
        delivery = names.index("card.deliver")
        self.assertEqual(4, sum(call[0] == "hardware.motion.drawer" for call in self.activity.mock_calls[:delivery]))

    def test_item_failure_preserves_prior_success_and_blocks_card(self):
        self.item()
        self.item("lip_balm")
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.dialog.ask_return_items.return_value = ["car_key", "lip_balm"]
        self.hardware.return_item.side_effect = [None, dep.ItemMotionError("파지 후 위치 불명", "UNKNOWN")]
        with self.assertRaises(dep.ItemMotionError):
            self.run_task("CHECK_OUT")
        items = {r["item_id"]: r for r in self.db.list_items("jihwan")}
        self.assertEqual("ON_TRAY", items["car_key"]["status"])
        self.assertEqual("UNKNOWN", items["lip_balm"]["status"])
        self.card.deliver.assert_not_called()
        self.assertEqual([], self.db.attendance_history("jihwan"))
        with self.assertRaises(StorageError):
            Storage(self.db.db_path).require_no_pending_departure()

    def test_close_failure_blocks_card_and_keeps_item_result(self):
        self.item()
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.dialog.ask_return_items.return_value = ["car_key"]
        self.hardware.motion.drawer.side_effect = [None, RuntimeError("서랍 닫기 실패")]
        with self.assertRaises(RuntimeError):
            self.run_task("CHECK_OUT")
        self.card.deliver.assert_not_called()
        self.assertEqual("ON_TRAY", self.db.list_items("jihwan")[0]["status"])

    def test_unrestored_keep_item_journal_persists_and_blocks_drawer_close_and_card(self):
        import json
        import sqlite3

        self.item()
        self.item("lip_balm")
        self.item("jihwan_card", "ACCESS_CARD", location="badge-slot:jihwan")
        self.dialog.ask_return_items.return_value = ["car_key"]
        def incomplete(items, kept, floor, on_result, checkpoint):
            self.assertEqual(["lip_balm"], [i.item_id for i in kept])
            checkpoint(dict(phase="보관 물품 원복 중", temporary_moves=[dict(item_id="lip_balm",
                original_xy=[56., 75.], current_xy=[56., 103.], status="displaced")]))
            on_result(items[0], None)
            raise RuntimeError("원복 미완료")
        self.hardware.return_items.side_effect = incomplete
        with self.assertRaisesRegex(RuntimeError, "원복 미완료"):
            self.run_task("CHECK_OUT")
        self.hardware.motion.drawer.assert_called_once_with(1, True)
        self.card.deliver.assert_not_called()
        rows = {r["item_id"]: r for r in self.db.list_items("jihwan")}
        self.assertEqual("ON_TRAY", rows["car_key"]["status"])
        self.assertEqual("STORED", rows["lip_balm"]["status"])
        with sqlite3.connect(self.db.db_path) as conn:
            detail = json.loads(conn.execute("SELECT detail FROM lab_departure_pending").fetchone()[0])
        self.assertEqual([56., 75.], detail["temporary_moves"][0]["original_xy"])
        self.assertEqual([], self.db.attendance_history("jihwan"))

    def test_missing_handover_pose_blocks_before_any_item_motion(self):
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.card.preflight.side_effect = RuntimeError("인수 자세 없음")
        with self.assertRaisesRegex(RuntimeError, "인수 자세 없음"):
            self.run_task("CHECK_OUT")
        self.card.deliver.assert_not_called()
        self.hardware.motion.drawer.assert_not_called()

    def test_ownership_and_unclear_selection_block_before_motion(self):
        self.item(owner="soeun")
        self.dialog.ask_return_items.return_value = ["car_key"]
        with self.assertRaises(Exception):
            self.run_task()
        self.hardware.motion.drawer.assert_not_called()
        self.dialog.ask_return_items.return_value = None
        with self.assertRaisesRegex(RuntimeError, "불명확"):
            self.run_task()

    def test_record_failure_is_not_checkout_success(self):
        self.item()
        self.item("jihwan_card", "ACCESS_CARD", location="cabinet-top:temporary")
        self.dialog.ask_return_items.return_value = ["car_key"]
        with patch.object(self.db, "record_item_result", side_effect=OSError("DB 읽기 전용")):
            with self.assertRaisesRegex(RuntimeError, "DB 저장에 실패"):
                self.run_task("CHECK_OUT")
        self.card.deliver.assert_not_called()
        self.assertEqual([], self.db.attendance_history("jihwan"))

    def test_same_class_of_another_owner_in_the_same_physical_drawer_blocks_return(self):
        self.item()
        self.db.register_item("other-key", "soeun", "car_key", status="STORED",
                              location="drawer:main:level:1", observed_at=self.stamp)
        self.dialog.ask_return_items.return_value = ["car_key"]
        with self.assertRaises(OwnershipError):
            self.run_task()
        self.hardware.motion.drawer.assert_not_called()

    def test_pose_persists_per_user_and_keeps_measured_and_planned_poses_separate(self):
        self.db.initialize_handover()
        robot = Mock()
        robot.tcp.return_value = ([1., 2., 3., 0., 180., 0.], 2)
        robot.flange.return_value = [1., 2., -100., 0., 180., 0.]
        robot.request.side_effect = lambda key, **kw: SimpleNamespace(info="grip" if key == "tcp_name" else "", pos=[0.] * 6)
        target = [4., 5., 6., 0., 180., 0.]
        dep.capture_card_pose(robot, self.db, "jihwan", "jihwan_card", target, target, target)
        reopened = Storage(self.db.db_path)
        data = reopened.card_handover_pose("jihwan", "jihwan_card")
        self.assertEqual([1., 2., 3., 0., 180., 0.], data["actual_tcp"])
        self.assertEqual(target, data["planned_grasp"])
        with self.assertRaises(StorageError):
            reopened.card_handover_pose("soeun", "jihwan_card")
        with self.assertRaises(OwnershipError):
            reopened.save_card_handover_pose("soeun", "jihwan_card", data, captured_at=dep.now())

    def test_departure_never_uses_the_existing_unmonitored_wall_push(self):
        motion = Mock()
        vision = Mock()
        vision.scan_items.side_effect = [[], []]
        vision.observe_drawer.return_value = object()
        hardware = dep.DepartureMotion(motion, vision, None, Mock(), Mock())
        item = SimpleNamespace(name="car_key", item_id="car_key")
        floor = dict(observe_joints=[0.] * 6, corners_base_mm=[[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 0]])
        with patch("lab_drawer_space.build_occupancy"):
            with self.assertRaises(dep.ItemMotionError):
                hardware.return_item(item, floor)
        motion.execute_push.assert_not_called()


class DepartureGeometryTests(unittest.TestCase):
    def test_empty_tray_needs_no_camera_or_motion_and_retains_returned_areas(self):
        import numpy as np

        motion, vision = Mock(), Mock()
        motion.teaching = {"tray_corner_a": {"tcp": [300., -100., 0.]},
                           "tray_corner_b": {"tcp": [500., 100., 0.]}}
        hardware = dep.DepartureMotion(motion, vision, None, Mock(), Mock(return_value=True))
        tray = hardware.prepare_return_tray()
        polygon = np.array([[390., -10.], [410., -10.], [410., 10.], [390., 10.]])
        tray[0].add_item(polygon, "car_key")
        self.assertIs(tray, hardware.prepare_return_tray())
        self.assertEqual(1, len(tray[0].objects))
        self.assertEqual([], motion.mock_calls)
        self.assertEqual([], vision.mock_calls)

    def test_drawer_pick_reuses_attendance_calculation_with_its_own_floor(self):
        floor, observation, detected = self.fixture()
        motion = SimpleNamespace(teaching={"tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}})
        for corner in floor["corners_base_mm"]:
            corner[2] = 10. + .02 * corner[0]
        plan = dep.return_pick_plan(detected, floor, motion)
        self.assertAlmostEqual(12., plan["bottom"])
        self.assertAlmostEqual(28., plan["height"])
        self.assertEqual(120., plan["above"][2])

    def test_reflection_hole_beside_item_no_longer_blocks_but_real_height_still_does(self):
        import lab_drawer_space as space
        import numpy as np

        floor, observation, detected = self.fixture()
        points = observation.points
        points = points[~((points[:, 0] > 119.) & (points[:, 0] < 155.) &
                         (points[:, 1] > 45.) & (points[:, 1] < 105.))]
        observation.points = points
        blocked = space.build_occupancy(floor, observation)
        freed = space.build_occupancy(floor, observation, unknown_blocks=False)
        self.assertFalse(dep.clear_grasp(blocked, detected, 42., [0., 180., 0.]))
        self.assertTrue(dep.clear_grasp(freed, detected, 42., [0., 180., 0.]))
        obstacle = np.array([[x, y, 50.] for x in np.arange(120., 145., 1.) for y in np.arange(60., 90., 1.)])
        observation.points = np.vstack((points, obstacle))
        measured = space.build_occupancy(floor, observation, unknown_blocks=False)
        self.assertFalse(dep.clear_grasp(measured, detected, 42., [0., 180., 0.]))

    def fixture(self, x=100.):
        import lab_drawer_space as space
        from lab_entry_vision import ItemDetection
        from test_lab_drawer_space import box, floor_points, record

        polygon = box(20., 40.) + [x, 75.]
        observation = space.DrawerObservation(floor_points(), [polygon], item_labels=["car_key"])
        item = ItemDetection("car_key", (x, 75., 40.), 20., 0., tuple(map(tuple, box(20., 40.))))
        return record(), observation, item

    def test_gripper_clearance_accepts_center_and_rejects_wall_or_unknown_depth(self):
        import lab_drawer_space as space
        for x, expected in ((100., True), (12., False)):
            floor, observation, item = self.fixture(x)
            occupancy = space.build_occupancy(floor, observation)
            self.assertEqual(expected, dep.clear_grasp(occupancy, item, 42., [0., 180., 0.]))
            occupancy.trusted = False
            self.assertFalse(dep.clear_grasp(occupancy, item, 42., [0., 180., 0.]))

    def test_robot_pose_change_rejects_cached_scene_before_any_pick_motion(self):
        floor, observation, detected = self.fixture()
        motion, vision = Mock(), Mock()
        hardware = dep.DepartureMotion(motion, vision, None, Mock(), Mock(return_value=True))
        scene = observation, [detected]
        hardware._return_scene, hardware._return_scene_tcp = scene, [0.] * 6
        motion.robot.require_path_start.side_effect = RuntimeError("현재 자세 불일치")
        with self.assertRaisesRegex(dep.ItemMotionError, "현재 자세 불일치") as raised:
            hardware.return_item(SimpleNamespace(item_id="car_key", name="car_key"), floor,
                                 scene=scene, tray=(object(), 0.))
        self.assertEqual("FAILED_UNCHANGED", raised.exception.outcome)
        motion.line.assert_not_called()
        motion.grip_item.assert_not_called()
        vision.observe_return_scene.assert_not_called()

    def test_return_uses_new_drawer_detection_and_verifies_tray_placement(self):
        import numpy as np
        import lab_drawer_space as space
        from lab_entry_vision import ItemDetection

        floor, observation, detected = self.fixture()
        activity = Mock()
        motion, vision = activity.motion, activity.vision
        motion.teaching = {"tray_corner_a": {"tcp": [300., -100., 0.]},
                           "tray_corner_b": {"tcp": [500., 100., 0.]},
                           "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}}
        motion.robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        motion.pose_reachable.return_value = True
        xx, yy = np.meshgrid(np.arange(295., 506., 2.), np.arange(-105., 106., 2.))
        tray = space.DrawerObservation(np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size))))
        vision.observe_drawer.return_value = tray
        vision.observe_return_scene.return_value = observation, [detected]
        vision.scan_items.return_value = [ItemDetection("car_key", (400., 0., 30.), 20., 0.)]
        hardware = dep.DepartureMotion(motion, vision, None, Mock(), Mock(return_value=True))
        with patch.object(dep.time, "sleep", side_effect=activity.settle), patch.object(space, "plan_slot", return_value=(SimpleNamespace(xy=(400., 0.), rotation_deg=0., polygon=np.array([[390., -20.], [410., -20.], [410., 20.], [390., 20.]])), "")):
            tray_state = hardware.prepare_return_tray()
            scene = hardware.observe_return_drawer(floor)
            motion.taught.reset_mock()
            hardware.return_item(SimpleNamespace(item_id="car_key", name="car_key"), floor, scene=scene, tray=tray_state)
        self.assertEqual(1, vision.scan_items.call_count)
        vision.observe_return_scene.assert_called_once()
        vision.observe_drawer.assert_not_called()
        motion.robot.require_path_start.assert_called_once()
        self.assertEqual(1, motion.grip_item.call_count)
        motion.execute_push.assert_not_called()
        self.assertEqual(100., motion.line.call_args_list[0].args[0][0])
        above = motion.robot.move_camera_view.call_args_list[0].args[1]
        self.assertEqual(detected.xyz[2] + 80., above[2])
        names = [call[0] for call in activity.mock_calls]
        opened = names.index("motion.open_for_item")
        self.assertEqual(["settle", "motion.line", "motion.grip_item"], names[opened + 1:opened + 4])
        self.assertEqual(1., activity.mock_calls[opened + 1].args[0])
        self.assertNotIn("motion.taught", names[opened + 1:names.index("motion.grip_item")])

    def test_after_press_the_pick_uses_the_new_detection(self):
        import numpy as np
        import lab_drawer_space as space
        from lab_entry_vision import ItemDetection

        floor, observation, detected = self.fixture()
        motion, vision, pusher = Mock(), Mock(), Mock()
        motion.teaching = {"tray_corner_a": {"tcp": [300., -100., 0.]},
                           "tray_corner_b": {"tcp": [500., 100., 0.]},
                           "tray_pick_axis": {"tcp": [0., 0., 0., 0., 180., 0.]}}
        motion.robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        motion.pose_reachable.return_value = True
        xx, yy = np.meshgrid(np.arange(295., 506., 2.), np.arange(-105., 106., 2.))
        tray = space.DrawerObservation(np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size))))
        vision.observe_drawer.return_value = tray
        moved = ItemDetection("car_key", (120., 75., 40.), 20., 0., detected.footprint)
        vision.observe_return_scene.side_effect = [(observation, [detected]), (observation, [moved])]
        vision.scan_items.return_value = [ItemDetection("car_key", (400., 0., 30.), 20., 0.)]
        pusher.push.return_value, pusher.contact_started = True, True
        hardware = dep.DepartureMotion(motion, vision, None, Mock(), Mock(return_value=True), pusher)
        placement = SimpleNamespace(xy=(400., 0.), rotation_deg=90., polygon=np.array([[380., -10.], [420., -10.], [420., 10.], [380., 10.]]))
        with patch.object(dep.time, "sleep"), patch.object(dep, "grasp_clearance_reason", side_effect=["벽 근처", None]), patch.object(space, "plan_slot", return_value=(placement, "")):
            hardware.return_item(SimpleNamespace(item_id="car_key", name="car_key"), floor)
        self.assertEqual(120., motion.line.call_args_list[0].args[0][0])
        self.assertEqual(2, vision.observe_return_scene.call_count)
        pusher.push.assert_called_once()
        place = next(call.args[0] for call in motion.line.call_args_list if call.kwargs.get("speed") == lab.PLACE_FINAL_SPEED_MM_S)
        self.assertEqual(place[3:], motion.robot.move_camera_view.call_args.args[1][3:])


class CaptureRegressionTests(unittest.TestCase):
    def test_recording_runs_after_closing_and_before_the_existing_retreat(self):
        motion = object.__new__(lab.LabMotion)
        activity = Mock()
        motion.robot, motion.joint_pose = activity.robot, activity.joint_pose
        motion.card_pose_recorder = activity.capture
        approach, grasp, retreat = [0.] * 6, [1.] * 6, [2.] * 6
        with patch.object(lab.time, "sleep"):
            motion.enter_card(activity.robot, approach, grasp, retreat, 1.)
        names = [entry[0] for entry in activity.mock_calls]
        self.assertLess(names.index("robot.gripper"), names.index("capture"))
        self.assertEqual("joint_pose", names[names.index("capture") + 1])
        self.assertEqual(3, motion.joint_pose.call_count)

    def test_recording_failure_is_not_ignored_or_followed_by_normal_retreat(self):
        motion = object.__new__(lab.LabMotion)
        motion.robot, motion.joint_pose = Mock(), Mock()
        motion.card_pose_recorder = Mock(side_effect=OSError("DB 저장 실패"))
        with patch.object(lab.time, "sleep"), self.assertRaises(OSError):
            motion.enter_card(motion.robot, [0.] * 6, [1.] * 6, [2.] * 6, 1.)
        self.assertEqual(1, motion.joint_pose.call_count)


class ForceTests(unittest.TestCase):
    def robot(self, samples):
        robot = Mock()
        robot.tcp.return_value = ([0., 0., 100., 0., 180., 0.], 0)
        robot.request.side_effect = [SimpleNamespace(tool_force=[*v, 0., 0., 0.]) for v in samples]
        return robot

    def test_force_connection_or_invalid_samples_never_succeed(self):
        for error in (RuntimeError("서비스 없음"), ValueError("잘못된 응답")):
            robot = self.robot([])
            robot.request.side_effect = error
            with self.assertRaises(Exception):
                dep.wait_for_card_pull(robot, threshold_n=3., timeout_seconds=10., sleep=lambda _: None)
            robot.gripper.assert_not_called()
        robot = self.robot([[float("nan"), 0., 0.]])
        with self.assertRaisesRegex(RuntimeError, "6축"):
            dep.wait_for_card_pull(robot, threshold_n=3., timeout_seconds=10., sleep=lambda _: None)

    def test_both_directions_need_two_consecutive_samples(self):
        robot = self.robot([[0., 0., 0.]] * 10 + [[4., 0., -4.]] * 2)
        tick = [0.]
        def sleep(seconds):
            tick[0] += seconds
        dep.wait_for_card_pull(robot, timeout_seconds=1., clock=lambda: tick[0], sleep=sleep)
        self.assertEqual(12, robot.request.call_count)
        robot.gripper.assert_not_called()  # 판정만 수행하며 개방은 전달 실행부에서 한다.
        for force in ([0., 0., -4.], [4., 0., 0.], [4., 0., 4.]):
            robot = self.robot([[0., 0., 0.]] * 10 + [force] * 100)
            tick[0] = 0.
            with self.assertRaisesRegex(RuntimeError, "시간"):
                dep.wait_for_card_pull(robot, timeout_seconds=.2, clock=lambda: tick[0], sleep=sleep)
            robot.gripper.assert_not_called()

    def test_a_failed_sample_resets_the_two_sample_condition(self):
        robot = self.robot([[0., 0., 0.]] * 10 + [[4., 0., -4.], [0., 0., 0.], [4., 0., -4.], [4., 0., -4.]])
        tick = [0.]
        dep.wait_for_card_pull(robot, clock=lambda: tick[0], sleep=lambda seconds: tick.__setitem__(0, tick[0] + seconds))
        self.assertEqual(14, robot.request.call_count)


if __name__ == "__main__":
    unittest.main()
