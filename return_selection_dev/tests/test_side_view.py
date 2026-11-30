"""Side views precede object moves; no physical camera or ROS node is started."""

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import test_drawer_search as fixtures
from _support import DEV_ROOT
from lockerbot_return_selection import Code, ReturnRequest, SelectionError, select_from_storage
from lockerbot_return_selection.demo_config import ConfigError, load_config
from lockerbot_return_selection.search_input import MockSearchInput
from lockerbot_return_selection.perception import mock_detection


class SideViewTests(unittest.TestCase):
    setUp = fixtures.DrawerSearchTests.setUp
    plan = fixtures.DrawerSearchTests.plan
    search = fixtures.DrawerSearchTests.search

    @staticmethod
    def views(report):
        return [s["angle_degrees"] for s in report.steps if s["operation"] == "MOVE_NAMED_POSE"]

    def test_found_at_45_returns_without_moving_any_blocker(self):
        before = {r["item_id"]:r for r in self.controller.positions()}
        report = self.controller.run(self.plan(), self.search(side_visible_at_degrees={"key":45}), now=self.now)
        self.assertTrue(report.status.success)
        self.assertEqual([45,0], self.views(report))
        self.assertFalse(any(s["operation"] in ("TEMP_MOVE_ITEM","RESTORE_ITEM") for s in report.steps))
        self.assertEqual({"key":1}, self.executor.simulated_return_counts)
        self.assertEqual([],self.db.item_history("wallet"))
        self.assertEqual(before["wallet"], next(r for r in report.positions if r["item_id"] == "wallet"))
        scans = [s for s in report.steps if s["operation"] == "FIND_ITEMS"]
        self.assertEqual(2,len(scans))
        self.assertEqual("SIDE_VIEW",scans[-1]["stage"])
        self.assertNotEqual(scans[0]["observed_at"],scans[-1]["observed_at"])

    def test_found_at_60_tries_45_first_and_skips_blocker_move(self):
        report = self.controller.run(self.plan(), self.search(side_visible_at_degrees={"key":60}), now=self.now)
        self.assertTrue(report.status.success)
        self.assertEqual([45,60,0],self.views(report))
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in report.steps))

    def test_unseen_from_both_views_returns_to_default_and_rescans_before_move(self):
        report = self.controller.run(self.plan(), self.search(), now=self.now)
        steps = list(report.steps)
        reset = next(i for i,s in enumerate(steps) if s.get("angle_degrees") == 0)
        move = next(i for i,s in enumerate(steps) if s["operation"] == "TEMP_MOVE_ITEM")
        self.assertEqual([45,60,0],self.views(report))
        self.assertLess(reset,move)
        self.assertEqual("FIND_ITEMS",steps[reset+1]["operation"])
        self.assertEqual("BEFORE_CLEAR",steps[reset+1]["stage"])
        self.assertEqual((),report.view_restore_required_locations)

    def test_failed_camera_move_does_not_start_item_movement(self):
        before = self.controller.positions()
        report = self.controller.run(self.plan(),self.search(fail_view_angles_degrees=[45]),now=self.now)
        self.assertEqual(Code.EXECUTION_FAILED,report.status.code)
        self.assertEqual([45,0],self.views(report))
        self.assertEqual(before,report.positions)
        self.assertEqual({},self.executor.simulated_return_counts)
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in report.steps))

    def test_camera_restore_failure_preserves_return_and_blocks_next_search(self):
        report = self.controller.run(self.plan(),self.search(side_visible_at_degrees={"key":45},
                                    fail_view_angles_degrees=[0]),now=self.now)
        self.assertEqual(Code.PARTIAL_FAILURE,report.status.code)
        self.assertEqual(("drawer:main:level:2",),report.view_restore_required_locations)
        self.assertEqual({"key":1},self.executor.simulated_return_counts)
        self.assertEqual(1,len(self.db.item_history("key")))
        self.assertFalse(any(s["operation"] == "CLOSE_DRAWER" for s in report.steps))
        with self.assertRaises(SelectionError):
            self.controller.run(self.plan("book"),{},now=self.now)

    def test_missing_camera_adapter_never_falls_back_to_blind_object_move(self):
        delegate = MockSearchInput(self.search())
        class ScanOnly:
            def scan(inner,*args,**kwargs):
                return delegate.scan(*args,**kwargs)
        self.controller.search_input = ScanOnly()
        report = self.controller.run(self.plan(),self.search(),now=self.now)
        self.assertEqual(Code.STATE_UNKNOWN,report.status.code)
        self.assertEqual({},self.executor.simulated_return_counts)
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in report.steps))

    def test_camera_connection_error_attempts_default_view_without_item_movement(self):
        delegate = MockSearchInput(self.search())
        class Disconnected:
            def select_view(inner,location,angle,**kwargs):
                if angle:raise OSError("카메라 자세 이동 응답 유실")
                return delegate.select_view(location,angle,**kwargs)
            def scan(inner,*args,**kwargs):
                return delegate.scan(*args,**kwargs)
        self.controller.search_input = Disconnected()
        report = self.controller.run(self.plan(),self.search(),now=self.now)
        self.assertEqual(Code.STATE_UNKNOWN,report.status.code)
        self.assertEqual([45,0],self.views(report))
        self.assertEqual((),report.view_restore_required_locations)
        self.assertEqual({},self.executor.simulated_return_counts)

    def test_side_detection_with_invalid_grasp_pose_does_not_return_item(self):
        settings = self.search(side_visible_at_degrees={"key":45})
        delegate = MockSearchInput(settings)
        class BadPose:
            def select_view(inner,*args,**kwargs):return delegate.select_view(*args,**kwargs)
            def scan(inner,*args,**kwargs):
                scan = delegate.scan(*args,**kwargs)
                if any(delegate.view_angles.values()):
                    return replace(scan,detections=tuple((q,replace(batch,items=tuple(
                        replace(o,pose_valid=False) for o in batch.items))) for q,batch in scan.detections))
                return scan
        self.controller.search_input = BadPose()
        report = self.controller.run(self.plan(),settings,now=self.now)
        self.assertEqual(Code.POSE_INVALID,report.status.code)
        self.assertEqual({},self.executor.simulated_return_counts)
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in report.steps))

    def test_observed_occluded_target_triggers_side_view_before_any_item_move(self):
        settings = self.search(side_visible_at_degrees={"key":45})
        delegate = MockSearchInput(settings)
        class OccludedInput:
            def select_view(inner,*args,**kwargs):return delegate.select_view(*args,**kwargs)
            def scan(inner,*args,**kwargs):
                scan = delegate.scan(*args,**kwargs)
                if not any(delegate.view_angles.values()):
                    return replace(scan,detections=tuple((q,replace(mock_detection(q,now=kwargs["now"]),
                        items=tuple(replace(o,occluded=True) for o in mock_detection(q,now=kwargs["now"]).items)))
                        for q,_ in scan.detections))
                return scan
        self.controller.search_input = OccludedInput()
        report = self.controller.run(self.plan(),settings,now=self.now)
        self.assertTrue(report.status.success)
        self.assertEqual([45,0],self.views(report))
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in report.steps))

    def test_stale_side_observation_is_not_used_for_return(self):
        settings = self.search(side_visible_at_degrees={"key":45})
        delegate = MockSearchInput(settings)
        class StaleInput:
            def select_view(inner,*args,**kwargs):return delegate.select_view(*args,**kwargs)
            def scan(inner,*args,**kwargs):
                scan = delegate.scan(*args,**kwargs)
                if any(delegate.view_angles.values()):
                    return replace(scan,detections=tuple((q,replace(batch,items=tuple(
                        replace(o,grasp_pose=replace(o.grasp_pose,observed_at=self.now))
                        for o in batch.items))) for q,batch in scan.detections))
                return scan
        self.controller.search_input = StaleInput()
        report = self.controller.run(self.plan(),settings,now=self.now)
        self.assertEqual(Code.STATE_UNKNOWN,report.status.code)
        self.assertEqual({},self.executor.simulated_return_counts)

    def test_views_only_adjust_the_drawer_with_unresolved_target(self):
        plan = select_from_storage(self.db,ReturnRequest("s","both","GO_OUT",include_item_ids=("key","book")),
                                   self.session,now=self.now)
        report = self.controller.run(plan,self.search(side_visible_at_degrees={"key":45}),now=self.now)
        self.assertTrue(report.status.success)
        views = [s for s in report.steps if s["operation"] == "MOVE_NAMED_POSE"]
        self.assertEqual({2},{s["drawer_level"] for s in views})
        self.assertEqual({"book":1,"key":1},self.executor.simulated_return_counts)

    def test_configured_60_degree_view_is_supported_without_45(self):
        report = self.controller.run(self.plan(),self.search(view_angles_degrees=[60],
                                    side_visible_at_degrees={"key":60}),now=self.now)
        self.assertTrue(report.status.success)
        self.assertEqual([60,0],self.views(report))

    def test_invalid_view_configuration_is_rejected_before_any_action(self):
        for settings in ({"view_angles_degrees":[]},{"view_angles_degrees":[True]},
                         {"view_angles_degrees":[45,45]},{"view_angles_degrees":[90]},
                         {"side_visible_at_degrees":{"foreign":45}}, {"fail_view_angles_degrees":[90]}):
            with self.subTest(settings=settings),self.assertRaises(SelectionError):
                self.controller.run(self.plan(),self.search(**settings),now=self.now)
            self.assertEqual([],self.controller.steps)

    def test_json_loader_rejects_invalid_camera_settings(self):
        original = json.loads((DEV_ROOT/"two_level_config.json").read_text())
        for changes in ({"view_angles_degrees":[45,45]}, {"side_visible_at_degrees":{"key-101":True}},
                        {"fail_view_angles_degrees":[100]}):
            data=deepcopy(original)
            data["scenarios"][data["default_scenario"]]["search"].update(changes)
            with TemporaryDirectory(prefix="lockerbot-view-config-") as directory:
                path=Path(directory)/"config.json"
                path.write_text(json.dumps(data))
                with self.subTest(changes=changes),self.assertRaises(ConfigError):
                    load_config(path,allow_search=True)
