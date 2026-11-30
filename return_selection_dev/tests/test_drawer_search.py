"""Layer-aware selection, temporary blocker moves, fresh search and restoration."""

from copy import deepcopy
from dataclasses import replace
from datetime import datetime, timedelta, timezone
import json
import sqlite3
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from _support import DEV_ROOT
from lockerbot_return_selection import (
    AuthenticatedSession, Code, OutcomeOverride, ReturnRequest, SelectionError,
    SimulatedReturnExecutor, SimulationOptions, select_from_storage, RecordFailure,
)
from lockerbot_return_selection.drawer_search import DrawerSearch
from lockerbot_return_selection.locations import drawer_details, drawer_location
from lockerbot_return_selection.recovery import RecoveryStore
from lockerbot_return_selection.demo_config import ConfigError, load_config
from lockerbot_return_selection.search_input import MockSearchInput


class DrawerSearchTests(unittest.TestCase):
    def setUp(self):
        self.executor = SimulatedReturnExecutor().__enter__()
        self.addCleanup(self.executor.__exit__, None, None, None)
        self.db = self.executor.storage
        self.now = datetime(2026, 11, 29, 8, tzinfo=timezone.utc)
        self.db.register_user("u1", "사용자")
        for item_id, level in (("key", 2), ("wallet", 2), ("cover", 2), ("book", 1)):
            self.db.register_item(item_id, "u1", item_id, status="STORED", location=drawer_location("main", level),
                                  observed_at=self.now-timedelta(minutes=1))
        self.session = AuthenticatedSession("s", "u1", self.now+timedelta(minutes=5), True)
        self.controller = DrawerSearch(self.executor, "u1")

    def plan(self, target="key"):
        request = ReturnRequest("s", f"task-{target}", "GO_OUT", include_item_ids=(target,))
        return select_from_storage(self.db, request, self.session, now=self.now)

    def search(self, **changes):
        return {"blockers": {"key": ["wallet"]}, "temporary_location": "buffer:1", **changes}

    def test_floor_is_explicit_in_business_location_and_physical_database_column(self):
        self.assertEqual("drawer:main:level:1", drawer_location("main", 1))
        self.assertEqual("drawer:main:level:2", drawer_location("main", 2))
        self.assertIsNone(drawer_details("drawer:2")["drawer_level"])
        for level in (0, 3, True):
            with self.subTest(level=level), self.assertRaises(ValueError):
                drawer_location("main", level)
        with self.assertRaises(ValueError):
            drawer_details("drawer:main:level:3")
        with sqlite3.connect(self.db.db_path) as connection:
            rows = dict(connection.execute("SELECT item_id,drawer_level FROM drawer_physical_positions"))
        self.assertEqual({"key":2,"wallet":2,"cover":2,"book":1}, rows)

    def test_occluded_target_is_rescanned_then_returned_before_exact_restoration(self):
        before = {r["item_id"]:r for r in self.controller.positions()}
        result = self.controller.run(self.plan(), self.search(), now=self.now)
        self.assertTrue(result.status.success)
        self.assertEqual(["OPEN_DRAWER","FIND_ITEMS","MOVE_NAMED_POSE","FIND_ITEMS","MOVE_NAMED_POSE",
                          "FIND_ITEMS","MOVE_NAMED_POSE","FIND_ITEMS","TEMP_MOVE_ITEM","FIND_ITEMS",
                          "RETURN_ITEM","RESTORE_ITEM","CLOSE_DRAWER"],
                         [s["operation"] for s in result.steps])
        self.assertEqual(2, result.steps[0]["drawer_level"])
        self.assertEqual(["key"], result.steps[1]["occluded_item_ids"])
        self.assertNotEqual(result.steps[1]["observed_at"], result.steps[3]["observed_at"])
        after = {r["item_id"]:r for r in result.positions}
        self.assertEqual(before["wallet"], after["wallet"])
        self.assertEqual(before["book"], after["book"])
        self.assertEqual("tray:1", after["key"]["current_location"])
        self.assertIsNone(after["key"]["drawer_level"])
        self.assertFalse(after["key"]["in_drawer"])
        self.assertEqual([], self.db.item_history("wallet"))
        self.assertEqual(1, len(self.db.item_history("key")))

    def test_layer_one_does_not_open_layer_two(self):
        result = self.controller.run(self.plan("book"), {"blockers":{}}, now=self.now)
        opened = [s for s in result.steps if s["operation"] == "OPEN_DRAWER"]
        self.assertEqual([1], [s["drawer_level"] for s in opened])
        self.assertFalse(any(s["operation"] in ("TEMP_MOVE_ITEM","RESTORE_ITEM") for s in result.steps))

    def test_multiple_blockers_are_restored_in_reverse_order(self):
        before = {r["item_id"]:r for r in self.controller.positions()}
        result = self.controller.run(self.plan(), self.search(blockers={"key":["wallet","cover"]}), now=self.now)
        self.assertEqual(["wallet","cover"], [s["item_id"] for s in result.steps if s["operation"]=="TEMP_MOVE_ITEM"])
        self.assertEqual(["cover","wallet"], [s["item_id"] for s in result.steps if s["operation"]=="RESTORE_ITEM"])
        after = {r["item_id"]:r for r in result.positions}
        self.assertEqual(before["wallet"], after["wallet"])
        self.assertEqual(before["cover"], after["cover"])
        self.assertEqual(["FIND_ITEMS"] * 4 + ["TEMP_MOVE_ITEM", "FIND_ITEMS", "TEMP_MOVE_ITEM", "FIND_ITEMS"],
                         [s["operation"] for s in result.steps if s["operation"] in ("FIND_ITEMS", "TEMP_MOVE_ITEM")])

    def test_exhausted_search_restores_every_candidate_without_return(self):
        before = self.controller.positions()
        result = self.controller.run(self.plan(), self.search(blockers={"key":["wallet","cover"]},
                                    missing_after_clear=["key"]), now=self.now)
        self.assertEqual(Code.NOT_FOUND, result.status.code)
        self.assertEqual(6, sum(s["operation"] == "FIND_ITEMS" for s in result.steps))
        self.assertEqual(before, result.positions)
        self.assertEqual({}, self.executor.simulated_return_counts)

    def test_injected_scan_stops_as_soon_as_target_found(self):
        self.controller.search_input = MockSearchInput(self.search())
        result = self.controller.run(self.plan(), self.search(blockers={"key":["wallet","cover"]}), now=self.now)
        self.assertTrue(result.status.success)
        self.assertEqual(["wallet"], [s["item_id"] for s in result.steps if s["operation"] == "TEMP_MOVE_ITEM"])

    def test_invalid_top_object_pose_does_not_authorize_move(self):
        delegate = MockSearchInput(self.search())
        class InvalidPose:
            def select_view(inner, *args, **kwargs):
                return delegate.select_view(*args, **kwargs)
            def scan(inner, *args, **kwargs):
                scan = delegate.scan(*args, **kwargs)
                candidate = scan.candidates[0]
                candidate = replace(candidate, observation=replace(candidate.observation, pose_valid=False))
                return replace(scan, candidates=(candidate,))
        self.controller.search_input = InvalidPose()
        result = self.controller.run(self.plan(), self.search(), now=self.now)
        self.assertEqual(Code.POSE_INVALID, result.status.code)
        self.assertFalse(any(s["operation"] == "TEMP_MOVE_ITEM" for s in result.steps))

    def test_adapter_can_return_observations_captured_during_scan(self):
        delegate = MockSearchInput({})
        class DelayedInput:
            def scan(inner, *args, **kwargs):
                kwargs["now"] += timedelta(milliseconds=100)
                return delegate.scan(*args, **kwargs)
        times = iter((self.now, self.now+timedelta(milliseconds=200)))
        self.controller.clock = lambda: next(times)
        self.controller.search_input = DelayedInput()
        result = self.controller.run(self.plan("book"), {}, now=self.now)
        self.assertTrue(result.status.success)

    def test_search_timeout_after_first_move_still_restores_blocker(self):
        before = self.controller.positions()
        # Initial, 45°, 60°, restored-default scans complete before the item move.
        times = iter((self.now,) * 8 + (self.now+timedelta(seconds=31),))
        self.controller.clock = lambda: next(times)
        result = self.controller.run(self.plan(), self.search(), now=self.now)
        self.assertEqual(Code.TIMEOUT, result.status.code)
        self.assertEqual(before, result.positions)
        self.assertEqual({}, self.executor.simulated_return_counts)
        self.assertEqual(1,sum(s["operation"] == "TEMP_MOVE_ITEM" for s in result.steps))
        self.assertEqual(1,sum(s["operation"] == "RESTORE_ITEM" for s in result.steps))

    def test_stale_target_after_move_is_not_returned_and_blocker_is_restored(self):
        delegate = MockSearchInput(self.search())
        class StaleTarget:
            def select_view(inner, *args, **kwargs):
                return delegate.select_view(*args, **kwargs)
            def scan(inner, *args, **kwargs):
                scan = delegate.scan(*args, **kwargs)
                if kwargs["moved_item_ids"]:
                    return replace(scan, detections=tuple((q, replace(batch, items=tuple(
                        replace(o, grasp_pose=replace(o.grasp_pose, observed_at=self.now)) for o in batch.items)))
                        for q, batch in scan.detections))
                return scan
        self.controller.search_input = StaleTarget()
        before = self.controller.positions()
        result = self.controller.run(self.plan(), self.search(), now=self.now)
        self.assertEqual(Code.STATE_UNKNOWN, result.status.code)
        self.assertEqual(before, result.positions)
        self.assertEqual({}, self.executor.simulated_return_counts)

    def checkout_plan(self):
        self.db.register_item("badge", "u1", "출입증", "ACCESS_CARD", status="STORED", location="badge-slot:1",
                              observed_at=self.now-timedelta(minutes=1))
        # The controller is already seeded; insert the newly registered badge's position.
        with self.controller.connection() as db:
            db.execute("INSERT INTO drawer_physical_positions(item_id,current_location,pose_json) SELECT 'badge','badge-slot:1',pose_json FROM drawer_physical_positions WHERE item_id='book'")
        return select_from_storage(self.db, ReturnRequest("s", "checkout", "CHECK_OUT"), self.session, now=self.now)

    def test_checkout_returns_temporarily_moved_requested_items_once(self):
        plan = self.checkout_plan()
        result = self.controller.run(plan, self.search(blockers={"key":["wallet","cover"]}), now=self.now)
        self.assertTrue(result.status.success)
        self.assertEqual({i:1 for i in plan.target_item_ids}, self.executor.simulated_return_counts)
        self.assertFalse(any(s["operation"] == "RESTORE_ITEM" for s in result.steps))
        self.assertTrue(all(r["current_location"] == "tray:1" and not r["needs_restore"] for r in result.positions))
        self.assertTrue(all(len(self.db.item_history(i)) == 1 for i in plan.target_item_ids))
        self.assertEqual({1,2}, {s["drawer_level"] for s in result.steps if s["operation"] == "OPEN_DRAWER"})

    def test_checkout_missing_badge_never_reports_success_or_returns_other_items(self):
        plan = self.checkout_plan()
        before = self.controller.positions()
        result = self.controller.run(plan, self.search(missing_after_clear=["badge"]), now=self.now)
        self.assertFalse(result.status.success)
        self.assertIn("출입증", result.status.message)
        self.assertEqual(before, result.positions)
        self.assertEqual({}, self.executor.simulated_return_counts)

    def test_failed_return_of_moved_requested_item_restores_only_that_item(self):
        plan = self.checkout_plan()
        before = {r["item_id"]:r for r in self.controller.positions()}
        result = self.controller.run(plan, self.search(), now=self.now,
                    options=SimulationOptions(outcomes=(OutcomeOverride("wallet","FAILED_UNCHANGED","파지 실패"),)))
        self.assertFalse(result.status.success)
        self.assertEqual(["wallet"], [s["item_id"] for s in result.steps if s["operation"] == "RESTORE_ITEM"])
        self.assertEqual(before["wallet"], next(r for r in result.positions if r["item_id"] == "wallet"))
        self.assertEqual("ON_TRAY", next(r for r in self.db.list_items("u1") if r["item_id"] == "key")["status"])

    def test_external_scan_exception_still_restores_moved_items(self):
        delegate = MockSearchInput(self.search())
        class BrokenInput:
            def select_view(inner, *args, **kwargs):
                return delegate.select_view(*args, **kwargs)
            def scan(inner, *args, **kwargs):
                if kwargs["moved_item_ids"]:
                    raise RuntimeError("카메라 연결 끊김")
                return delegate.scan(*args, **kwargs)
        self.controller.search_input = BrokenInput()
        before = self.controller.positions()
        with self.assertRaises(RuntimeError):
            self.controller.run(self.plan(), self.search(), now=self.now)
        self.assertEqual(before, self.controller.positions())
        self.assertEqual({}, self.executor.simulated_return_counts)

    def test_shared_blocker_is_moved_and_restored_only_once(self):
        plan = select_from_storage(self.db, ReturnRequest("s", "shared", "GO_OUT", include_item_ids=("key","cover")),
                                   self.session, now=self.now)
        result = self.controller.run(plan, self.search(blockers={"key":["wallet"],"cover":["wallet"]}), now=self.now)
        self.assertTrue(result.status.success)
        self.assertEqual(1, sum(s["operation"] == "TEMP_MOVE_ITEM" for s in result.steps))
        self.assertEqual(1, sum(s["operation"] == "RESTORE_ITEM" for s in result.steps))

    def test_cyclic_occlusion_is_rejected_before_motion(self):
        plan = select_from_storage(self.db, ReturnRequest("s", "cycle", "GO_OUT", include_item_ids=("key","wallet")),
                                   self.session, now=self.now)
        with self.assertRaises(SelectionError):
            self.controller.run(plan, self.search(blockers={"key":["wallet"],"wallet":["key"]}), now=self.now)
        self.assertEqual([], self.controller.steps)

    def test_moved_target_record_retry_does_not_move_or_restore_returned_item(self):
        plan = self.checkout_plan()
        self.executor.configure_record_failures((RecordFailure("wallet", before_save=1),))
        result = self.controller.run(plan, self.search(), now=self.now)
        self.assertFalse(result.status.success)
        counts = self.executor.simulated_return_counts
        positions = self.controller.positions()
        steps = list(self.controller.steps)
        retry = self.executor.retry_records("s", "checkout", request_id="record-only")
        self.assertTrue(retry.status.success)
        self.assertEqual(counts, self.executor.simulated_return_counts)
        self.assertEqual(steps, self.controller.steps)
        self.assertEqual(positions, self.controller.positions())
        self.assertTrue(all(len(self.db.item_history(i)) == 1 for i in plan.target_item_ids))

    def test_position_write_failure_retries_only_record_without_false_restoration(self):
        plan = self.checkout_plan()
        note = self.controller.note_return
        failed_writes = []
        def position_writer(result):
            if result.item_id == "wallet" and len(failed_writes) < 2:
                failed_writes.append(result.event_id)
                with patch.object(self.controller, "connection", side_effect=sqlite3.OperationalError("위치 저장 실패")):
                    note(result)
            else:
                note(result)
        self.executor.set_return_result_observer(position_writer)
        result = self.controller.run(plan, self.search(), now=self.now)
        self.assertFalse(result.status.success)
        wallet_result = next(r for r in result.execution.item_results if r.result.item_id == "wallet")
        self.assertEqual("SUCCESS", wallet_result.result.outcome)
        self.assertEqual(Code.STORAGE_ERROR, wallet_result.record_status.code)
        self.assertEqual([], [s for s in result.steps if s["operation"] == "RESTORE_ITEM"])
        self.assertEqual((), result.restore_required_item_ids)
        self.assertEqual(("wallet",), result.position_record_pending_item_ids)
        counts, steps = self.executor.simulated_return_counts, list(self.controller.steps)
        first_retry = self.executor.retry_records("s", "checkout", request_id="position-record-1")
        self.assertFalse(first_retry.record_status.success)
        retry = self.executor.retry_records("s", "checkout", request_id="position-record-2")
        self.assertTrue(retry.status.success)
        self.assertFalse(retry.return_executed)
        self.assertEqual(counts, self.executor.simulated_return_counts)
        self.assertEqual(steps, self.controller.steps)
        self.assertEqual(1, len(self.db.item_history("wallet")))
        row = next(r for r in self.controller.positions() if r["item_id"] == "wallet")
        self.assertEqual(("tray:1", 0), (row["current_location"], row["needs_restore"]))
        self.executor.retry_records("s", "checkout", request_id="position-record-3")
        self.assertEqual(counts, self.executor.simulated_return_counts)
        self.assertEqual(1, len(self.db.item_history("wallet")))

    def test_unsaved_position_result_blocks_new_task_before_another_return(self):
        note = self.controller.note_return
        failures = []
        def position_writer(result):
            if not failures:
                failures.append(result.event_id)
                raise sqlite3.OperationalError("위치 저장 실패")
            note(result)
        self.executor.set_return_result_observer(position_writer)
        initial = self.controller.run(self.plan(), {}, now=self.now)
        self.assertEqual(Code.STORAGE_ERROR, initial.status.code)
        self.assertEqual(("key",), initial.position_record_pending_item_ids)
        self.assertEqual(("key",), self.executor.pending_record_item_ids)
        plan = select_from_storage(self.db, ReturnRequest("s","new-key-task","GO_OUT",include_item_ids=("key",)),
                                   self.session,now=self.now)
        self.assertEqual(("key",),plan.target_item_ids)
        with self.assertRaises(SelectionError):
            self.controller.run(plan, {}, now=self.now)
        self.assertEqual([], self.controller.steps)
        blocked = self.executor.execute(plan, (), now=self.now)
        self.assertEqual(Code.STORAGE_ERROR, blocked.status.code)
        self.assertTrue(blocked.blocked)
        self.assertFalse(blocked.started)
        self.assertEqual({"key":1},self.executor.simulated_return_counts)
        recovered = self.executor.retry_records("s","task-key",request_id="save-position")
        self.assertTrue(recovered.status.success)
        self.assertEqual((),self.executor.pending_record_item_ids)
        self.assertEqual((),self.controller.pending_position_records(initial.execution))
        self.assertEqual({"key":1},self.executor.simulated_return_counts)
        self.assertEqual(1,len(self.db.item_history("key")))

    def test_position_write_failure_is_recovered_after_restart_without_movement(self):
        with TemporaryDirectory(prefix="lockerbot-position-recovery-") as parent:
            path = Path(parent)/"run"
            with SimulatedReturnExecutor(recovery_dir=path) as executor:
                db = executor.storage
                db.register_user("u1", "사용자")
                for item_id in ("key", "wallet"):
                    db.register_item(item_id,"u1",item_id,status="STORED",location=drawer_location("main",2),
                                     observed_at=self.now-timedelta(minutes=1))
                plan = select_from_storage(db, ReturnRequest("s","position-recovery","GO_OUT"), self.session,now=self.now)
                controller = DrawerSearch(executor,"u1")
                note = controller.note_return
                def position_writer(result):
                    if result.item_id == "wallet":
                        raise sqlite3.OperationalError("위치 저장 실패")
                    note(result)
                executor.set_return_result_observer(position_writer)
                report = controller.run(plan,self.search(),now=self.now)
                self.assertFalse(report.status.success)
                self.assertEqual({"key":1,"wallet":1},executor.simulated_return_counts)
            for attempt in range(2):
                process = subprocess.run([sys.executable,str(DEV_ROOT/"recover_records.py"),"--run-dir",str(path)],
                                         cwd=parent,capture_output=True,text=True,timeout=15)
                self.assertEqual(0,process.returncode,process.stderr)
                recovered = json.loads(process.stdout)
                self.assertFalse(recovered["return_executed"])
                self.assertEqual({"key":1,"wallet":1},recovered["known_return_result_counts"])
                self.assertEqual([],recovered["restore_required_item_ids"])
                with sqlite3.connect(path/"simulation.sqlite3") as db:
                    self.assertEqual(2,db.execute("SELECT count(*) FROM item_events").fetchone()[0])
                    self.assertEqual(("tray:1",0), db.execute(
                        "SELECT current_location,needs_restore FROM drawer_physical_positions WHERE item_id='wallet'").fetchone())

    def test_user_positions_do_not_include_other_user_or_allow_foreign_blocker(self):
        self.db.register_user("u2", "다른 사용자")
        self.db.register_item("foreign","u2","다른 사용자 소지품",status="STORED",location=drawer_location("main",2),
                              observed_at=self.now-timedelta(minutes=1))
        other = DrawerSearch(self.executor,"u2")
        self.executor.set_return_result_observer(self.controller.note_return)
        self.assertEqual(["foreign"], [r["item_id"] for r in other.positions()])
        self.assertNotIn("foreign", [r["item_id"] for r in self.controller.positions()])
        foreign_before = other.positions()
        with self.assertRaises(SelectionError):
            self.controller.run(self.plan(), self.search(blockers={"key":["foreign"]}), now=self.now)
        self.assertEqual([],self.controller.steps)
        self.assertEqual({},self.executor.simulated_return_counts)
        self.assertEqual(foreign_before,other.positions())

    def test_forged_physical_location_is_rejected_before_return(self):
        plan = self.plan()
        forged = replace(plan, targets=(replace(plan.targets[0], location="buffer:forged"),))
        with self.assertRaises(SelectionError):
            self.executor.execute(plan, (), now=self.now, physical_plan=forged)
        self.assertEqual({}, self.executor.simulated_return_counts)

    def test_crash_after_moved_target_return_recovers_only_record_once(self):
        worker = r'''
import json,os,sys
from pathlib import Path
from datetime import datetime,timedelta,timezone
sys.dont_write_bytecode=True
dev,run=Path(sys.argv[1]),Path(sys.argv[2])
sys.path.insert(0,str(dev))
from demo import _storage_class
_storage_class()
from lockerbot_return_selection import AuthenticatedSession,ReturnRequest,SimulatedReturnExecutor,select_from_storage
from lockerbot_return_selection.drawer_search import DrawerSearch
with SimulatedReturnExecutor(recovery_dir=run) as executor:
    now=datetime.now(timezone.utc)
    db=executor.storage
    db.register_user('u','사용자')
    for item in ('key','wallet'):
        db.register_item(item,'u',item,status='STORED',location='drawer:main:level:2',observed_at=now-timedelta(minutes=1))
    session=AuthenticatedSession('s','u',now+timedelta(minutes=5),True)
    plan=select_from_storage(db,ReturnRequest('s','task','GO_OUT'),session,now=now)
    controller=DrawerSearch(executor,'u')
    note=controller.note_return
    def crash(result):
        if result.item_id=='wallet':
            (run/'counts.json').write_text(json.dumps(executor.simulated_return_counts))
            os._exit(37)
        note(result)
    executor.set_return_result_observer(crash)
    controller.run(plan,{'blockers':{'key':['wallet']}},now=now)
'''
        with TemporaryDirectory(prefix="lockerbot-search-crash-") as parent:
            path = Path(parent)/"run"
            proc = subprocess.run([sys.executable,"-c",worker,str(DEV_ROOT),str(path)], cwd=parent,
                                  capture_output=True,text=True,timeout=15)
            self.assertEqual(37, proc.returncode, proc.stderr)
            self.assertEqual({"key":1,"wallet":1}, json.loads((path/"counts.json").read_text()))
            for attempt in range(2):
                proc = subprocess.run([sys.executable,str(DEV_ROOT/"recover_records.py"),"--run-dir",str(path)],
                                      cwd=parent,capture_output=True,text=True,timeout=15)
                self.assertEqual(0,proc.returncode,proc.stderr)
                recovered=json.loads(proc.stdout)
                self.assertFalse(recovered["return_executed"])
                self.assertEqual([],recovered["restore_required_item_ids"])
                with sqlite3.connect(path/"simulation.sqlite3") as db:
                    self.assertEqual(2, db.execute("SELECT count(*) FROM item_events").fetchone()[0])
                    self.assertEqual(("tray:1",0),db.execute(
                        "SELECT current_location,needs_restore FROM drawer_physical_positions WHERE item_id='wallet'").fetchone())
                self.assertEqual({"key":1,"wallet":1}, json.loads((path/"counts.json").read_text()))

    def test_restore_failure_is_not_overall_success_and_current_location_is_buffer(self):
        result = self.controller.run(self.plan(), self.search(fail_restore_ids=["wallet"]), now=self.now)
        self.assertFalse(result.status.success)
        self.assertEqual(("wallet",), result.restore_required_item_ids)
        row = next(r for r in result.positions if r["item_id"]=="wallet")
        self.assertEqual("buffer:1", row["current_location"])
        self.assertFalse(row["in_drawer"])
        self.assertIsNone(row["drawer_level"])
        self.assertEqual("drawer:main:level:2", row["restore_location"])
        self.assertFalse(any(s["operation"]=="CLOSE_DRAWER" for s in result.steps))
        self.assertEqual(1, len(self.db.item_history("key")))
        self.assertEqual([], self.db.item_history("wallet"))
        selected = self.plan("wallet")
        self.assertEqual(Code.STATE_UNKNOWN, selected.status.code)
        self.assertEqual((), selected.target_item_ids)
        with self.assertRaises(SelectionError):
            self.controller.run(self.plan("book"), {}, now=self.now)

    def test_missing_target_after_clearing_still_restores_blocker(self):
        before = self.controller.positions()
        result = self.controller.run(self.plan(), self.search(missing_after_clear=["key"]), now=self.now)
        self.assertEqual(Code.NOT_FOUND, result.status.code)
        self.assertEqual(before, result.positions)
        self.assertEqual([], self.db.item_history("key"))
        self.assertFalse(any(s["operation"]=="RETURN_ITEM" for s in result.steps))

    def test_temp_failure_restores_earlier_moved_blocker_without_returning_target(self):
        before = self.controller.positions()
        result = self.controller.run(self.plan(), self.search(blockers={"key":["wallet","cover"]},
                                                            fail_temp_move_ids=["cover"]), now=self.now)
        self.assertFalse(result.status.success)
        self.assertEqual(before, result.positions)
        self.assertEqual(["wallet"], [s["item_id"] for s in result.steps if s["operation"]=="RESTORE_ITEM"])
        self.assertEqual([], self.db.item_history("key"))

    def test_wrong_layer_or_return_target_as_blocker_is_rejected_before_actions(self):
        for blockers in ({"key":["book"]}, {"key":["key"]}):
            with self.subTest(blockers=blockers), self.assertRaises(SelectionError):
                self.controller.run(self.plan(), self.search(blockers=blockers), now=self.now)
        self.assertEqual({}, self.executor.simulated_return_counts)

    def test_unknown_return_does_not_continue_automatic_restoration(self):
        result = self.controller.run(self.plan(), self.search(), now=self.now,
                                     options=SimulationOptions(outcomes=(OutcomeOverride("key","UNKNOWN","위치 불명"),)))
        self.assertEqual(Code.STATE_UNKNOWN, result.status.code)
        self.assertEqual(("wallet",), result.restore_required_item_ids)
        self.assertEqual([], self.db.item_history("wallet"))

    def test_recovery_reports_pending_restoration_without_moving_blocker(self):
        with TemporaryDirectory(prefix="lockerbot-drawer-recovery-") as parent:
            path = Path(parent)/"run"
            with SimulatedReturnExecutor(recovery_dir=path) as executor:
                db=executor.storage
                db.register_user("u1","사용자")
                for item_id in ("key","wallet"):
                    db.register_item(item_id,"u1",item_id,status="STORED",location=drawer_location("main",2),
                                      observed_at=self.now-timedelta(minutes=1))
                plan = select_from_storage(db, ReturnRequest("s","durable","GO_OUT",include_item_ids=("key",)),
                                           self.session,now=self.now)
                controller=DrawerSearch(executor,"u1")
                controller.run(plan,self.search(fail_restore_ids=["wallet"]),now=self.now)
            with RecoveryStore(path) as store:
                result=store.recover_records()
            self.assertEqual("STATE_UNKNOWN",result["status"])
            self.assertEqual(["wallet"],result["restore_required_item_ids"])
            self.assertFalse(result["return_executed"])
            with sqlite3.connect(path/"simulation.sqlite3") as connection:
                self.assertEqual(("buffer:1",None,1), connection.execute(
                    "SELECT current_location,drawer_level,needs_restore FROM drawer_physical_positions WHERE item_id='wallet'").fetchone())

    def test_search_configuration_cannot_silently_bypass_existing_demo(self):
        path=DEV_ROOT/"two_level_config.json"
        with self.assertRaises(ConfigError):
            load_config(path)
        self.assertTrue(load_config(path,allow_search=True).scenarios)


if __name__ == "__main__":
    unittest.main()
