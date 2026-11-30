"""Only fake services + owned /tmp journals and SQLite DBs. No ROS nodes started."""

from dataclasses import asdict, replace
from datetime import datetime, timedelta, timezone
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from _support import DEV_ROOT, REFERENCE
from lockerbot_storage import Storage
from lockerbot_return_selection.selection import AuthenticatedSession, Code, ItemSnapshot, OperationStatus, SelectionError
from lockerbot_return_selection.item_transfer import (
    ItemTransferExecutor, TransferContext, TransferPolicy, TransferStep, connect_item_executor,
    load_transfer_policy, transfer_result_message, transfer_step_from_goal,
    context_from_storage,
)
from lockerbot_return_selection.perception import Observation, Pose
from lockerbot_return_selection.store_planning import PlacementSlot
from lockerbot_return_selection.transfer_journal import TransferJournal
import test_doosan_driver as driver_fixtures


class ItemTransferTests(unittest.TestCase):
    def setUp(self):
        fixture = driver_fixtures.DoosanDriverTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        self.fixture = fixture
        self.driver, self.transport = fixture.backend, fixture.transport
        self.root = fixture.fixture.path.parent
        self.journal_dir = self.root / "transfers"
        self.journal = TransferJournal(self.journal_dir, create=True)
        self.addCleanup(lambda: self.journal.close())
        self.now = datetime(2026, 11, 30, 1, 0, tzinfo=timezone.utc)
        self.db = Storage(self.root / "business.sqlite3")
        self.db.initialize()
        self.db.register_user("u1", "테스트 사용자")
        self.db.register_item("key-1", "u1", "차키", "BELONGING", status="STORED",
                              location="drawer:main:level:1", observed_at=self.now - timedelta(minutes=1))
        self.session = AuthenticatedSession("session", "u1", self.now + timedelta(minutes=5), True)
        self.pick = Pose("fixture_base", self.now, (.2, .2, .2), (1., 0., 0., 0.))
        self.place = replace(self.pick, position=(.6, .3, .2))
        item = ItemSnapshot.from_record(self.db.list_items("u1")[0])
        self.step = TransferStep("session", "task", "return-1", "RETURN_ITEM", "u1", "key-1",
            "drawer:main:level:1", "tray:1", "return-event-1", item.updated_at, 10.,
            self.pick, self.place, self.now + timedelta(seconds=4))
        self.observation = Observation("detection-1", "key-1", "car_key", .99, self.pick, True,
                                       self.now + timedelta(seconds=5))
        self.slot = PlacementSlot("slot-1", "tray:1", self.place, True, self.now + timedelta(seconds=5))
        self.context = TransferContext(self.session, item, self.observation, self.step.source_location,
            self.slot, ("drawer:main:level:1", "drawer:main:level:2"), "200", True)
        self.policy = TransferPolicy(True, .05, 5., .01)
        self.path_checks = []
        self.confirmations = []
        self.resolve_calls = 0
        self.executor = self.make()

    def resolve(self, step):
        self.resolve_calls += 1
        return self.context

    def transform(self, pose, base, tcp):
        if pose.frame_id != base:
            raise SelectionError(Code.POSE_INVALID, "fake TF unavailable")
        return pose

    def path(self, step, commands):
        self.path_checks.append(commands)
        return OperationStatus(Code.OK, "fake exact linear paths and empty destination")

    def confirm(self, step, since, timeout):
        self.confirmations.append((step.target_location, since))
        return replace(self.observation, detection_id="destination-1", item_id=step.item_id,
                       grasp_pose=replace(step.place_pose, observed_at=self.now), valid_until=self.now + timedelta(seconds=5))

    def make(self, **kwargs):
        options = dict(journal=self.journal, resolve_context=self.resolve, transform_pose=self.transform,
                       validate_path=self.path, verify_placement=self.confirm,
                       record_result=self.db.record_item_result, wall_clock=lambda: self.now)
        options.update(kwargs)
        return ItemTransferExecutor(self.driver, self.policy, **options)

    def run_step(self):
        return self.executor.execute(self.step)

    def test_normal_return_checks_grip_arrival_destination_then_records_exact_db_result(self):
        report = self.run_step()
        self.assertTrue(report.status.success, report.status.message)
        self.assertEqual("SUCCESS", report.outcome)
        self.assertEqual("ON_TRAY", self.db.list_items("u1")[0]["status"])
        self.assertEqual(6, self.transport.moves)
        self.assertEqual(["o", "200", "o"], [c[1]["command"] for c in self.transport.calls if c[0] == "gripper_command"])
        self.assertEqual("tray:1", self.confirmations[0][0])
        self.assertGreaterEqual(self.resolve_calls, 3)
        self.assertTrue(report.record_status.success)

    def test_disabled_transfer_policy_does_not_even_query_driver_or_context(self):
        self.policy = TransferPolicy()
        report = self.make().execute(self.step)
        self.assertFalse(report.status.success)
        self.assertEqual([], self.transport.calls)
        self.assertEqual(0, self.resolve_calls)

    def test_missing_any_required_callback_or_journal_blocks_before_services(self):
        for field in ("journal", "resolve_context", "transform_pose", "validate_path", "verify_placement"):
            with self.subTest(field=field):
                report = self.make(**{field: None}).execute(self.step)
                self.assertFalse(report.status.success)
                self.assertEqual([], self.transport.calls)

    def test_default_config_and_offline_cli_remain_disabled_from_other_directory(self):
        self.assertFalse(load_transfer_policy(DEV_ROOT / "item_transfer.json").execution_enabled)
        process = subprocess.run([sys.executable, str(DEV_ROOT / "check_item_transfer.py")], cwd="/tmp",
                                 capture_output=True, text=True, timeout=10)
        self.assertEqual(1, process.returncode, process.stderr)
        report = json.loads(process.stdout)
        self.assertFalse(report["execution_enabled"])
        self.assertEqual(0, report["service_clients_created"])
        self.assertFalse(report["robot_motion_executed"])

    def test_partial_bad_or_excessive_transfer_settings_block_before_services(self):
        for policy in (replace(self.policy, clearance_m=None), replace(self.policy, clearance_m=-1),
                       replace(self.policy, clearance_m=True), replace(self.policy, placement_tolerance_m=float("nan")),
                       replace(self.policy, max_vertical_tilt_degrees=91)):
            with self.subTest(policy=policy):
                self.policy = policy
                self.assertFalse(self.make().execute(self.step).status.success)
                self.assertEqual([], self.transport.calls)

    def test_missing_teaching_connection_or_gripper_settings_cannot_be_bypassed(self):
        original = self.driver.settings
        for settings in (replace(original, enabled=False), replace(original, gripper_enabled=False),
                         replace(original, force_limit_confirmed=False), replace(original, tcp_name=None)):
            self.driver.settings = settings
            self.assertFalse(self.run_step().status.success)
            self.assertEqual([], self.transport.calls)

    def test_expired_occluded_wrong_identity_or_forged_pick_prevents_motion(self):
        contexts = (replace(self.context, observation=replace(self.observation, occluded=True)),
                    replace(self.context, observation=replace(self.observation, valid_until=self.now)),
                    replace(self.context, observation=replace(self.observation, item_id="other")),
                    replace(self.context, observation=replace(self.observation, grasp_pose=replace(self.pick, position=(.3,.2,.2)))),
                    replace(self.context, session=replace(self.session, expires_at=self.now)),
                    replace(self.context, session=replace(self.session, user_id="other")),
                    replace(self.context, item=replace(self.context.item, updated_at="different")))
        for context in contexts:
            with self.subTest(context=context):
                self.context = context
                self.assertFalse(self.run_step().status.success)
                self.assertEqual([], self.transport.mutations())

    def test_closed_drawer_unconfirmed_destination_or_wrong_source_blocks(self):
        original = self.context
        for context in (replace(original, open_drawer_locations=()),
                        replace(original, slot=replace(self.slot, verified_empty=False)),
                        replace(original, source_location="drawer:main:level:2"),
                        replace(original, grasp_profile_confirmed=False), replace(original, close_command="restart")):
            self.context = context
            self.assertFalse(self.run_step().status.success)
            self.assertEqual([], self.transport.mutations())

    def test_wrong_frame_outside_workspace_and_nonvertical_pose_block(self):
        for pick in (replace(self.pick, frame_id="camera_missing_tf"), replace(self.pick, position=(2.,.2,.2)),
                     replace(self.pick, orientation=(0.,0.,0.,1.)), replace(self.pick, orientation=(0.,0.,0.,0.))):
            self.step = replace(self.step, pick_pose=pick)
            self.context = replace(self.context, observation=replace(self.observation, grasp_pose=pick))
            self.assertFalse(self.run_step().status.success)
            self.assertEqual([], self.transport.mutations())

    def test_observation_camera_frame_can_use_explicit_timestamped_tcp_transform(self):
        pick = replace(self.pick, frame_id="fixture_camera")
        self.step = replace(self.step, pick_pose=pick)
        self.context = replace(self.context, observation=replace(self.observation, grasp_pose=pick))
        executor = self.make(transform_pose=lambda pose, base, tcp: replace(pose, frame_id=base))
        self.assertTrue(executor.execute(self.step).status.success)

    def test_path_rejection_before_first_command_never_starts_journal(self):
        report = self.make(validate_path=lambda *args: OperationStatus(Code.POSE_INVALID, "fake collision")).execute(self.step)
        self.assertEqual(Code.POSE_INVALID, report.status.code)
        self.assertFalse(report.started)
        self.assertEqual([], self.transport.mutations())
        self.assertEqual([], self.journal.blockers())

    def test_already_held_item_is_never_automatically_released(self):
        self.transport.grip = True
        self.assertFalse(self.run_step().status.success)
        self.assertEqual([], self.transport.mutations())

    def test_expiry_during_approach_blocks_close_and_leaves_uncertain_result(self):
        original_move = self.driver._move
        def move(command, deadline):
            original_move(command, deadline)
            if self.transport.moves == 2:
                self.now += timedelta(seconds=6)
        self.driver._move = move
        report = self.run_step()
        self.assertEqual("UNKNOWN", report.outcome)
        self.assertEqual(["o"], [c[1]["command"] for c in self.transport.calls if c[0] == "gripper_command"])
        self.assertEqual("UNKNOWN", self.db.list_items("u1")[0]["status"])

    def test_grip_failure_never_lifts_or_releases_and_does_not_retry(self):
        self.transport.grip_never_detected = True
        self.step = replace(self.step, timeout_seconds=.3)
        report = self.run_step()
        self.assertEqual(Code.TIMEOUT, report.status.code)
        self.assertEqual("UNKNOWN", report.outcome)
        self.assertEqual(2, self.transport.moves)
        self.assertEqual(["o", "200"], [c[1]["command"] for c in self.transport.calls if c[0] == "gripper_command"])
        before = list(self.transport.calls)
        self.assertTrue(self.run_step().replayed)
        self.assertFalse(self.executor.execute(replace(self.step, step_id="new", result_event_id="new-event")).status.success)
        self.assertEqual(before, self.transport.calls)

    def test_grip_loss_during_lift_stops_without_auto_restore_or_open(self):
        self.transport.lose_grip_on_pull = True
        report = self.run_step()
        self.assertEqual("UNKNOWN", report.outcome)
        self.assertEqual(3, self.transport.moves)
        self.assertEqual("move_stop", self.transport.mutations()[-1][0])
        self.assertEqual(2, self.transport.commands)

    def test_lost_move_ack_is_not_reissued_even_after_restart(self):
        self.transport.raise_key = "move_line"
        report = self.run_step()
        self.assertEqual("UNKNOWN", report.outcome)
        before = list(self.transport.calls)
        self.restart()
        self.assertTrue(self.run_step().replayed)
        self.assertEqual(before, self.transport.calls)

    def test_open_ack_without_new_destination_confirmation_is_not_success(self):
        report = self.make(verify_placement=lambda *args: None).execute(self.step)
        self.assertEqual("UNKNOWN", report.outcome)
        self.assertFalse(report.status.success)

    def test_wrong_item_at_destination_remains_unknown(self):
        report = self.make(verify_placement=lambda *args: replace(self.confirm(self.step,self.now,1), item_id="other")).execute(self.step)
        self.assertEqual("UNKNOWN", report.outcome)

    def test_wrong_position_at_destination_remains_unknown(self):
        report = self.make(verify_placement=lambda *args: replace(self.confirm(self.step,self.now,1),
            grasp_pose=replace(self.place,position=(.8,.3,.2)))).execute(self.step)
        self.assertEqual("UNKNOWN", report.outcome)

    def test_old_destination_frame_is_rejected(self):
        report = self.make(verify_placement=lambda *args: replace(self.confirm(self.step,self.now,1),
            grasp_pose=replace(self.place,observed_at=self.now-timedelta(seconds=1)))).execute(self.step)
        self.assertEqual("UNKNOWN", report.outcome)

    def test_retreat_failure_is_unknown_until_destination_can_be_observed(self):
        original_move = self.driver._move
        def move(command, deadline):
            if self.transport.commands == 3:
                raise TimeoutError("fake retreat timeout")
            original_move(command, deadline)
        self.driver._move = move
        report = self.run_step()
        self.assertEqual(Code.TIMEOUT, report.status.code)
        self.assertEqual("UNKNOWN", report.item_result.outcome)
        self.assertEqual("UNKNOWN", self.db.list_items("u1")[0]["status"])
        self.assertTrue(self.journal.blockers())

    def restart(self, **kwargs):
        self.journal.close()
        self.journal = TransferJournal(self.journal_dir)
        self.executor = self.make(**kwargs)

    def test_success_is_not_repeated_after_restart_or_db_state_change(self):
        first = self.run_step()
        before = list(self.transport.calls)
        self.restart(resolve_context=lambda s: (_ for _ in ()).throw(AssertionError("must replay before lookup")))
        second = self.run_step()
        self.assertTrue(second.replayed)
        self.assertEqual(first.item_result, second.item_result)
        self.assertEqual(before, self.transport.calls)

    def test_changed_request_or_event_reuse_never_moves_twice(self):
        self.assertTrue(self.run_step().status.success)
        before = list(self.transport.calls)
        report = self.executor.execute(replace(self.step, timeout_seconds=9.))
        self.assertEqual(Code.EVENT_CONFLICT, report.status.code)
        report = self.executor.execute(replace(self.step, step_id="another-step"))
        self.assertEqual(Code.EVENT_CONFLICT, report.status.code)
        self.assertEqual(before, self.transport.calls)

    def test_db_failure_before_save_can_only_retry_record_after_restart(self):
        def fail(**payload): raise OSError("fake DB unavailable")
        self.executor = self.make(record_result=fail)
        report = self.run_step()
        self.assertEqual("SUCCESS", report.outcome)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        before = list(self.transport.calls)
        self.restart()
        self.assertFalse(self.executor.execute(replace(self.step,step_id="next",result_event_id="next-event")).status.success)
        self.assertTrue(self.executor.retry_records().success)
        self.assertTrue(self.executor.retry_records().success)
        self.assertEqual("ON_TRAY",self.db.list_items("u1")[0]["status"])
        self.assertEqual(before,self.transport.calls)
        self.assertTrue(self.run_step().status.success)

    def test_db_ack_lost_after_commit_replays_exact_event_without_duplicate(self):
        calls = []
        def writer(**payload):
            calls.append(payload)
            event = self.db.record_item_result(**payload)
            if len(calls) == 1:
                raise OSError("fake DB ack lost")
            return event
        self.executor = self.make(record_result=writer)
        first = self.run_step()
        self.assertEqual(Code.STORAGE_ERROR, first.status.code)
        before = list(self.transport.calls)
        self.restart(record_result=writer)
        self.assertTrue(self.executor.retry_records().success)
        self.assertEqual(calls[0], calls[1])
        self.assertEqual(before,self.transport.calls)
        import sqlite3
        with sqlite3.connect(self.db.db_path) as db:
            count = db.execute("SELECT COUNT(*) FROM item_events WHERE event_id=?", (first.item_result.event_id,)).fetchone()[0]
        self.assertEqual(1, count)

    def test_empty_or_wrong_db_ack_is_not_treated_as_recorded(self):
        report = self.make(record_result=lambda **payload: None).execute(self.step)
        self.assertEqual("SUCCESS", report.outcome)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        self.assertTrue(self.journal.pending_records())
        before = list(self.transport.calls)
        self.assertTrue(self.executor.retry_records().success)
        self.assertEqual(before, self.transport.calls)

    def test_failure_saving_journal_after_motion_preserves_started_blocker(self):
        def fail(*args, **kwargs):raise OSError("fake disk full")
        self.journal.finish = fail
        report = self.run_step()
        self.assertTrue(report.started)
        self.assertEqual("SUCCESS", report.outcome)
        self.assertEqual(Code.STORAGE_ERROR, report.status.code)
        self.assertTrue(self.journal.blockers())
        before = list(self.transport.calls)
        self.restart()
        self.assertFalse(self.run_step().status.success)
        self.assertEqual(before, self.transport.calls)

    def test_context_adapter_reads_fresh_db_and_rejects_stale_second_return(self):
        def resolver(step):
            return context_from_storage(self.db,self.session,step,self.observation,self.slot,journal=self.journal,
                open_drawer_locations=self.context.open_drawer_locations,close_command="200",
                grasp_profile_confirmed=True,now=self.now)
        self.executor = self.make(resolve_context=resolver)
        self.assertTrue(self.run_step().status.success)
        before = list(self.transport.calls)
        report = self.executor.execute(replace(self.step,step_id="next",result_event_id="next-event"))
        self.assertEqual(Code.STALE_STATE,report.status.code)
        self.assertEqual(before,self.transport.calls)

    def test_failed_auth_context_adapter_does_not_query_db(self):
        class NoDatabaseCalls:
            def list_items(self,*args,**kwargs):raise AssertionError("unauthenticated DB lookup")
        with self.assertRaises(SelectionError):
            context_from_storage(NoDatabaseCalls(),replace(self.session,verified=False),self.step,
                self.observation,self.slot,journal=self.journal,open_drawer_locations=(),close_command="200",
                grasp_profile_confirmed=True,now=self.now)

    def test_transfer_journal_exclusive_lock_and_protected_location(self):
        with self.assertRaises(BlockingIOError):TransferJournal(self.journal_dir)
        with self.assertRaises(ValueError):TransferJournal(DEV_ROOT.parent/".git"/"must_not_exist",create=True)
        with self.assertRaises(ValueError):TransferJournal(REFERENCE/"must_not_exist",create=True)

    def test_crash_started_marker_blocks_same_and_new_requests_after_restart(self):
        from lockerbot_return_selection.item_transfer import _encoded
        key = json.dumps([self.step.session_id,self.step.task_id,self.step.step_id])
        fingerprint = json.dumps(_encoded(self.step),sort_keys=True,allow_nan=False)
        self.journal.begin(key,fingerprint,self.step.result_event_id)
        self.restart()
        self.assertFalse(self.run_step().status.success)
        self.assertFalse(self.executor.execute(replace(self.step,step_id="new")).status.success)
        self.assertEqual([],self.transport.calls)

    def test_store_executes_and_records_on_second_floor(self):
        self.db.register_item("ear-1","u1","이어폰","BELONGING",status="ON_TRAY",location="tray:1",
                              observed_at=self.now-timedelta(minutes=1))
        item = ItemSnapshot.from_record(next(row for row in self.db.list_items("u1") if row["item_id"]=="ear-1"))
        self.step = replace(self.step,operation="STORE_ITEM",item_id="ear-1",source_location="tray:1",
                            target_location="drawer:main:level:2",expected_updated_at=item.updated_at)
        self.context = replace(self.context,item=item,source_location="tray:1",
                               observation=replace(self.observation,item_id="ear-1"),
                               slot=replace(self.slot,location_id=self.step.target_location))
        report = self.run_step()
        self.assertTrue(report.status.success,report.status.message)
        row = next(row for row in self.db.list_items("u1") if row["item_id"]=="ear-1")
        self.assertEqual(("STORED","drawer:main:level:2"),(row["status"],row["location"]))

    def move_temporarily(self):
        self.step = replace(self.step,operation="TEMP_MOVE_ITEM",target_location="buffer:1",result_event_id="")
        self.context = replace(self.context,slot=replace(self.slot,location_id="buffer:1"))
        report = self.run_step()
        self.assertTrue(report.status.success,report.status.message)
        self.assertIsNone(report.item_result)
        return report

    def prepare_restore(self):
        self.step = replace(self.step,operation="RESTORE_ITEM",step_id="restore-1",source_location="buffer:1",
                            target_location="drawer:main:level:1",pick_pose=self.place,place_pose=self.pick)
        self.context = replace(self.context,source_location="buffer:1",
            observation=replace(self.observation,grasp_pose=self.place),
            slot=replace(self.slot,location_id=self.step.target_location,place_pose=self.pick))

    def test_temp_move_then_restart_and_restore_exact_original_pose_without_business_events(self):
        self.move_temporarily()
        self.assertEqual("drawer:main:level:1",self.db.list_items("u1")[0]["location"])
        self.assertIsNotNone(self.journal.temporary("key-1"))
        self.restart()
        self.prepare_restore()
        report = self.run_step()
        self.assertTrue(report.status.success,report.status.message)
        self.assertIsNone(report.item_result)
        self.assertIsNone(self.journal.temporary("key-1"))
        self.assertEqual("STORED",self.db.list_items("u1")[0]["status"])
        self.assertEqual(12,self.transport.moves)

    def test_pending_restoration_blocks_drawer_close_through_combined_entry(self):
        self.move_temporarily()
        goal = self.fixture.fixture.goal(operation="CLOSE_DRAWER")
        before = list(self.transport.calls)
        report = self.executor.execute_static(goal)
        self.assertFalse(report.status.success)
        self.assertEqual(before,self.transport.calls)
        self.prepare_restore()
        self.assertTrue(self.run_step().status.success)
        report = self.executor.execute_static(goal)
        self.assertTrue(report.status.success,report.status.message)

    def test_unknown_item_outcome_blocks_static_moves_and_record_retry_reports_uncertainty(self):
        self.transport.lose_grip_on_pull = True
        self.assertEqual("UNKNOWN",self.run_step().outcome)
        before = list(self.transport.calls)
        self.assertEqual(Code.STATE_UNKNOWN,self.executor.retry_records().code)
        self.assertFalse(self.executor.execute_static(self.fixture.fixture.goal()).status.success)
        self.assertEqual(before,self.transport.calls)

    def test_restore_to_different_pose_is_rejected_without_motion(self):
        self.move_temporarily()
        self.prepare_restore()
        bad = replace(self.pick,position=(.25,.2,.2))
        self.step = replace(self.step,place_pose=bad)
        self.context = replace(self.context,slot=replace(self.context.slot,place_pose=bad))
        before = list(self.transport.calls)
        self.assertEqual(Code.POSE_INVALID,self.run_step().status.code)
        self.assertEqual(before,self.transport.calls)

    def test_temporary_item_can_return_from_buffer_and_is_not_restored(self):
        self.move_temporarily()
        destination = replace(self.place,position=(.7,.3,.2))
        self.step = replace(self.step,operation="RETURN_ITEM",step_id="return-from-buffer",result_event_id="buffer-return",
                            source_location="buffer:1",target_location="tray:1",pick_pose=self.place,place_pose=destination)
        self.context = replace(self.context,source_location="buffer:1",observation=replace(self.observation,grasp_pose=self.place),
                               slot=replace(self.slot,location_id="tray:1",place_pose=destination))
        report = self.run_step()
        self.assertTrue(report.status.success,report.status.message)
        self.assertIsNone(self.journal.temporary("key-1"))
        self.assertEqual("ON_TRAY",self.db.list_items("u1")[0]["status"])

    def test_same_driver_cannot_move_drawer_and_item_concurrently(self):
        self.driver._lock.acquire()
        try:
            self.assertEqual(Code.BUSY,self.run_step().status.code)
            self.assertEqual([],self.transport.calls)
        finally:
            self.driver._lock.release()

    def test_factory_default_and_disabled_gate_precede_node_client_creation(self):
        class NoNodeCalls:
            def __getattr__(self,name):raise AssertionError("must not touch node")
        for kwargs in ({}, {"allow_real_robot":True}):
            with self.subTest(kwargs=kwargs),self.assertRaises(SelectionError):
                connect_item_executor(NoNodeCalls(),self.driver.teaching,self.driver.policy,self.driver.settings,
                                      TransferPolicy(),**kwargs)
        self.assertEqual([],self.transport.calls)

    def test_bad_policy_json_rejected(self):
        for field,value in (("clearance_m",0),("execution_enabled",1),("max_vertical_tilt_degrees",91),
                            ("placement_tolerance_m",float("nan"))):
            data=json.loads((DEV_ROOT/"item_transfer.json").read_text());data[field]=value
            path=self.root/"bad-transfer.json";path.write_text(json.dumps(data))
            with self.subTest(field=field),self.assertRaises(ValueError):load_transfer_policy(path)


HAS_ROS = importlib.util.find_spec("lockerbot_interfaces") is not None


@unittest.skipUnless(HAS_ROS,"ROS 타입 미설치")
class NativeItemTransferTests(unittest.TestCase):
    def setUp(self):
        self.fixture=ItemTransferTests();self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)

    def goal(self):
        from lockerbot_interfaces.action import ExecuteRobotStep
        from lockerbot_return_selection.ros_adapter import _set_time
        goal=ExecuteRobotStep.Goal();step=self.fixture.step
        for name in ("session_id","task_id","step_id","operation","user_id","item_id","source_location",
                     "target_location","result_event_id","expected_updated_at"):
            setattr(goal,name,getattr(step,name))
        for name in ("pick_pose","place_pose"):
            source=getattr(step,name);target=getattr(goal,name)
            target.header.frame_id=source.frame_id;_set_time(target.header.stamp,source.observed_at)
            target.pose.position.x,target.pose.position.y,target.pose.position.z=source.position
            target.pose.orientation.x,target.pose.orientation.y,target.pose.orientation.z,target.pose.orientation.w=source.orientation
        _set_time(goal.observation_valid_until,step.observation_valid_until)
        goal.timeout.sec=10
        return goal

    def test_native_goal_and_result_serialize_without_node_or_driver_connection(self):
        from lockerbot_interfaces.action import ExecuteRobotStep
        from rclpy.serialization import serialize_message,deserialize_message
        goal=deserialize_message(serialize_message(self.goal()),ExecuteRobotStep.Goal)
        self.assertEqual(self.fixture.step,transfer_step_from_goal(goal))
        result=self.fixture.executor.execute_goal(goal)
        result=deserialize_message(serialize_message(result),ExecuteRobotStep.Result)
        self.assertTrue(result.status.success,result.status.message)
        self.assertTrue(result.has_item_result)
        self.assertEqual("SUCCESS",result.item_result.outcome)
        self.assertEqual("RETURN",result.item_result.action)
        self.assertEqual(6,self.fixture.transport.moves)

    def test_native_unknown_result_is_reported_after_grip_failure(self):
        self.fixture.transport.grip_never_detected=True
        goal=self.goal();goal.timeout.sec=0;goal.timeout.nanosec=300_000_000
        result=self.fixture.executor.execute_goal(goal)
        self.assertFalse(result.status.success)
        self.assertTrue(result.has_item_result)
        self.assertEqual("UNKNOWN",result.item_result.outcome)
