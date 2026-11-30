"""Storage preparation never moves an item or records a fictitious STORE event."""

from dataclasses import replace
from datetime import timedelta
import json
from pathlib import Path
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory

from _support import DEV_ROOT, StorageCase
from lockerbot_return_selection import Code, DetectionQuery, Pose, SelectionError, mock_detection
from lockerbot_return_selection.store_planning import PlacementSlot, StoreRequest, plan_storage


class StorePlanningTests(StorageCase):
    def setUp(self):
        super().setUp()
        self.add("key",status="ON_TRAY",location="tray:1")
        self.add("wallet",status="ON_TRAY",location="tray:1")
        self.store_request=StoreRequest("session-1","store-1",("key","wallet"))
        self.slots=tuple(PlacementSlot(slot,f"drawer:main:level:{level}",
            Pose("mock_robot_base",self.now,(x,.1,.15*level),(0.,0.,0.,1.)),True,self.now+timedelta(seconds=5))
            for slot,level,x in (("1-A",1,.2),("1-B",1,.35),("2-A",2,.2)))

    def prepare(self,*,request=None,slots=None,batch=None,session=None,preferred_levels=None):
        request=self.store_request if request is None else request
        query=DetectionQuery(request.session_id,request.task_id,request.source_location,request.item_ids,request.timeout_seconds)
        batch=mock_detection(query,now=self.now) if batch is None else batch
        return plan_storage(self.db,request,self.session if session is None else session,batch,
                            self.slots if slots is None else slots,now=self.now,preferred_levels=preferred_levels)

    def test_two_levels_plan_preserves_versions_without_any_database_change(self):
        before=self.db_path.read_bytes()
        plan=self.prepare(preferred_levels={"key":1,"wallet":2})
        self.assertTrue(plan.ready_for_execution)
        self.assertEqual(["drawer:main:level:1","drawer:main:level:2"],[t.slot.location_id for t in plan.targets])
        steps=plan.planned_steps()
        self.assertEqual(["OPEN_DRAWER","STORE_ITEM","CLOSE_DRAWER"]*2,[s["operation"] for s in steps])
        rows={r["item_id"]:r for r in self.db.list_items("u1")}
        for step in steps:
            if step["operation"]=="STORE_ITEM":
                self.assertEqual(rows[step["item_id"]]["updated_at"],step["expected_updated_at"])
                self.assertEqual("tray:1",step["source_location"])
        self.assertEqual(before,self.db_path.read_bytes())
        self.assertEqual([],self.db.item_history("key"))
        self.assertEqual([],self.db.attendance_history("u1"))

    def test_two_items_on_same_floor_use_distinct_slots(self):
        plan=self.prepare(preferred_levels={"key":1,"wallet":1})
        self.assertTrue(plan.ready_for_execution)
        self.assertEqual({"1-A","1-B"},{t.slot.slot_id for t in plan.targets})
        self.assertEqual(["OPEN_DRAWER","STORE_ITEM","STORE_ITEM","CLOSE_DRAWER"],
                         [s["operation"] for s in plan.planned_steps()])

    def test_explicit_floor_gets_priority_over_default_assignment(self):
        plan=self.prepare(slots=(self.slots[0],self.slots[2]),preferred_levels={"wallet":1})
        self.assertTrue(plan.ready_for_execution)
        locations={t.item.item_id:t.slot.location_id for t in plan.targets}
        self.assertEqual("drawer:main:level:1",locations["wallet"])
        self.assertEqual("drawer:main:level:2",locations["key"])

    def test_insufficient_or_unverified_space_cannot_produce_motion_steps(self):
        for slots in ((self.slots[0],),tuple(replace(s,verified_empty=False) for s in self.slots)):
            with self.subTest(slots=slots):
                plan=self.prepare(slots=slots)
                self.assertEqual(Code.NOT_FOUND,plan.status.code)
                self.assertFalse(plan.ready_for_execution)
                self.assertEqual((),plan.planned_steps())

    def test_requested_floor_is_not_silently_replaced_with_other_floor(self):
        plan=self.prepare(slots=(self.slots[2],),preferred_levels={"key":1,"wallet":1})
        self.assertFalse(plan.ready_for_execution)
        self.assertEqual((),plan.targets)
        self.assertEqual((),plan.planned_steps())

    def test_missing_tray_item_blocks_entire_plan(self):
        q=DetectionQuery("session-1","store-1","tray:1",("key","wallet"),30)
        plan=self.prepare(batch=mock_detection(q,now=self.now,missing_item_ids=("wallet",)))
        self.assertEqual(Code.NOT_FOUND,plan.status.code)
        self.assertEqual(["key"],[t.item.item_id for t in plan.targets])
        self.assertEqual((),plan.planned_steps())

    def test_label_without_individual_identity_is_not_bound_to_database_item(self):
        q=DetectionQuery("session-1","store-1","tray:1",("key","wallet"),30)
        batch=mock_detection(q,now=self.now)
        unknown=replace(batch.items[1],item_id="",label="wallet")
        batch=replace(batch,status=replace(batch.status,code=Code.PARTIAL_FAILURE),
                      items=(batch.items[0],unknown),missing_item_ids=("wallet",))
        plan=self.prepare(batch=batch)
        self.assertFalse(plan.ready_for_execution)
        self.assertEqual(["key"],[t.item.item_id for t in plan.targets])

    def test_invalid_or_stale_pick_pose_blocks_storage(self):
        q=DetectionQuery("session-1","store-1","tray:1",("key","wallet"),30)
        batch=mock_detection(q,now=self.now)
        for observation in (replace(batch.items[0],pose_valid=False),
                            replace(batch.items[0],valid_until=self.now),
                            replace(batch.items[0],grasp_pose=replace(batch.items[0].grasp_pose,
                                observed_at=self.now-timedelta(minutes=2)))):
            with self.subTest(observation=observation):
                plan=self.prepare(batch=replace(batch,items=(observation,batch.items[1])))
                self.assertFalse(plan.ready_for_execution)
                self.assertEqual((),plan.planned_steps())

    def test_invalid_or_expired_place_pose_blocks_storage(self):
        for slot in (replace(self.slots[0],valid_until=self.now),
                     replace(self.slots[0],place_pose=replace(self.slots[0].place_pose,orientation=(0.,0.,0.,0.))),
                     replace(self.slots[0],place_pose=replace(self.slots[0].place_pose,position=(float("nan"),.1,.2)))):
            with self.subTest(slot=slot):
                plan=self.prepare(slots=(slot,self.slots[2]))
                self.assertFalse(plan.ready_for_execution)
                self.assertIn(Code.POSE_INVALID,{i.code for i in plan.issues})
                self.assertEqual((),plan.planned_steps())

    def test_duplicate_slot_identity_or_position_is_rejected(self):
        for duplicate in (self.slots[0],replace(self.slots[0],slot_id="different-id")):
            with self.subTest(duplicate=duplicate),self.assertRaises(SelectionError):
                self.prepare(slots=(self.slots[0],duplicate))

    def test_legacy_drawer_location_is_not_assumed_to_be_floor_two(self):
        with self.assertRaises(SelectionError):
            self.prepare(slots=(replace(self.slots[0],location_id="drawer:2"),))

    def test_foreign_item_is_not_looked_up_or_planned(self):
        self.add("foreign",owner="u2",status="ON_TRAY",location="tray:1")
        before=self.db.list_items("u2")
        plan=self.prepare(request=replace(self.store_request,item_ids=("foreign",)))
        self.assertEqual(Code.NOT_FOUND,plan.status.code)
        self.assertEqual((),plan.targets)
        self.assertEqual(before,self.db.list_items("u2"))

    def test_non_tray_state_and_access_card_are_not_stored_as_belongings(self):
        for item_id,status,location,kind in (("stored","STORED","drawer:main:level:1","BELONGING"),
                ("unknown","UNKNOWN",None,"BELONGING"),("held","WITH_USER","user:u1","BELONGING"),
                ("badge","ON_TRAY","tray:1","ACCESS_CARD"),("other-tray","ON_TRAY","tray:2","BELONGING")):
            self.add(item_id,status=status,location=location,kind=kind)
            plan=self.prepare(request=replace(self.store_request,item_ids=(item_id,)))
            self.assertFalse(plan.ready_for_execution)
            self.assertEqual((),plan.targets)

    def test_pending_restoration_or_position_mismatch_blocks_preparation(self):
        with sqlite3.connect(self.db_path) as db:
            db.execute("CREATE TABLE drawer_physical_positions(item_id TEXT,current_location TEXT,needs_restore INTEGER)")
            db.execute("INSERT INTO drawer_physical_positions VALUES('key','buffer:1',1)")
        plan=self.prepare()
        self.assertFalse(plan.ready_for_execution)
        self.assertIn(Code.STATE_UNKNOWN,{i.code for i in plan.issues})
        self.assertEqual((),plan.planned_steps())

    def test_invalid_requests_are_rejected(self):
        for request in (replace(self.store_request,item_ids=()),replace(self.store_request,item_ids=("key","key")),
                        replace(self.store_request,source_location="user:u1"),replace(self.store_request,timeout_seconds=True)):
            with self.subTest(request=request),self.assertRaises(SelectionError):self.prepare(request=request)
        for preferences in ({"key":True},{"key":3},{"other":1}):
            with self.subTest(preferences=preferences),self.assertRaises(SelectionError):self.prepare(preferred_levels=preferences)

    def test_authentication_is_checked_before_database_lookup(self):
        class NeverRead:
            def list_items(inner,*args,**kwargs):raise AssertionError("invalid session queried DB")
        q=DetectionQuery("session-1","store-1","tray:1",("key","wallet"),30)
        batch=mock_detection(q,now=self.now)
        for session in (replace(self.session,verified=False),replace(self.session,session_id="different"),
                        replace(self.session,expires_at=self.now)):
            with self.subTest(session=session),self.assertRaises(SelectionError):
                plan_storage(NeverRead(),self.store_request,session,batch,self.slots,now=self.now)

    def test_cli_from_other_directory_preserves_read_only_scope(self):
        with TemporaryDirectory(prefix="lockerbot-store-cli-") as directory:
            result=subprocess.run([sys.executable,str(DEV_ROOT/"store_preview.py"),"--scenario","store_two_levels"],
                                  cwd=directory,capture_output=True,text=True,timeout=15)
            self.assertEqual(0,result.returncode,result.stderr)
            data=json.loads(result.stdout)
            self.assertTrue(data["ready_for_execution"])
            self.assertFalse(data["physical_store_executed"])
            self.assertFalse(data["db_changed"])
            self.assertEqual(str(DEV_ROOT/"store_preview_config.json"),data["config_path"])

    def test_json_rejects_unknown_settings_and_duplicate_keys(self):
        sys.path.insert(0,str(DEV_ROOT))
        from store_preview import load_preview_config
        config=json.loads((DEV_ROOT/"store_preview_config.json").read_text())
        config["scenarios"]["store_two_levels"]["ignored_option"]=True
        with TemporaryDirectory(prefix="lockerbot-store-config-") as directory:
            path=Path(directory)/"config.json"
            path.write_text(json.dumps(config))
            with self.assertRaises(ValueError):load_preview_config(path)
            path.write_text('{"schema_version":1,"schema_version":1}')
            with self.assertRaises(ValueError):load_preview_config(path)
