"""Tablet / admin HMI backend: SQLite reads (scope, floors, empty vs unreadable), drawer rules, HTTP limits.

No robot, camera or microphone: frames are synthetic and the lab thread is a fake."""

from datetime import datetime, timedelta, timezone
import hashlib
import http.client
import json
from pathlib import Path
import re
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

import numpy as np

from _support import Storage

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import lab_entry as lab
import lab_web

NAMES = {"jihwan": "유지환", "seungmuk": "강승묵", "soeun": "이소은", "hojin": "소호진"}


def make_records(path, *, empty_floor_2=False):
    """A stand-in for the lab's real records, written through the same code lab_entry uses (open_storage/record_store)."""
    db = Storage(path)
    db.initialize()
    for uid, name in NAMES.items():
        db.register_user(uid, name)
    local = datetime.now().astimezone()

    def attend(uid, kind, days, hour, minute):
        at = (local - timedelta(days=days)).replace(hour=hour, minute=minute, second=0, microsecond=0)
        db.record_attendance(uid, kind, event_id=str(uuid4()), occurred_at=at)

    attend("soeun", "CHECK_IN", 1, 8, 30)
    attend("soeun", "CHECK_OUT", 1, 18, 0)           # yesterday only: status 퇴근, not in today's log
    attend("seungmuk", "CHECK_IN", 0, 8, 52)
    attend("jihwan", "CHECK_IN", 0, 8, 47)
    attend("seungmuk", "GO_OUT", 0, 11, 20)
    attend("hojin", "CHECK_IN", 0, 9, 5)
    attend("hojin", "RETURN", 0, 13, 40)             # RETURN counts as present again
    lab.record_store(db, "jihwan", "car_key", "BELONGING", "drawer:main:level:1")
    lab.record_store(db, "seungmuk", "ear_phone_case", "BELONGING", "drawer:main:level:1")
    lab.record_store(db, "jihwan", "jihwan_card", "ACCESS_CARD", "badge-slot:jihwan")     # card holder, not a drawer
    if not empty_floor_2:
        lab.record_store(db, "hojin", "lip_balm", "BELONGING", "drawer:main:level:2")
        lab.record_store(db, "soeun", "candy_can", "BELONGING", "drawer:legacy")          # no explicit floor: never guessed
    return db


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class RecordsCase(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory(prefix="lockerbot-web-test-")
        self.addCleanup(directory.cleanup)
        self.dir = Path(directory.name)
        self.db = self.dir / "lab.sqlite3"
        make_records(self.db)


class AttendanceTest(RecordsCase):
    def test_status_time_and_today_log_come_from_the_records(self):
        record = lab_web.Panel(self.db).attendance()
        self.assertEqual(record["state"], "ok")
        people = record["people"]
        self.assertEqual({uid: info["status"] for uid, info in people.items()},
                         {"soeun": "off", "seungmuk": "away", "jihwan": "present", "hojin": "present"})
        self.assertEqual(people["jihwan"]["time"], "08:47")
        self.assertEqual(people["hojin"]["time"], "13:40")
        yesterday = datetime.now().astimezone() - timedelta(days=1)
        self.assertEqual(people["soeun"]["time"], f"{yesterday.month}/{yesterday.day} 18:00")
        # newest first, only today's events, names from the users table
        self.assertEqual([(row["t"], row["name"], row["status"]) for row in record["log"]],
                         [("13:40", "소호진", "present"), ("11:20", "강승묵", "away"), ("09:05", "소호진", "present"),
                          ("08:52", "강승묵", "present"), ("08:47", "유지환", "present")])

    def test_snapshot_lists_every_person_and_marks_missing_records(self):
        with TemporaryDirectory() as directory:
            only_one = Path(directory) / "x.sqlite3"
            db = Storage(only_one)
            db.initialize()
            db.register_user("jihwan", "유지환")
            db.record_attendance("jihwan", "CHECK_IN", event_id="e1", occurred_at=datetime.now(timezone.utc))
            snap = lab_web.Panel(only_one).snapshot()
        by_id = {p["id"]: p for p in snap["people"]}
        self.assertEqual(by_id["jihwan"]["status"], "present")
        self.assertEqual([by_id[k]["status"] for k in ("seungmuk", "soeun", "hojin")], ["unknown"] * 3)
        self.assertEqual(snap["records"], "ok")

    def test_missing_and_broken_files_are_reported_not_invented(self):
        missing = lab_web.Panel(self.dir / "none.sqlite3").snapshot()
        self.assertEqual((missing["records"], missing["log"]), ("none", []))
        self.assertEqual({p["status"] for p in missing["people"]}, {"unknown"})
        broken = self.dir / "broken.sqlite3"
        broken.write_bytes(b"this is not a database" * 100)
        self.assertEqual(lab_web.Panel(broken).snapshot()["records"], "error")
        bare = self.dir / "bare.sqlite3"
        sqlite3.connect(bare).close()
        self.assertEqual(lab_web.Panel(bare).snapshot()["records"], "error")


class InventoryTest(RecordsCase):
    def test_floors_map_from_explicit_drawer_locations(self):
        panel = lab_web.Panel(self.db)
        one, two = panel.inventory(1), panel.inventory(2)
        self.assertEqual([(i["owner"], i["item"], i["status"]) for i in one["items"]],
                         [("유지환", "차키", "stored"), ("강승묵", "이어폰 케이스", "stored")])
        self.assertEqual([(i["owner"], i["item"]) for i in two["items"]], [("소호진", "립밤")])
        self.assertEqual((one["state"], two["state"]), ("ok", "ok"))
        self.assertEqual(two["other"], 1)  # drawer:legacy has no level: counted, never put on a floor
        self.assertNotIn("출입증", [i["item"] for f in (one, two) for i in f["items"]])  # the card sits in the badge slot

    def test_unknown_item_is_flagged_on_its_last_confirmed_floor(self):
        db = Storage(self.db)
        row = {r["item_id"]: r for r in db.list_items("hojin")}["hojin_lip_balm"]
        db.record_item_result("hojin", "hojin_lip_balm", "RETURN", outcome="UNKNOWN", target_location="tray:1",
                              event_id=str(uuid4()), occurred_at=datetime.now(timezone.utc),
                              expected_updated_at=row["updated_at"], reason="not seen on the tray")
        items = lab_web.Panel(self.db).inventory(2)["items"]
        self.assertEqual([(i["item"], i["status"]) for i in items], [("립밤", "unknown")])

    def test_items_back_with_their_owner_are_not_listed(self):
        db = Storage(self.db)
        row = {r["item_id"]: r for r in db.list_items("jihwan")}["jihwan_car_key"]
        db.record_item_result("jihwan", "jihwan_car_key", "RETURN", outcome="SUCCESS", target_location="tray:1",
                              event_id=str(uuid4()), occurred_at=datetime.now(timezone.utc),
                              expected_updated_at=row["updated_at"])
        self.assertEqual([i["item"] for i in lab_web.Panel(self.db).inventory(1)["items"]], ["이어폰 케이스"])

    def test_empty_floor_is_not_the_same_as_unreadable(self):
        empty = self.dir / "empty.sqlite3"
        make_records(empty, empty_floor_2=True)
        floor = lab_web.Panel(empty).inventory(2)
        self.assertEqual((floor["state"], floor["items"], floor["other"]), ("ok", [], 0))
        for bad, reason in ((self.dir / "gone.sqlite3", "none"),):
            unreadable = lab_web.Panel(bad).inventory(2)
            self.assertEqual((unreadable["state"], unreadable["reason"]), ("unavailable", reason))
            self.assertNotIn("items", unreadable)
        garbage = self.dir / "garbage.sqlite3"
        garbage.write_bytes(b"\x00" * 4096)
        self.assertEqual(lab_web.Panel(garbage).inventory(2)["reason"], "error")

    def test_location_rule_matches_the_project_location_module(self):
        sys.path.insert(0, str(ROOT / "return_selection_dev"))
        from lockerbot_return_selection.locations import drawer_details

        for location in ("drawer:main:level:1", "drawer:main:level:2", "drawer:a-1:level:2", "drawer:x:level:3", "drawer:main", "badge-slot:jihwan"):
            try:
                expected = drawer_details(location)["drawer_level"]
            except ValueError:
                expected = None
            match = lab_web.DRAWER_LEVEL.fullmatch(location)
            self.assertEqual(int(match.group(1)) if match else None, expected, location)


class AccessScopeTest(RecordsCase):
    def test_reads_do_not_touch_the_file_and_writes_are_refused(self):
        before = digest(self.db)
        panel = lab_web.Panel(self.db)
        panel.attendance(); panel.inventory(1); panel.snapshot()
        with panel.reader() as conn:
            for statement in ("INSERT INTO users VALUES('x','X')", "DELETE FROM items", "UPDATE items SET status='UNKNOWN'",
                              "DROP TABLE items", "PRAGMA query_only=OFF", "ATTACH DATABASE ':memory:' AS other"):
                with self.assertRaises(sqlite3.Error, msg=statement):
                    conn.execute(statement)
        self.assertEqual(digest(self.db), before)
        self.assertEqual([p.name for p in self.dir.iterdir()], ["lab.sqlite3"])  # no journal / wal left behind

    def test_only_the_columns_shown_on_screen_can_be_read(self):
        with lab_web.Panel(self.db).reader() as conn:
            self.assertTrue(conn.execute("SELECT user_id,name FROM users").fetchall())
            self.assertTrue(conn.execute("SELECT item_id,status,location FROM items").fetchall())
            for statement in ("SELECT * FROM item_events", "SELECT event_id FROM attendance_events",
                              "SELECT expected_updated_at FROM item_events", "SELECT last_confirmed_status FROM items"):
                with self.assertRaises(sqlite3.Error, msg=statement):
                    conn.execute(statement).fetchall()


class RuntimeContentTest(RecordsCase):
    def test_missing_records_do_not_populate_the_screen(self):
        real = lab_web.Panel(self.dir / "none.sqlite3", admin=True)
        snap = real.snapshot()
        self.assertEqual(snap["log"], [])
        self.assertEqual({p["status"] for p in snap["people"]}, {"unknown"})
        self.assertEqual(real.inventory(1)["state"], "unavailable")

    def test_demo_script_is_not_served(self):
        with lab_web.serve(lab_web.Panel(self.db), "127.0.0.1", 0) as server:
            self.assertEqual(request(server, "GET", "/demo.js").status, 404)

    def test_static_files_carry_no_embedded_photos(self):
        for path in (ROOT / "scripts/lab_web/static").iterdir():
            self.assertNotIn("base64,", path.read_text(), path.name)
        self.assertFalse([p for p in (ROOT / "scripts/lab_web/portraits").glob("*") if p.suffix in (".png", ".jpg") and
                          subprocess.run(["git", "ls-files", "--error-unmatch", str(p)], cwd=ROOT, capture_output=True).returncode == 0])

    def test_portraits_are_ignored_by_git(self):
        result = subprocess.run(["git", "check-ignore", "scripts/lab_web/portraits/jihwan.jpg"], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(result.stdout.strip(), "scripts/lab_web/portraits/jihwan.jpg")

    def test_admin_screen_code_does_not_use_portraits(self):
        script = (ROOT / "scripts/lab_web/static/ui.js").read_text()
        admin = script[script.index("/* ---------------- locker"):script.index("/* ---------------- speech")]
        self.assertNotIn("portraits", admin)
        self.assertNotIn("badge(", admin)


class DrawerRulesTest(unittest.TestCase):
    def panel(self, **values):
        panel = lab_web.Panel(admin=True)
        panel.update(phase="idle", drawer="idle", **values)
        return panel

    def test_open_close_rules_and_one_at_a_time(self):
        panel = self.panel()
        self.assertTrue(panel.enqueue(1, "open"))
        self.assertEqual(panel.next_input(0)[0], (1, "open"))
        self.assertFalse(panel.enqueue(2, "open"), "second floor while the first is moving")
        self.assertFalse(panel.enqueue(1, "close"), "close before viewing")
        panel.update(drawer="viewing")
        self.assertFalse(panel.enqueue(2, "open"))
        self.assertFalse(panel.enqueue(2, "close"), "close of the wrong floor")
        self.assertTrue(panel.enqueue(1, "close"))
        self.assertEqual(panel.state["drawer"], "closing")

    def test_refused_while_robot_is_busy_disabled_or_invalid(self):
        busy = self.panel()
        busy.update(phase="working")
        self.assertFalse(busy.enqueue(1, "open"))
        waking = self.panel()
        waking.update(phase="waking", drawer="unavailable")
        self.assertFalse(waking.enqueue(1, "open"))
        off = lab_web.Panel(admin=False)
        off.update(phase="idle", drawer="idle")
        self.assertFalse(off.enqueue(1, "open"))
        ok = self.panel()
        for level, action in ((0, "open"), (3, "open"), (True, "open"), (1, "toggle"), ("1", "open")):
            self.assertFalse(ok.enqueue(level, action), (level, action))
        self.assertIsNone(ok.command)

    def test_audio_is_ignored_while_a_drawer_is_being_inspected(self):
        panel = self.panel()
        panel.update(listening="wake")
        panel.receive(b"\0" * lab_web.FRAME_BYTES)
        self.assertEqual(len(panel.frames), 1)
        panel.frames.clear()
        panel.update(drawer="viewing")
        panel.receive(b"\0" * lab_web.FRAME_BYTES)
        self.assertEqual(len(panel.frames), 0)

    def test_video_and_list_are_dropped_when_viewing_ends(self):
        with TemporaryDirectory() as directory:
            db = Path(directory) / "lab.sqlite3"
            make_records(db)
            panel = lab_web.Panel(db, admin=True)
            panel.update(phase="idle", drawer="viewing", level=1)
            panel.publish(np.zeros((360, 640, 3), np.uint8))
            shot = panel.snapshot(admin=True)
            self.assertTrue(shot["camera"])
            self.assertEqual(len(shot["inventory"]["items"]), 2)
            self.assertTrue(panel.enqueue(1, "close"))
            closing = panel.snapshot(admin=True)
            self.assertFalse(closing["camera"])
            self.assertNotIn("inventory", closing)
            self.assertIsNone(panel.image)
            panel.publish(np.zeros((360, 640, 3), np.uint8))  # a late frame must not revive it
            self.assertIsNone(panel.image)
            panel.update(drawer="idle", level=None)
            self.assertEqual(len(panel.images), 0)

    def test_inspect_drawer_follows_the_robot_and_faults_loudly(self):
        panel = self.panel()
        motion, calls = Mock(), []
        motion.drawer.side_effect = lambda level, opening: calls.append(("drawer", level, opening))
        motion.joint.side_effect = lambda name, joints: calls.append(("joint", name))
        restore, fake = Mock(), Mock()
        with patch.object(lab, "drawer_view_pose", return_value={"joints": [0] * 6}), patch.object(lab, "load_teaching", return_value={}), \
                patch.dict(sys.modules, {"track_card_v4": fake}):
            lab.inspect_drawer(panel, motion, Mock(teaching="t"), restore, 2, "open")
            self.assertEqual(panel.state["drawer"], "viewing")
            self.assertEqual(calls, [("drawer", 2, True), ("joint", "2층 서랍 관측 자세")])
            lab.inspect_drawer(panel, motion, Mock(teaching="t"), restore, 2, "close")
            self.assertEqual((panel.state["drawer"], panel.state["level"]), ("idle", None))
            restore.assert_called_once()
            motion.drawer.side_effect = RuntimeError("grip lost")
            with self.assertRaises(RuntimeError):
                lab.inspect_drawer(panel, motion, Mock(teaching="t"), restore, 1, "open")
            self.assertEqual(panel.state["drawer"], "fault")
            fake.stop_if_needed.assert_called_once()
            self.assertFalse(panel.enqueue(1, "open"), "a fault blocks new drawer work until a restart")

    def test_unknown_bin_admin_inspection_exposes_metadata_outline_and_cloud_without_drawer_motion(self):
        with TemporaryDirectory() as directory:
            db = Path(directory) / "lab.sqlite3"
            make_records(db)
            from scripts.lab_unknown_bin_store import UnknownBinStore, unknown_bin_store_path

            store = UnknownBinStore(unknown_bin_store_path(db))
            store.add_item(
                owner_id="jihwan", owner_name="유지환", task="CHECK_IN",
                outline_mm=[[-20.0, -10.0], [20.0, -10.0], [20.0, 10.0], [-20.0, 10.0]],
                cloud_mm=[[0.0, 0.0, 10.0], [10.0, 5.0, 35.0]],
                dimensions_mm=[40.0, 20.0, 35.0],
                grasp_plan={"grip_width_m": 0.025, "open_width_m": 0.045},
            )
            panel = lab_web.Panel(db, admin=True)
            panel.update(phase="idle", drawer="idle")
            self.assertEqual(panel.snapshot(admin=True)["unknown_count"], 1)
            self.assertTrue(panel.enqueue("unknown", "open"))
            self.assertEqual(panel.next_input(0)[0], ("unknown", "open"))

            motion, calls = Mock(), []
            motion.card_calibration = np.eye(4)
            motion.joint.side_effect = lambda name, joints: calls.append(("joint", name))
            restore, fake = Mock(), Mock()
            with patch("scripts.lab_unknown_scan.compute_unknown_bin_camera_view", return_value=([0.] * 6, [1.] * 6)), \
                    patch.dict(sys.modules, {"track_card_v4": fake}):
                lab.inspect_drawer(panel, motion, Mock(calibration="c"), restore, "unknown", "open")
                self.assertEqual(panel.state["drawer"], "viewing")
                self.assertFalse(panel.wants_items())  # unknown bin shows clean top-down RGB
                self.assertEqual(calls, [("joint", "미인증 물체 보관함 상공 카메라 관측 자세")])
                motion.drawer.assert_not_called()
                snap = panel.snapshot(admin=True)
                self.assertEqual(snap["unknown_inventory"]["count"], 1)
                item = snap["unknown_inventory"]["items"][0]
                self.assertEqual(item["owner_name"], "유지환")
                self.assertEqual(len(item["outline_mm"]), 4)
                self.assertEqual(len(item["cloud_mm"]), 2)
                self.assertTrue(panel.enqueue("unknown", "close"))
                lab.inspect_drawer(panel, motion, Mock(calibration="c"), restore, "unknown", "close")
                self.assertEqual((panel.state["drawer"], panel.state["level"]), ("idle", None))
                restore.assert_called_once()
                motion.drawer.assert_not_called()


def request(server, method, path, *, host=None, origin=None, body=None):
    conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
    headers = {"Host": host or f"127.0.0.1:{server.server_port}"}
    if origin:
        headers["Origin"] = origin
    conn.request(method, path, body=body, headers=headers)
    response = conn.getresponse()
    response.body = response.read()
    conn.close()
    return response


class HttpTest(RecordsCase):
    def serve(self, **kwargs):
        panel = lab_web.Panel(self.db, **kwargs)
        return panel, lab_web.serve(panel, "127.0.0.1", 0)

    def test_tablet_gets_only_current_speech_and_releases_wait_on_playback_end(self):
        panel, context = self.serve()
        notice = panel.say("안녕하세요")
        worker = Thread(target=panel.play_speech, args=(notice, b"test mp3"))
        with context as server:
            worker.start()
            try:
                with panel.condition:
                    self.assertTrue(panel.condition.wait_for(lambda: panel.state["speech"], timeout=2))
                speech = json.loads(request(server, "GET", "/api/state").body)["speech"]
                clip = request(server, "GET", speech)
                self.assertEqual((clip.status, clip.getheader("Content-Type"), clip.body), (200, "audio/mpeg", b"test mp3"))
                self.assertTrue(worker.is_alive())
                origin = f"http://127.0.0.1:{server.server_port}"
                self.assertEqual(request(server, "POST", "/api/spoken", origin=origin, body=str(notice)).status, 204)
                worker.join(timeout=2)
                self.assertFalse(worker.is_alive())
                self.assertEqual(request(server, "GET", speech).status, 404)
            finally:
                panel.say("")
                worker.join(timeout=2)

    def test_state_is_split_between_tablet_and_admin(self):
        panel, context = self.serve(admin=True)
        with context as server:
            panel.update(phase="idle", drawer="viewing", level=1)
            tablet = json.loads(request(server, "GET", "/api/state").body)
            admin = json.loads(request(server, "GET", "/api/state?admin=1").body)
        self.assertIn("people", tablet)
        self.assertNotIn("inventory", tablet)
        self.assertNotIn("people", admin)
        self.assertEqual([i["item"] for i in admin["inventory"]["items"]], ["차키", "이어폰 케이스"])

    def test_admin_is_for_the_laptop_only(self):
        panel, context = self.serve(admin=True)
        with context as server:
            self.assertEqual(request(server, "GET", "/admin").status, 200)
            for path in ("/admin", "/api/state?admin=1"):
                self.assertEqual(request(server, "GET", path, host="192.168.0.20:8765").status, 403, path)
            origin = f"http://127.0.0.1:{server.server_port}"
            body = json.dumps({"level": 1, "action": "open"})
            self.assertEqual(request(server, "POST", "/api/drawer", body=body).status, 403, "no Origin")
            self.assertEqual(request(server, "POST", "/api/drawer", body=body, origin="http://evil.example").status, 403)
            self.assertEqual(request(server, "POST", "/api/drawer", body=body, origin="http://192.168.0.20:8765", host="192.168.0.20:8765").status, 403)
            panel.update(phase="idle", drawer="idle")
            self.assertEqual(request(server, "POST", "/api/drawer", body=body, origin=origin).status, 204)
            self.assertEqual(request(server, "POST", "/api/drawer", body=body, origin=origin).status, 409, "already opening")
            self.assertEqual(request(server, "POST", "/api/drawer", body=json.dumps({"level": "1", "action": "open"}), origin=origin).status, 400)

    def test_admin_actions_are_off_unless_enabled(self):
        panel, context = self.serve(admin=False)
        with context as server:
            panel.update(phase="idle", drawer="idle")
            body = json.dumps({"level": 1, "action": "open"})
            self.assertEqual(request(server, "POST", "/api/drawer", body=body, origin=f"http://127.0.0.1:{server.server_port}").status, 409)

    def test_camera_frames_are_scoped_to_their_screen(self):
        panel, context = self.serve(admin=True)
        with context as server:
            panel.update(phase="idle", drawer="viewing", level=2)
            panel.publish(np.full((360, 640, 3), 90, np.uint8))
            key = panel.image[2]
            self.assertEqual(request(server, "GET", f"/api/frame?admin=1&frame={key}").status, 200)
            self.assertEqual(request(server, "GET", f"/api/frame?frame={key}").status, 404, "tablet cannot read the drawer picture")
            self.assertEqual(request(server, "GET", f"/api/frame?admin=1&frame={key}", host="192.168.0.20:8765").status, 403)
            panel.update(drawer="idle", level=None, phase="face")
            self.assertEqual(request(server, "GET", f"/api/frame?admin=1&frame={key}").status, 404)

    def test_portrait_route_serves_only_known_people(self):
        _, context = self.serve()
        with context as server:
            for path in ("/portraits/../ui.js", "/portraits/other.jpg", "/portraits/jihwan.png", "/portraits/%2e%2e/lab_web.py"):
                self.assertEqual(request(server, "GET", path).status, 404, path)
            expected = (ROOT / "scripts/lab_web/portraits/jihwan.jpg").is_file()
            self.assertEqual(request(server, "GET", "/portraits/jihwan.jpg").status, 200 if expected else 404)


class FaceBoxTest(unittest.TestCase):
    def test_korean_names_and_unknown_faces(self):
        panel = lab_web.Panel(admin=False)
        panel.update(phase="face")
        frame = np.zeros((360, 640, 3), np.uint8)
        panel.publish(frame, [{"bbox": (64, 36, 320, 288), "name": "jihwan"}, {"bbox": (0, 0, 10, 10), "name": "unknown"}])
        shot = panel.snapshot()
        self.assertEqual([(b["name"], b["known"]) for b in shot["boxes"]], [("유지환", True), ("확인 중", False)])
        self.assertEqual(shot["boxes"][0]["xyxy"], [.1, .1, .5, .8])
        panel.update(phase="intent")
        self.assertEqual(panel.snapshot()["boxes"], [], "boxes disappear after the face check while the camera stays on")
        self.assertTrue(panel.snapshot()["camera"])

    def test_card_boxes_and_retry_use_the_camera_then_restore_badge_progress(self):
        panel = lab_web.Panel()
        frame = np.zeros((360, 640, 3), np.uint8)
        card = {"box": (64, 36, 320, 288), "label": "jihwan_card"}
        panel.update(phase="card")
        panel.publish(frame, cards=[card])
        panel.publish(frame)
        self.assertEqual(panel.snapshot()["boxes"], [
            {"name": "유지환 출입증", "known": True, "xyxy": [.1, .1, .5, .8]},
        ])
        panel.update(phase="consent")
        self.assertEqual(panel.snapshot()["boxes"], [])
        panel.update(phase="working", step="badge")
        with panel.card_search():
            self.assertEqual(panel.snapshot()["phase"], "card_retry")
            panel.publish(frame, cards=[card])
            self.assertTrue(panel.snapshot()["camera"])
            self.assertEqual(panel.snapshot()["boxes"][0]["name"], "유지환 출입증")
            panel.publish(frame, cards=[])
            self.assertEqual(panel.snapshot()["boxes"], [])
        self.assertEqual(panel.snapshot()["phase"], "working")
        self.assertEqual(panel.snapshot()["step"], "badge")
        self.assertFalse(panel.snapshot()["camera"])


class TabletDialogTest(unittest.TestCase):
    def test_voice_paths_go_through_the_panel(self):
        panel = lab_web.Panel(admin=False)
        args = Mock(web_panel=panel, no_voice=False, typed_input=False)
        dialog = lab.new_dialog(args)
        with (patch.object(panel, "listen", return_value="출근") as listen,
              patch.object(dialog, "render_speech", return_value=b"test mp3") as render,
              patch.object(panel, "play_speech") as play):
            dialog.say("안녕하세요")
            render.assert_called_once_with("안녕하세요")
            play.assert_called_once_with(1, b"test mp3")
            self.assertEqual(panel.state["message"], "안녕하세요")
            self.assertEqual(dialog.hear(5.), "출근")
            listen.assert_called_once_with("reply", 5.)
        silent = lab.new_dialog(Mock(web_panel=panel, no_voice=True, typed_input=False))
        with patch.object(silent, "render_speech") as render:
            silent.say("조용히")
            render.assert_not_called()
        self.assertEqual(panel.state["speech"], "")


if __name__ == "__main__":
    unittest.main()


class AudioSourceTest(unittest.TestCase):
    """--ui-mic: one audio source per run, so the tablet and the laptop microphone never mix."""

    def listening(self, **kwargs):
        panel = lab_web.Panel(**kwargs)
        panel.state["listening"] = "wake"
        panel.state["drawer"] = "idle"
        return panel

    def test_tablet_mode_ignores_local_frames(self):
        panel = self.listening()
        panel.receive(bytes(lab_web.FRAME_BYTES), local=True)
        self.assertFalse(panel.frames)
        panel.receive(bytes(lab_web.FRAME_BYTES))
        self.assertEqual(len(panel.frames), 1)
        self.assertEqual(panel.state["mic"], "tablet")

    def test_local_mode_ignores_tablet_upload(self):
        panel = self.listening(local_mic=True)
        panel.receive(bytes(lab_web.FRAME_BYTES))
        self.assertFalse(panel.frames)
        panel.receive(bytes(lab_web.FRAME_BYTES), local=True)
        self.assertEqual(len(panel.frames), 1)
        self.assertEqual(panel.state["mic"], "local")
