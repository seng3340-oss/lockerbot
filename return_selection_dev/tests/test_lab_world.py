"""lab_world (ARRIVAL from the DB) and lab_voice_worker's cascaded interpreter; no robot, mic or network."""
import importlib.util
import io
from contextlib import redirect_stderr
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
for package in ("lockerbot_world", "lockerbot_storage"):
    sys.path.insert(0, str(ROOT / "ws_cobot2" / "src" / package))

HAS_RDFLIB = importlib.util.find_spec("rdflib") is not None


@unittest.skipUnless(HAS_RDFLIB, "rdflib not installed (scripts/requirements-lab.txt)")
class ArrivalFromWorldTests(unittest.TestCase):
    def setUp(self):
        from lockerbot_world.demo_db import seed
        import lab_world
        self.lab_world = lab_world
        self.tmp = tempfile.TemporaryDirectory()
        self.db = seed(Path(self.tmp.name) / "lab.sqlite3")      # soeun AT_WORK, hojin OFF_DUTY

    def tearDown(self):
        self.tmp.cleanup()

    def test_off_duty_means_check_in_and_unknown_user_too(self):
        self.assertEqual("CHECK_IN", self.lab_world.arrival_task("hojin", self.db))
        self.assertEqual("CHECK_IN", self.lab_world.arrival_task("newcomer", self.db))

    def test_outside_means_resume(self):
        from datetime import datetime, timezone
        from lockerbot_storage import Storage
        Storage(self.db).record_attendance("soeun", "GO_OUT", event_id="t-go-out",
                                           occurred_at=datetime.now(timezone.utc))
        self.assertEqual("RESUME", self.lab_world.arrival_task("soeun", self.db))

    def test_already_at_work_cannot_be_resolved(self):
        self.assertIsNone(self.lab_world.arrival_task("soeun", self.db))

    def test_missing_db_is_treated_as_first_visit(self):
        self.assertEqual("CHECK_IN", self.lab_world.arrival_task("soeun", Path(self.tmp.name) / "none.sqlite3"))

    def test_answer_query_groups_stored_locations_naturally(self):
        reply = self.lab_world.answer_query("soeun", self.db, "STORED_LIST")
        self.assertNotIn("(", reply)
        self.assertIn("보관 중이에요.", reply)
        self.assertEqual("차키는 현재 보관 중이 아니에요.",
                         self.lab_world.answer_query("hojin", self.db, "ITEM_LOCATION", ["car_key"]))

    def test_answer_query_handles_real_db_item_names_badge_slot_and_tray_items(self):
        from datetime import datetime, timedelta, timezone
        from lockerbot_storage import Storage
        db_real = Path(self.tmp.name) / "real.sqlite3"
        storage = Storage(db_real)
        storage.initialize()
        storage.register_user("jihwan", "유지환")
        now = datetime.now(timezone.utc)
        storage.record_attendance("jihwan", "CHECK_IN", event_id="ev-in", occurred_at=now)
        for item_id, name, kind in (
            ("jihwan_card", "jihwan_card", "ACCESS_CARD"),
            ("jihwan_lip_balm", "lip_balm", "BELONGING"),
            ("jihwan_ear_phone_case", "ear_phone_case", "BELONGING"),
            ("jihwan_candy_can", "candy_can", "BELONGING"),
        ):
            storage.register_item(item_id, "jihwan", name, kind)
        rows = {r["item_id"]: r for r in storage.list_items("jihwan")}
        later = datetime.now(timezone.utc) + timedelta(seconds=1)
        storage.record_item_result("jihwan", "jihwan_card", "STORE", outcome="SUCCESS",
                                   target_location="badge-slot:jihwan", event_id="e1", occurred_at=later,
                                   expected_updated_at=rows["jihwan_card"]["updated_at"])
        storage.record_item_result("jihwan", "jihwan_lip_balm", "STORE", outcome="SUCCESS",
                                   target_location="drawer:main:level:1", event_id="e2", occurred_at=later,
                                   expected_updated_at=rows["jihwan_lip_balm"]["updated_at"])
        storage.record_item_result("jihwan", "jihwan_ear_phone_case", "STORE", outcome="SUCCESS",
                                   target_location="drawer:main:level:2", event_id="e3", occurred_at=later,
                                   expected_updated_at=rows["jihwan_ear_phone_case"]["updated_at"])
        storage.record_item_result("jihwan", "jihwan_candy_can", "RETURN", outcome="SUCCESS",
                                   target_location="tray:1", event_id="e4", occurred_at=later,
                                   expected_updated_at=rows["jihwan_candy_can"]["updated_at"])

        # Even if query_type defaults to STORED_LIST, explicit query_items is still honored.
        self.assertEqual(
            "립밤은 1층 서랍에 있고, 이어폰은 2층 서랍에 보관 중이에요.",
            self.lab_world.answer_query("jihwan", db_real, "STORED_LIST", ["lip", "earphone"]),
        )
        self.assertEqual(
            "사탕캔은 현재 반환 트레이에 놓여 있어요.",
            self.lab_world.answer_query("jihwan", db_real, "ITEM_LOCATION", ["candy_can"]),
        )
        self.assertEqual(
            "출입증은 출입증 수납함에 있고, 립밤은 1층 서랍에, 이어폰은 2층 서랍에 보관 중이에요.",
            self.lab_world.answer_query("jihwan", db_real, "STORED_LIST"),
        )


class WorkerCascadeTests(unittest.TestCase):
    def setUp(self):
        import lab_voice_worker
        self.worker = lab_voice_worker

    def interpret(self, transcript, pending=None):
        with redirect_stderr(io.StringIO()) as err, patch.dict("os.environ", {"OPENAI_API_KEY": ""}), \
                patch.object(self.worker, "ENV_FILE", Path("/nonexistent/.env")):
            return self.worker.interpret({"transcript": transcript, "pending_offer": pending}), err.getvalue()

    def test_plain_sentences_are_answered_by_rules_without_gpt(self):
        parsed, log = self.interpret("퇴근할게요")
        self.assertEqual("CHECK_OUT", parsed["intent"])
        self.assertEqual("rules", parsed["_nlu"]["stage"])
        self.assertIn("GPT 토큰 0+0", log)

    def test_consent_answer_uses_the_pending_question(self):
        import lab_dialog
        self.assertEqual("YES", self.interpret("네 가져가세요", lab_dialog.CONSENT_QUESTION)[0]["intent"])
        self.assertEqual("NO", self.interpret("아니요", lab_dialog.CONSENT_QUESTION)[0]["intent"])

    def test_bare_yes_without_a_question_is_unknown(self):
        self.assertEqual("UNKNOWN", self.interpret("네")[0]["intent"])

    def test_without_a_key_hard_sentences_fall_back_instead_of_failing(self):
        parsed, log = self.interpret("이어폰 주고 립밤은 주지 마")
        self.assertIn("fallback", parsed["_nlu"]["stage"])
        self.assertIn("OPENAI_API_KEY", log)


if __name__ == "__main__":
    unittest.main()
