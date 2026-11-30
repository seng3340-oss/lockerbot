"""Kill a worker process and recover in another process, without restoring an executor."""

from pathlib import Path
import json
import os
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from _support import DEV_ROOT, REFERENCE
from lockerbot_return_selection import SimulatedReturnExecutor


WORKER = r'''
import json, os, sys
from pathlib import Path
from datetime import datetime, timedelta, timezone
sys.dont_write_bytecode = True
dev, run, mode = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
sys.path.insert(0, str(dev))
from demo import _storage_class
_storage_class()
from lockerbot_return_selection import (
    AuthenticatedSession, ReturnRequest, RecordFailure, SimulatedReturnExecutor,
    select_from_storage, detection_queries, mock_detection, assess_detection,
)
with SimulatedReturnExecutor(recovery_dir=run) as executor:
    db = executor.storage
    now = datetime.now(timezone.utc)
    db.register_user('u1', '재시작 테스트')
    for item, kind, location in [('badge', 'ACCESS_CARD', 'badge-slot:1'), ('key', 'BELONGING', 'drawer:1')]:
        db.register_item(item, 'u1', item, kind, status='STORED', location=location,
                         observed_at=now-timedelta(minutes=1))
    session = AuthenticatedSession('session', 'u1', now+timedelta(minutes=5), True)
    plan = select_from_storage(db, ReturnRequest('session', 'task', 'CHECK_OUT'), session, now=now)
    checks=[]
    for query in detection_queries(plan):
        checks.append((query, assess_detection(query, mock_detection(query, now=now), now=now)))
    def counts():
        with (run/'actual_returns.json').open('w') as stream:
            json.dump(executor.simulated_return_counts, stream)
            stream.flush()
            os.fsync(stream.fileno())
    def die(code):
        counts()
        os._exit(code)  # Intentionally bypass context cleanup and in-memory caches.
    if mode == 'before_save':
        executor.configure_record_failures((RecordFailure('key', before_save=1),))
    elif mode == 'ack_lost':
        executor.configure_record_failures((RecordFailure('key', after_save=1),))
    elif mode == 'during_transaction':
        original=db._insert
        def insert(conn, table, values):
            original(conn, table, values)
            if table == 'item_events' and values['item_id'] == 'key':
                die(31)
        db._insert=insert
    elif mode == 'after_commit':
        original=executor._journal.recorded
        def recorded(event_id):
            if executor._journal.data['events'][event_id]['intent']['item_id'] == 'key':
                die(32)
            original(event_id)
        executor._journal.recorded=recorded
    elif mode == 'result_unknown':
        original=executor._journal.ready
        def ready(payload):
            if payload['item_id'] == 'key':
                die(33)
            original(payload)
        executor._journal.ready=ready
    executor.execute(plan, checks, now=datetime.now(timezone.utc))
    counts()
    if mode != 'complete':
        os._exit(30)
'''


class RestartRecoveryTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory(prefix="lockerbot-restart-test-")
        self.addCleanup(directory.cleanup)
        self.parent = Path(directory.name)
        self.run = self.parent / "run"

    def start_worker(self, mode):
        result = subprocess.run([sys.executable, "-c", WORKER, str(DEV_ROOT), str(self.run), mode],
                                cwd=self.parent, capture_output=True, text=True, timeout=15)
        expected = {"complete": 0, "during_transaction": 31, "after_commit": 32, "result_unknown": 33}.get(mode, 30)
        self.assertEqual(expected, result.returncode, result.stderr)
        self.assertTrue((self.run / "simulation.sqlite3").is_file())
        self.assertEqual({"badge": 1, "key": 1}, json.loads((self.run / "actual_returns.json").read_text()))

    def recover(self, *, expected=0):
        result = subprocess.run([sys.executable, str(DEV_ROOT / "recover_records.py"), "--run-dir", str(self.run)],
                                cwd=self.parent, capture_output=True, text=True, timeout=15)
        self.assertEqual(expected, result.returncode, result.stderr)
        return json.loads(result.stdout)

    def rows(self):
        with sqlite3.connect((self.run / "simulation.sqlite3").as_uri() + "?mode=ro", uri=True) as db:
            return db.execute("SELECT item_id,event_id,outcome FROM item_events ORDER BY item_id").fetchall()

    def check_recovered_once(self):
        before = json.loads((self.run / "return_results.json").read_text())
        counts = (self.run / "actual_returns.json").read_bytes()
        report = self.recover()
        self.assertEqual("RECORD_RECOVERY_ONLY", report["scope"])
        self.assertTrue(report["record_success"])
        self.assertFalse(report["return_executed"])
        self.assertEqual(0, report["additional_return_count"])
        self.assertEqual({"badge": 1, "key": 1}, report["known_return_result_counts"])
        self.assertEqual(["badge", "key"], [r[0] for r in self.rows()])
        after = json.loads((self.run / "return_results.json").read_text())
        for event_id, entry in before["events"].items():
            self.assertEqual(entry["payload"], after["events"][event_id]["payload"])
        self.assertEqual(counts, (self.run / "actual_returns.json").read_bytes())
        db_bytes = (self.run / "simulation.sqlite3").read_bytes()
        journal_bytes = (self.run / "return_results.json").read_bytes()
        repeated = self.recover()
        self.assertEqual([], repeated["results"])
        self.assertEqual(db_bytes, (self.run / "simulation.sqlite3").read_bytes())
        self.assertEqual(journal_bytes, (self.run / "return_results.json").read_bytes())

    def test_hard_exit_after_failed_save_recovers_from_original_payload(self):
        self.start_worker("before_save")
        self.assertEqual(1, len(self.rows()))
        self.check_recovered_once()

    def test_hard_exit_after_lost_ack_does_not_duplicate_committed_record(self):
        self.start_worker("ack_lost")
        self.assertEqual(2, len(self.rows()))
        self.check_recovered_once()

    def test_killed_sqlite_transaction_is_rolled_back_then_replayed_once(self):
        self.start_worker("during_transaction")
        self.check_recovered_once()

    def test_killed_after_commit_before_journal_ack_uses_existing_event(self):
        self.start_worker("after_commit")
        self.assertEqual(2, len(self.rows()))
        self.check_recovered_once()

    def test_exit_before_result_persistence_is_unknown_and_never_reexecuted(self):
        self.start_worker("result_unknown")
        before = (self.run / "actual_returns.json").read_bytes()
        for _ in range(2):
            report = self.recover(expected=1)
            self.assertEqual("STATE_UNKNOWN", report["status"])
            self.assertFalse(report["record_success"])
            self.assertEqual(1, len(report["uncertain_event_ids"]))
            self.assertEqual(0, report["additional_return_count"])
            self.assertEqual(["badge"], [r[0] for r in self.rows()])
        self.assertEqual(before, (self.run / "actual_returns.json").read_bytes())

    def test_new_return_execution_in_existing_run_folder_is_rejected(self):
        self.start_worker("before_save")
        before = (self.run / "return_results.json").read_bytes()
        result = subprocess.run([sys.executable, str(DEV_ROOT / "demo.py"), "--config", "example_user_config.json",
                                 "--scenario", "key_and_card_home", "--recovery-dir", str(self.run)],
                                cwd=self.parent, capture_output=True, text=True)
        self.assertEqual(2, result.returncode)
        self.assertIn("이미 존재하는 실행 폴더", result.stderr)
        self.assertEqual(before, (self.run / "return_results.json").read_bytes())
        self.assertEqual(1, len(self.rows()))

    def test_recovery_of_fully_acknowledged_run_is_noop(self):
        self.start_worker("complete")
        report = self.recover()
        self.assertEqual([], report["results"])
        self.assertEqual(2, len(self.rows()))

    def test_partial_temporary_json_does_not_replace_valid_result_file(self):
        self.start_worker("before_save")
        (self.run / "return_results.json.tmp").write_text('{"partial":')
        self.check_recovered_once()

    def test_corrupt_journal_or_missing_database_does_not_create_or_reseed(self):
        self.start_worker("before_save")
        journal = self.run / "return_results.json"
        original = journal.read_bytes()
        before = (self.run / "simulation.sqlite3").read_bytes()
        journal.write_text('{"bad":')
        result = subprocess.run([sys.executable, str(DEV_ROOT / "recover_records.py"), "--run-dir", str(self.run)],
                                capture_output=True, text=True)
        self.assertEqual(2, result.returncode)
        self.assertNotIn("Traceback", result.stderr)
        self.assertEqual(before, (self.run / "simulation.sqlite3").read_bytes())
        journal.write_bytes(original)
        (self.run / "simulation.sqlite3").unlink()
        result = subprocess.run([sys.executable, str(DEV_ROOT / "recover_records.py"), "--run-dir", str(self.run)],
                                capture_output=True, text=True)
        self.assertEqual(2, result.returncode)
        self.assertFalse((self.run / "simulation.sqlite3").exists())

    def test_active_executor_lock_prevents_concurrent_recovery(self):
        with SimulatedReturnExecutor(recovery_dir=self.run):
            result = subprocess.run([sys.executable, str(DEV_ROOT / "recover_records.py"), "--run-dir", str(self.run)],
                                    capture_output=True, text=True)
            self.assertEqual(2, result.returncode)
            self.assertIn("진행 중", result.stderr)

    def test_reference_repository_is_never_used_as_recovery_folder(self):
        result = subprocess.run([sys.executable, str(DEV_ROOT / "recover_records.py"), "--run-dir", str(REFERENCE)],
                                capture_output=True, text=True)
        self.assertEqual(2, result.returncode)
        self.assertIn("복구 폴더", result.stderr)


if __name__ == "__main__":
    unittest.main()
