"""Load local code and the read-only reference without installing either."""

from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.dont_write_bytecode = True
DEV_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DEV_ROOT))
from lockerbot_return_selection.reference import reference_root
REFERENCE = reference_root(DEV_ROOT)
sys.path.insert(0, str(REFERENCE / "ws_cobot2/src/lockerbot_storage"))

from lockerbot_storage import Storage
from lockerbot_return_selection import AuthenticatedSession, ReturnRequest, select_from_storage


class StorageCase(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory(prefix="lockerbot-return-test-")
        self.addCleanup(directory.cleanup)
        self.db_path = Path(directory.name) / "records.sqlite3"
        self.db = Storage(self.db_path)
        self.db.initialize()
        self.db.register_user("u1", "강승묵")
        self.db.register_user("u2", "다른 사용자")
        self.now = datetime(2026, 11, 29, 4, 0, 0, 123456, tzinfo=timezone.utc)
        self.session = AuthenticatedSession("session-1", "u1", self.now + timedelta(minutes=5), True)
        self.request = ReturnRequest("session-1", "task-1", "GO_OUT")

    def add(self, item_id="key-1", *, kind="BELONGING", status="STORED",
            location="drawer:1", owner="u1"):
        self.db.register_item(item_id, owner, "차키" if kind == "BELONGING" else "출입증",
                              kind, status=status,
                              location=None if status == "UNKNOWN" else location,
                              observed_at=self.now - timedelta(minutes=1))

    def plan(self, **changes):
        return select_from_storage(self.db, replace(self.request, **changes),
                                   self.session, now=self.now)
