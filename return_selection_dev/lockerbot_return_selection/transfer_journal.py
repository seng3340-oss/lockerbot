"""Small, exclusive, durable item-motion journal. Never opens the business DB."""

import fcntl
import json
from pathlib import Path
import sqlite3
import tempfile


class TransferJournal:
    def __init__(self, directory, *, create=False):
        root = Path(__file__).resolve().parents[1] / "transfer_runs"
        directory = Path(directory).expanduser().resolve()
        from .reference import reference_root
        if directory.is_relative_to(reference_root()) and not directory.is_relative_to(root.resolve()):
            raise ValueError("기준 저장소 내부는 실행 기록 폴더로 사용할 수 없습니다.")
        if root.is_symlink() or ".git" in directory.parts or not any(
                directory != base and directory.is_relative_to(base)
                for base in (root.resolve(), Path(tempfile.gettempdir()).resolve())):
            raise ValueError("실행 기록 폴더는 개발 폴더의 transfer_runs 아래 또는 /tmp 아래에 지정하세요.")
        if create:
            directory.mkdir(parents=True, exist_ok=False)
        if not directory.is_dir():
            raise ValueError("기존 실행 기록 폴더가 없습니다.")
        self.path = directory / "item_transfers.sqlite3"
        lock_path = directory / "transfer.lock"
        if self.path.is_symlink() or lock_path.is_symlink():
            raise ValueError("실행 기록 파일에 심볼릭 링크를 사용할 수 없습니다.")
        self._lock = None
        self.db = None
        try:
            self._lock = lock_path.open("a+b")
            fcntl.flock(self._lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            if not create and not self.path.is_file():
                raise ValueError("기존 물품 실행 기록이 없습니다.")
            self.db = sqlite3.connect(self.path, check_same_thread=False)
            self.db.execute("PRAGMA synchronous=FULL")
            if create:
                with self.db:
                    self.db.execute("CREATE TABLE steps (key TEXT PRIMARY KEY, fingerprint TEXT NOT NULL, "
                                    "event_id TEXT UNIQUE, phase TEXT NOT NULL, report TEXT)")
                    self.db.execute("CREATE TABLE temporary_items (item_id TEXT PRIMARY KEY, data TEXT NOT NULL)")
            # Fail closed for a wrong/corrupt file; never silently recreate it.
            self.db.execute("SELECT key,fingerprint,event_id,phase,report FROM steps LIMIT 1")
            self.db.execute("SELECT item_id,data FROM temporary_items LIMIT 1")
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.db is not None:
            self.db.close()
            self.db = None
        if self._lock is not None:
            self._lock.close()
            self._lock = None

    def lookup(self, key):
        row = self.db.execute("SELECT fingerprint,phase,report FROM steps WHERE key=?", (key,)).fetchone()
        return None if row is None else (row[0], row[1], None if row[2] is None else json.loads(row[2]))

    def blockers(self):
        return self.db.execute("SELECT key FROM steps WHERE phase IN ('STARTED','READY','UNCERTAIN')").fetchall()

    def begin(self, key, fingerprint, event_id):
        with self.db:
            self.db.execute("INSERT INTO steps VALUES (?,?,?,'STARTED',NULL)", (key, fingerprint, event_id or None))

    def has_event(self, event_id):
        return bool(event_id and self.db.execute("SELECT 1 FROM steps WHERE event_id=?", (event_id,)).fetchone())

    def temporary(self, item_id):
        row = self.db.execute("SELECT data FROM temporary_items WHERE item_id=?", (item_id,)).fetchone()
        return None if row is None else json.loads(row[0])

    def pending_restorations(self):
        """The task manager must consult this before closing a drawer/task."""
        return tuple(json.loads(row[0]) for row in self.db.execute("SELECT data FROM temporary_items ORDER BY item_id"))

    def finish(self, key, report, *, temporary=None, remove_item=None):
        # Physical uncertainty remains a global motion blocker, even after DB ack.
        phase = ("UNCERTAIN" if report["outcome"] == "UNKNOWN" or report["code"] != 0 else
                 "READY" if report["item_result"] is not None else "DONE")
        with self.db:
            self.db.execute("UPDATE steps SET phase=?,report=? WHERE key=?",
                            (phase, json.dumps(report, allow_nan=False), key))
            if temporary is not None:
                self.db.execute("INSERT INTO temporary_items VALUES (?,?)",
                                (temporary["item_id"], json.dumps(temporary, allow_nan=False)))
            if remove_item is not None:
                self.db.execute("DELETE FROM temporary_items WHERE item_id=?", (remove_item,))

    def pending_records(self):
        rows = self.db.execute("SELECT key,report FROM steps WHERE report IS NOT NULL AND phase IN ('READY','UNCERTAIN')")
        return [(key, json.loads(value)) for key, value in rows
                if json.loads(value)["item_result"] is not None and not json.loads(value)["recorded"]]

    def finish_static(self, key, status, *, started):
        """Persist static action results too; interrupted STARTED stays blocked."""
        report = dict(code=int(status.code), message=status.message,
                      outcome="UNKNOWN" if started and not status.success else None,
                      item_result=None, recorded=False)
        phase = "UNCERTAIN" if started and not status.success else "DONE"
        with self.db:
            self.db.execute("UPDATE steps SET phase=?,report=? WHERE key=?",
                            (phase, json.dumps(report, allow_nan=False), key))

    def recorded(self, key):
        with self.db:
            row = self.db.execute("SELECT phase,report FROM steps WHERE key=?", (key,)).fetchone()
            report = json.loads(row[1])
            report["recorded"] = True
            phase = "DONE" if row[0] == "READY" else row[0]
            self.db.execute("UPDATE steps SET phase=?,report=? WHERE key=?", (phase, json.dumps(report), key))
