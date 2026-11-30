"""One durable JSON journal plus the existing simulation DB; recovery only writes records."""

from collections import Counter
from contextlib import closing
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import sqlite3
import tempfile


DEV_ROOT = Path(__file__).resolve().parents[1]
PAYLOAD_FIELDS = {"event_id", "user_id", "item_id", "action", "outcome", "target_location",
                  "occurred_at", "expected_updated_at", "reason"}


class RecoveryStore:
    """Keep a single-process lock for the lifetime of execution or recovery.

    STARTED means the final outcome is not known. READY contains an immutable
    result to record. RECORDED means the DB acknowledged that exact result.
    """

    def __init__(self, run_dir, *, create=False):
        self.run_dir = Path(run_dir).expanduser().resolve()
        recovery_root = DEV_ROOT / "recovery_runs"
        from .reference import reference_root
        reference = reference_root()
        if self.run_dir.is_relative_to(reference) and not self.run_dir.is_relative_to(recovery_root.resolve()):
            raise ValueError("기준 저장소 내부는 복구 폴더로 사용할 수 없습니다. 개발 폴더의 recovery_runs 또는 별도 /tmp 폴더를 사용하세요.")
        if recovery_root.is_symlink():
            raise ValueError("recovery_runs 폴더에 심볼릭 링크를 사용할 수 없습니다.")
        allowed = (recovery_root.resolve(), Path(tempfile.gettempdir()).resolve())
        if not any(self.run_dir != base and self.run_dir.is_relative_to(base) for base in allowed):
            raise ValueError("복구 폴더는 return_selection_dev/recovery_runs 아래 또는 /tmp 아래에 지정하세요.")
        if ".git" in self.run_dir.parts:
            raise ValueError("Git 경로는 복구 폴더로 사용할 수 없습니다.")
        self.db_path = self.run_dir / "simulation.sqlite3"
        self.journal_path = self.run_dir / "return_results.json"
        self._lock = None
        if create:
            try:
                self.run_dir.mkdir(parents=True, exist_ok=False)
            except FileExistsError as exc:
                raise ValueError("이미 존재하는 실행 폴더입니다. 새 반환을 실행하지 말고 recover_records.py로 복구하세요.") from exc
        elif not self.journal_path.is_file():
            raise ValueError("복구 결과 파일이 없습니다. 기존 실행 폴더를 확인하세요.")
        for name in ("simulation.sqlite3", "return_results.json", "return_results.json.tmp", "run.lock"):
            if (self.run_dir / name).is_symlink():
                raise ValueError("복구 파일에 심볼릭 링크를 사용할 수 없습니다.")
        try:
            self._lock = (self.run_dir / "run.lock").open("a+b")
            try:
                fcntl.flock(self._lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError("해당 폴더에서 실행 또는 복구가 진행 중입니다.") from exc
            if create:
                self.data = {"version": 1, "simulation_only": True, "events": {}}
                self._save()
            else:
                self.data = json.loads(self.journal_path.read_text(encoding="utf-8"))
                self._validate()
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        if self._lock is not None:
            self._lock.close()
            self._lock = None

    def _save(self):
        # Replace atomically; a crash leaves either the old or the complete new JSON.
        temporary = self.journal_path.with_suffix(".json.tmp")
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(self.data, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, self.journal_path)
        descriptor = os.open(self.run_dir, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)

    def _validate(self):
        if (not isinstance(self.data, dict) or type(self.data.get("version")) is not int or self.data.get("version") != 1
                or self.data.get("simulation_only") is not True or not isinstance(self.data.get("events"), dict)):
            raise ValueError("지원하지 않는 복구 결과 파일입니다.")
        for event_id, entry in self.data["events"].items():
            if not isinstance(entry, dict) or entry.get("phase") not in ("STARTED", "READY", "RECORDED"):
                raise ValueError("잘못된 복구 결과 단계입니다.")
            intent = entry.get("intent")
            if (not isinstance(intent, dict) or set(intent) != {"event_id", "user_id", "item_id", "task_id"}
                    or intent.get("event_id") != event_id
                    or any(not isinstance(v, str) or not v.strip() for v in intent.values())):
                raise ValueError("복구 이벤트 식별자가 일치하지 않습니다.")
            payload = entry.get("payload")
            if entry["phase"] == "STARTED":
                if payload is not None:
                    raise ValueError("실행 중 표식에 확정 결과가 포함되어 있습니다.")
                continue
            if (not isinstance(payload, dict) or set(payload) != PAYLOAD_FIELDS or payload["action"] != "RETURN"
                    or any(not isinstance(v, str) for v in payload.values())
                    or payload["outcome"] not in ("SUCCESS", "FAILED_UNCHANGED", "UNKNOWN")
                    or any(payload[key] != intent.get(key) for key in ("event_id", "user_id", "item_id"))):
                raise ValueError("복구 원본 결과가 손상되었거나 식별자가 다릅니다.")
            if datetime.fromisoformat(payload["occurred_at"]).utcoffset() is None:
                raise ValueError("복구 사건 시각에 시간대가 없습니다.")

    def begin(self, *, event_id, user_id, item_id, task_id):
        if event_id in self.data["events"]:
            raise ValueError("이미 시작한 반환 이벤트입니다. 재시작 후에는 기록 복구만 수행하세요.")
        self.data["events"][event_id] = {
            "phase": "STARTED", "intent": dict(event_id=event_id, user_id=user_id, item_id=item_id, task_id=task_id),
            "payload": None,
        }
        self._save()  # Must complete before the simulated return starts.

    def ready(self, payload):
        encoded = dict(payload)
        encoded["occurred_at"] = payload["occurred_at"].isoformat(timespec="microseconds")
        entry = self.data["events"][payload["event_id"]]
        if entry["payload"] is not None:
            if entry["payload"] != encoded:
                raise ValueError("보존한 원본 반환 결과를 변경할 수 없습니다.")
            return
        entry["payload"], entry["phase"] = encoded, "READY"
        self._save()  # Save the outcome before attempting the business DB write.

    def recorded(self, event_id):
        entry = self.data["events"][event_id]
        if entry["phase"] != "RECORDED":
            entry["phase"] = "RECORDED"
            self._save()

    def summary(self):
        entries = self.data["events"]
        return {"run_dir": str(self.run_dir), "journal_path": str(self.journal_path),
                "pending_event_ids": [i for i, e in entries.items() if e["phase"] == "READY"],
                "uncertain_event_ids": [i for i, e in entries.items() if e["phase"] == "STARTED"],
                "recorded_event_ids": [i for i, e in entries.items() if e["phase"] == "RECORDED"],
                "known_return_result_counts": dict(Counter(e["intent"]["item_id"] for e in entries.values()
                                                           if e["payload"] is not None))}

    def recover_records(self):
        """No executor, observation, movement retry, DB creation or reseeding."""
        from lockerbot_storage import Storage, StorageError

        if not self.db_path.is_file() or self.db_path.is_symlink():
            raise ValueError("기존 복구용 DB가 없습니다. 새 DB를 생성하지 않습니다.")
        db, results = Storage(self.db_path), []
        for event_id, entry in self.data["events"].items():
            if entry["phase"] != "READY":
                continue
            payload = dict(entry["payload"])
            payload["occurred_at"] = datetime.fromisoformat(payload["occurred_at"])
            try:
                db.record_item_result(**payload)
                with closing(sqlite3.connect(self.db_path)) as connection, connection:
                    if connection.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='drawer_physical_positions'").fetchone():
                        if payload["outcome"] != "FAILED_UNCHANGED":
                            connection.execute("UPDATE drawer_physical_positions SET current_location=?,drawer_level=NULL,pose_json=NULL WHERE item_id=?",
                                               (payload["target_location"] if payload["outcome"] == "SUCCESS" else None, payload["item_id"]))
                            if payload["outcome"] == "SUCCESS":
                                connection.execute("UPDATE drawer_physical_positions SET needs_restore=0,restore_location=NULL,restore_pose_json=NULL WHERE item_id=?",
                                                   (payload["item_id"],))
                self.recorded(event_id)
                results.append({"event_id": event_id, "record_success": True, "code": "OK"})
            except (StorageError, sqlite3.Error) as exc:
                results.append({"event_id": event_id, "record_success": False,
                                "code": type(exc).__name__, "message": str(exc)})
        summary = self.summary()
        with closing(sqlite3.connect(self.db_path)) as connection:
            has_positions = connection.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='drawer_physical_positions'").fetchone()
            restore_required = ([r[0] for r in connection.execute("SELECT item_id FROM drawer_physical_positions WHERE needs_restore=1 ORDER BY item_id")]
                                if has_positions else [])
        status = ("STATE_UNKNOWN" if summary["uncertain_event_ids"] or restore_required else
                  "STORAGE_ERROR" if summary["pending_event_ids"] else "OK")
        return {"scope": "RECORD_RECOVERY_ONLY", "status": status, "record_success": status == "OK",
                "return_executed": False, "additional_return_count": 0,
                "results": results, "restore_required_item_ids": restore_required, **summary}
