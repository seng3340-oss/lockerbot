"""Local persistence only: callers confirm business events and physical outcomes."""

from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
import json
import math
import sqlite3


SCHEMA_VERSION = 1
APPLICATION_ID = 0x4C424F54  # LBOT; distinguish the unverified draft's unrelated v1.

SCHEMA = """
CREATE TABLE users (
    user_id TEXT NOT NULL PRIMARY KEY CHECK(length(trim(user_id)) > 0),
    name TEXT NOT NULL CHECK(length(trim(name)) > 0)
);
CREATE TABLE attendance_events (
    event_id TEXT NOT NULL PRIMARY KEY CHECK(length(trim(event_id)) > 0),
    user_id TEXT NOT NULL REFERENCES users(user_id),
    event_type TEXT NOT NULL CHECK(event_type IN
        ('CHECK_IN', 'GO_OUT', 'RETURN', 'CHECK_OUT')),
    occurred_at TEXT NOT NULL
);
CREATE INDEX attendance_by_user ON attendance_events(user_id, occurred_at);
CREATE TABLE items (
    item_id TEXT NOT NULL PRIMARY KEY CHECK(length(trim(item_id)) > 0),
    owner_id TEXT NOT NULL REFERENCES users(user_id),
    name TEXT NOT NULL CHECK(length(trim(name)) > 0),
    kind TEXT NOT NULL CHECK(kind IN ('BELONGING', 'ACCESS_CARD')),
    status TEXT NOT NULL CHECK(status IN ('WITH_USER', 'STORED', 'ON_TRAY', 'UNKNOWN')),
    location TEXT,
    updated_at TEXT NOT NULL,
    last_confirmed_status TEXT CHECK(last_confirmed_status IN
        ('WITH_USER', 'STORED', 'ON_TRAY')),
    last_confirmed_location TEXT,
    last_confirmed_at TEXT,
    UNIQUE(item_id, owner_id),
    CHECK((status = 'UNKNOWN' AND location IS NULL) OR
          (status != 'UNKNOWN' AND location IS NOT NULL AND length(trim(location)) > 0)),
    CHECK((last_confirmed_status IS NULL AND last_confirmed_location IS NULL
           AND last_confirmed_at IS NULL) OR
          (last_confirmed_status IS NOT NULL AND last_confirmed_location IS NOT NULL
           AND length(trim(last_confirmed_location)) > 0 AND last_confirmed_at IS NOT NULL)),
    CHECK(status = 'UNKNOWN' OR
          (last_confirmed_status IS NOT NULL AND status = last_confirmed_status
           AND location = last_confirmed_location AND updated_at = last_confirmed_at))
);
CREATE INDEX items_by_owner ON items(owner_id, status);
CREATE TABLE item_events (
    event_id TEXT NOT NULL PRIMARY KEY CHECK(length(trim(event_id)) > 0),
    user_id TEXT NOT NULL REFERENCES users(user_id),
    item_id TEXT NOT NULL,
    action TEXT NOT NULL CHECK(action IN ('STORE', 'RETURN')),
    outcome TEXT NOT NULL CHECK(outcome IN ('SUCCESS', 'FAILED_UNCHANGED', 'UNKNOWN')),
    expected_updated_at TEXT NOT NULL,
    previous_status TEXT NOT NULL CHECK(previous_status IN
        ('WITH_USER', 'STORED', 'ON_TRAY', 'UNKNOWN')),
    resulting_status TEXT NOT NULL CHECK(resulting_status IN
        ('WITH_USER', 'STORED', 'ON_TRAY', 'UNKNOWN')),
    previous_location TEXT,
    resulting_location TEXT,
    target_location TEXT NOT NULL CHECK(length(trim(target_location)) > 0),
    occurred_at TEXT NOT NULL,
    reason TEXT NOT NULL,
    FOREIGN KEY(item_id, user_id) REFERENCES items(item_id, owner_id),
    CHECK((previous_status = 'UNKNOWN' AND previous_location IS NULL) OR
          (previous_status != 'UNKNOWN' AND previous_location IS NOT NULL
           AND length(trim(previous_location)) > 0)),
    CHECK((resulting_status = 'UNKNOWN' AND resulting_location IS NULL) OR
          (resulting_status != 'UNKNOWN' AND resulting_location IS NOT NULL
           AND length(trim(resulting_location)) > 0)),
    CHECK(outcome = 'SUCCESS' OR length(trim(reason)) > 0),
    CHECK((outcome = 'SUCCESS' AND resulting_location = target_location AND
           ((action = 'STORE' AND resulting_status = 'STORED') OR
            (action = 'RETURN' AND resulting_status = 'ON_TRAY'))) OR
          (outcome = 'FAILED_UNCHANGED' AND resulting_status = previous_status
           AND resulting_location IS previous_location) OR
          (outcome = 'UNKNOWN' AND resulting_status = 'UNKNOWN'
           AND resulting_location IS NULL))
);
CREATE INDEX events_by_item ON item_events(item_id, occurred_at);
"""


class StorageError(Exception):
    """Base for storage business/precondition errors (SQL errors stay sqlite3 errors)."""


class SchemaVersionError(StorageError):
    """Explicit initialization or a compatible database is required."""


class EventConflictError(StorageError):
    """An event ID was already used for different content or another event family."""


class UnknownReferenceError(StorageError):
    """The user or individual item is not registered."""


class OwnershipError(StorageError):
    """The item does not belong to the supplied user."""


class StaleStateError(StorageError):
    """The observed state changed, or the result predates state/latest history."""


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{field}: nonempty string required")
    return value


def _time(value):
    if not isinstance(value, datetime) or value.utcoffset() is None:
        raise ValueError("timezone-aware datetime required")
    return value.astimezone(timezone.utc).isoformat(timespec="microseconds")


def _choice(value, choices, field):
    if value not in choices:
        raise ValueError(f"{field}: expected one of {choices}")


class Storage:
    """One short-lived connection per call; no I/O at import or construction.

    Default: ~/.local/share/lockerbot/records.sqlite3. Pass a separate path for
    tests/examples. Call initialize() explicitly before any other operation.
    """

    def __init__(self, db_path=None):
        if db_path is None:
            db_path = Path.home() / ".local/share/lockerbot/records.sqlite3"
        if str(db_path) == ":memory:":
            raise ValueError("file path required: each call opens a new connection")
        self.db_path = Path(db_path).expanduser().absolute()

    @contextmanager
    def _connection(self, *, write=False, initialize=False):
        # mode=rw prevents accidental creation by ordinary writes/queries.
        uri = self.db_path.as_uri() + ("?mode=rwc" if initialize else "?mode=rw")
        conn = sqlite3.connect(uri, uri=True, timeout=10, isolation_level=None)
        conn.row_factory = sqlite3.Row
        try:
            conn.execute("PRAGMA foreign_keys = ON")
            if write:
                # Serialize duplicate lookup + state validation + state/history write.
                conn.execute("BEGIN IMMEDIATE")
            if not initialize:
                self._check_version(conn)
            yield conn
            if write:
                conn.commit()
        except BaseException:
            conn.rollback()
            raise
        finally:
            conn.close()

    @staticmethod
    def _check_version(conn):
        version = conn.execute("PRAGMA user_version").fetchone()[0]
        if version != SCHEMA_VERSION:
            raise SchemaVersionError(f"schema version {version}; supported: {SCHEMA_VERSION}")
        if conn.execute("PRAGMA application_id").fetchone()[0] != APPLICATION_ID:
            raise SchemaVersionError("not a supported lockerbot storage DB (application_id differs)")

    def initialize(self):
        """Create v1 only in an empty database; never erase or migrate existing data."""
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        with self._connection(write=True, initialize=True) as conn:
            version = conn.execute("PRAGMA user_version").fetchone()[0]
            if version == 0:
                if conn.execute("PRAGMA application_id").fetchone()[0] not in (0, APPLICATION_ID):
                    raise SchemaVersionError("DB belongs to another application")
                if conn.execute("SELECT 1 FROM sqlite_master WHERE name NOT GLOB 'sqlite_*'").fetchone():
                    raise SchemaVersionError("unversioned nonempty DB: automatic conversion refused")
                # executescript implicitly commits; execute individual DDL in this transaction.
                for statement in SCHEMA.split(";"):
                    if statement.strip():
                        conn.execute(statement)
                conn.execute(f"PRAGMA user_version = {SCHEMA_VERSION}")
                conn.execute(f"PRAGMA application_id = {APPLICATION_ID}")
            else:
                self._check_version(conn)

    @staticmethod
    def _require_user(conn, user_id):
        if conn.execute("SELECT 1 FROM users WHERE user_id=?", (user_id,)).fetchone() is None:
            raise UnknownReferenceError(f"unknown user: {user_id}")

    @staticmethod
    def _existing_event(conn, table, payload):
        # Only internal fixed table names reach SQL; all caller data is bound.
        other = "item_events" if table == "attendance_events" else "attendance_events"
        event_id = payload["event_id"]
        if conn.execute("SELECT 1 FROM sqlite_master WHERE name='card_handover_events'").fetchone():
            if conn.execute("SELECT 1 FROM card_handover_events WHERE event_id=?", (event_id,)).fetchone():
                raise EventConflictError(f"event_id already used in card_handover_events: {event_id}")
        if conn.execute(f"SELECT 1 FROM {other} WHERE event_id=?", (event_id,)).fetchone():
            raise EventConflictError(f"event_id already used in {other}: {event_id}")
        old = conn.execute(f"SELECT * FROM {table} WHERE event_id=?", (event_id,)).fetchone()
        if old is not None:
            if any(old[key] != value for key, value in payload.items()):
                raise EventConflictError(f"event_id content differs: {event_id}")
            return dict(old)
        return None

    @staticmethod
    def _insert(conn, table, values):
        columns = ",".join(values)
        placeholders = ",".join("?" for _ in values)
        conn.execute(f"INSERT INTO {table} ({columns}) VALUES ({placeholders})", tuple(values.values()))

    def register_user(self, user_id, name):
        """Register once; duplicate IDs raise sqlite3.IntegrityError, never overwrite."""
        values = {"user_id": _text(user_id, "user_id"), "name": _text(name, "name")}
        with self._connection(write=True) as conn:
            self._insert(conn, "users", values)

    def register_item(self, item_id, owner_id, name, kind="BELONGING", *,
                      status="UNKNOWN", location=None, observed_at=None):
        """Register an individual item. Known initial state requires observation time.

        UNKNOWN is the default: ownership/registration never implies possession.
        Initial observation is metadata, not a fabricated STORE/RETURN result.
        """
        for field, value in (("item_id", item_id), ("owner_id", owner_id), ("name", name)):
            _text(value, field)
        _choice(kind, ("BELONGING", "ACCESS_CARD"), "kind")
        _choice(status, ("WITH_USER", "STORED", "ON_TRAY", "UNKNOWN"), "status")
        if status == "UNKNOWN":
            if location is not None:
                raise ValueError("UNKNOWN requires location=None")
        else:
            _text(location, "location")
            if observed_at is None:
                raise ValueError("known initial state requires observed_at")
        timestamp = _time(observed_at if observed_at is not None else datetime.now(timezone.utc))
        known = status != "UNKNOWN"
        values = dict(item_id=item_id, owner_id=owner_id, name=name, kind=kind,
                      status=status, location=location, updated_at=timestamp,
                      last_confirmed_status=status if known else None,
                      last_confirmed_location=location if known else None,
                      last_confirmed_at=timestamp if known else None)
        with self._connection(write=True) as conn:
            self._require_user(conn, owner_id)
            self._insert(conn, "items", values)

    def record_attendance(self, user_id, event_type, *, event_id, occurred_at):
        """Append an event already confirmed by the caller's business rule."""
        _choice(event_type, ("CHECK_IN", "GO_OUT", "RETURN", "CHECK_OUT"), "event_type")
        payload = dict(event_id=_text(event_id, "event_id"), user_id=_text(user_id, "user_id"),
                       event_type=event_type, occurred_at=_time(occurred_at))
        with self._connection(write=True) as conn:
            old = self._existing_event(conn, "attendance_events", payload)
            if old is not None:
                return old
            self._require_user(conn, user_id)
            self._insert(conn, "attendance_events", payload)
        return payload

    def record_item_result(self, user_id, item_id, action, *, outcome, target_location,
                           event_id, occurred_at, expected_updated_at, reason=""):
        """Append one confirmed per-item result and atomically update its state.

        expected_updated_at is copied verbatim from list_items(), before the work.
        Replays must retain all arguments, including this precondition and time.
        FAILED_UNCHANGED means no movement was confirmed; UNKNOWN means no current
        location can be asserted. Neither is an automatic retry instruction.
        """
        _choice(action, ("STORE", "RETURN"), "action")
        _choice(outcome, ("SUCCESS", "FAILED_UNCHANGED", "UNKNOWN"), "outcome")
        if not isinstance(reason, str):
            raise ValueError("reason must be a string")
        payload = dict(event_id=_text(event_id, "event_id"), user_id=_text(user_id, "user_id"),
                       item_id=_text(item_id, "item_id"), action=action, outcome=outcome,
                       target_location=_text(target_location, "target_location"),
                       occurred_at=_time(occurred_at),
                       expected_updated_at=_text(expected_updated_at, "expected_updated_at"),
                       reason=reason)
        with self._connection(write=True) as conn:
            old = self._existing_event(conn, "item_events", payload)
            if old is not None:
                return old
            if outcome != "SUCCESS":
                _text(reason, "reason")
            self._require_user(conn, user_id)
            item = conn.execute("SELECT * FROM items WHERE item_id=?", (item_id,)).fetchone()
            if item is None:
                raise UnknownReferenceError(f"unknown item: {item_id}")
            if item["owner_id"] != user_id:
                raise OwnershipError(f"item {item_id} does not belong to {user_id}")
            if item["updated_at"] != expected_updated_at:
                raise StaleStateError("item state changed since caller observation")
            timestamp = payload["occurred_at"]
            # FAILED_UNCHANGED deliberately leaves items untouched. Its newer
            # confirmation must still prevent an older result from rewriting state.
            latest = conn.execute(
                "SELECT occurred_at FROM item_events WHERE item_id=? ORDER BY occurred_at DESC LIMIT 1",
                (item_id,),
            ).fetchone()
            if latest is not None and timestamp < latest["occurred_at"]:
                raise StaleStateError("result predates the latest item result")
            if timestamp < item["updated_at"] or (outcome != "FAILED_UNCHANGED" and
                                                  timestamp == item["updated_at"]):
                raise StaleStateError("result time must follow state update time")
            status, location = item["status"], item["location"]
            if outcome == "SUCCESS":
                # Actual per-item completion is supplied by the caller. Do not
                # invent a workflow state machine from the last known location.
                status = "STORED" if action == "STORE" else "ON_TRAY"
                location = target_location
            elif outcome == "UNKNOWN":
                status, location = "UNKNOWN", None
            event = dict(payload, previous_status=item["status"], resulting_status=status,
                         previous_location=item["location"], resulting_location=location)
            self._insert(conn, "item_events", event)
            if outcome == "SUCCESS":
                conn.execute("""UPDATE items SET status=?, location=?, updated_at=?,
                                last_confirmed_status=?, last_confirmed_location=?, last_confirmed_at=?
                                WHERE item_id=?""",
                             (status, location, timestamp, status, location, timestamp, item_id))
            elif outcome == "UNKNOWN":
                conn.execute("UPDATE items SET status='UNKNOWN', location=NULL, updated_at=? WHERE item_id=?",
                             (timestamp, item_id))
        return event

    def list_items(self, user_id, *, stored_only=False):
        """Known STORED only when filtered; UNKNOWN is never a confirmed stored item."""
        _text(user_id, "user_id")
        if type(stored_only) is not bool:
            raise ValueError("stored_only must be bool")
        query = "SELECT * FROM items WHERE owner_id=?"
        if stored_only:
            query += " AND status='STORED'"
        with self._connection() as conn:
            self._require_user(conn, user_id)
            return [dict(row) for row in conn.execute(query + " ORDER BY item_id", (user_id,))]

    def initialize_handover(self):
        """기존 v1 테이블을 교체하지 않고 카드 자세·직접 전달·미완료 기록만 추가한다."""
        with self._connection(write=True) as conn:
            conn.execute("""CREATE TABLE IF NOT EXISTS card_handover_poses (
                user_id TEXT NOT NULL REFERENCES users(user_id), card_item_id TEXT NOT NULL,
                captured_at TEXT NOT NULL, data TEXT NOT NULL,
                PRIMARY KEY(user_id, captured_at))""")
            conn.execute("""CREATE TABLE IF NOT EXISTS card_handover_events (
                event_id TEXT PRIMARY KEY, user_id TEXT NOT NULL, item_id TEXT NOT NULL,
                action TEXT NOT NULL, outcome TEXT NOT NULL, target_location TEXT NOT NULL,
                occurred_at TEXT NOT NULL, expected_updated_at TEXT NOT NULL, reason TEXT NOT NULL,
                previous_status TEXT NOT NULL, resulting_status TEXT NOT NULL,
                previous_location TEXT, resulting_location TEXT NOT NULL,
                FOREIGN KEY(item_id,user_id) REFERENCES items(item_id,owner_id))""")
            conn.execute("""CREATE TABLE IF NOT EXISTS lab_departure_pending (
                task_id TEXT PRIMARY KEY, user_id TEXT NOT NULL REFERENCES users(user_id),
                detail TEXT NOT NULL)""")

    def save_card_handover_pose(self, user_id, card_item_id, data, *, captured_at):
        """사용자별 실제 파지 자세의 이력을 보존한다. 다른 사용자 자세를 덮어쓰지 않는다."""
        _text(user_id, "user_id")
        _text(card_item_id, "card_item_id")
        if card_item_id != user_id + "_card":
            raise OwnershipError("인증 사용자와 카드 자세 소유자가 다릅니다.")
        required = dict(reference_frame="BASE", tcp_name="grip", tool_name="",
                        position_unit="mm", angle_unit="deg", orientation_convention="ZYZ")
        if any(data.get(key) != value for key, value in required.items()):
            raise ValueError("카드 자세의 TCP·Tool·좌표계·단위가 현재 조건과 다릅니다.")
        for key in ("actual_tcp", "actual_joints", "planned_grasp", "approach", "retreat"):
            values = data.get(key)
            if not isinstance(values, (list, tuple)) or len(values) != 6 or not all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values):
                raise ValueError(f"유효하지 않은 카드 자세: {key}")
        for key, length in (("flange_to_tcp_xyz", 3), ("flange_to_tcp_quat", 4)):
            values = data.get(key)
            if not isinstance(values, (list, tuple)) or len(values) != length or not all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values):
                raise ValueError(f"TCP 설정 비교값이 없습니다: {key}")
        stamp = _time(captured_at)
        encoded = json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False)
        with self._connection(write=True) as conn:
            self._require_user(conn, user_id)
            old = conn.execute("SELECT data,card_item_id FROM card_handover_poses WHERE user_id=? AND captured_at=?",
                               (user_id, stamp)).fetchone()
            if old is not None:
                if old["data"] != encoded or old["card_item_id"] != card_item_id:
                    raise EventConflictError("같은 시점의 카드 인수 자세를 덮어쓸 수 없습니다.")
                return
            latest = conn.execute("SELECT MAX(captured_at) FROM card_handover_poses WHERE user_id=?", (user_id,)).fetchone()[0]
            if latest is not None and stamp <= latest:
                raise StaleStateError("더 오래된 카드 인수 자세로 현재 기록을 바꿀 수 없습니다.")
            conn.execute("INSERT INTO card_handover_poses VALUES (?,?,?,?)", (user_id, card_item_id, stamp, encoded))

    def card_handover_pose(self, user_id, card_item_id):
        with self._connection() as conn:
            self._require_user(conn, user_id)
            row = conn.execute("""SELECT * FROM card_handover_poses WHERE user_id=? AND card_item_id=?
                                  ORDER BY captured_at DESC LIMIT 1""", (user_id, card_item_id)).fetchone()
            if row is None:
                raise UnknownReferenceError("해당 사용자의 출근 카드 인수 자세가 없습니다. 임의 자세로 반환하지 않습니다.")
            return dict(json.loads(row["data"]), captured_at=row["captured_at"])

    def set_departure_pending(self, task_id, user_id, detail):
        with self._connection(write=True) as conn:
            self._require_user(conn, user_id)
            if conn.execute("SELECT 1 FROM lab_departure_pending WHERE task_id!=? OR user_id!=?", (task_id, user_id)).fetchone():
                raise StorageError("다른 반환 작업 또는 미완료 상태가 있어 새 동작을 시작할 수 없습니다.")
            conn.execute("INSERT INTO lab_departure_pending VALUES (?,?,?) ON CONFLICT(task_id) DO UPDATE SET detail=excluded.detail",
                         (_text(task_id, "task_id"), user_id, _text(detail, "detail")))

    def clear_departure_pending(self, task_id):
        with self._connection(write=True) as conn:
            conn.execute("DELETE FROM lab_departure_pending WHERE task_id=?", (task_id,))

    def require_unique_stored_class(self, user_id, item_id, location, label):
        """CV 클래스만으로 본인/타인의 동종 물품을 구별할 수 없는 보관 영역은 차단한다."""
        with self._connection() as conn:
            level = location[-1]
            aliases = ("drawer:" + level, "drawer:main:level:" + level)
            rows = conn.execute("""SELECT item_id,owner_id FROM items WHERE
                ((location IN (?,?) AND status='STORED') OR
                 (last_confirmed_location IN (?,?) AND status='UNKNOWN')) AND (name=? OR item_id=?)""",
                (*aliases, *aliases, label, label)).fetchall()
            if len(rows) != 1 or rows[0]["owner_id"] != user_id or rows[0]["item_id"] != item_id:
                raise OwnershipError("동일 보관 영역의 동종 물품 소유자를 확정할 수 없습니다. 사용자 확인이 필요합니다.")

    def require_no_pending_departure(self):
        """기존 DB도 읽을 수 있다. 미완료 뒤 재실행 준비 동작이 카드를 놓지 않도록 차단한다."""
        with self._connection() as conn:
            exists = conn.execute("SELECT 1 FROM sqlite_master WHERE name='lab_departure_pending'").fetchone()
            if exists and conn.execute("SELECT 1 FROM lab_departure_pending LIMIT 1").fetchone():
                raise StorageError("이전 반환 작업의 서랍·파지 상태가 미확정입니다. 실물과 DB 확인 후 미완료 기록을 정리해야 합니다.")

    def record_card_handover(self, user_id, item_id, *, event_id, occurred_at, expected_updated_at):
        """당김 확인 후 개방 응답을 수령으로 간주하는 사용자 합의에 따른 원자적 기록."""
        stamp = _time(occurred_at)
        payload = dict(event_id=_text(event_id, "event_id"), user_id=_text(user_id, "user_id"),
                       item_id=_text(item_id, "item_id"), action="HANDOVER", outcome="SUCCESS",
                       target_location="user:" + user_id, occurred_at=stamp,
                       expected_updated_at=_text(expected_updated_at, "expected_updated_at"),
                       reason="사용자 합의: 인수 외력 확인 뒤 그리퍼 개방 응답을 수령으로 간주")
        with self._connection(write=True) as conn:
            old = conn.execute("SELECT * FROM card_handover_events WHERE event_id=?", (event_id,)).fetchone()
            if old is not None:
                if any(old[key] != value for key, value in payload.items()):
                    raise EventConflictError("직접 전달 이벤트 ID의 내용이 다릅니다.")
                return dict(old)
            for table in ("item_events", "attendance_events"):
                if conn.execute(f"SELECT 1 FROM {table} WHERE event_id=?", (event_id,)).fetchone():
                    raise EventConflictError("이미 사용된 이벤트 ID입니다.")
            row = conn.execute("SELECT * FROM items WHERE item_id=?", (item_id,)).fetchone()
            if row is None:
                raise UnknownReferenceError("반환할 출입증 등록 정보가 없습니다.")
            if row["owner_id"] != user_id or row["kind"] != "ACCESS_CARD":
                raise OwnershipError("직접 전달 대상이 본인 출입증이 아닙니다.")
            if row["updated_at"] != expected_updated_at or stamp <= row["updated_at"]:
                raise StaleStateError("출입증 상태가 변경됐거나 전달 시각이 올바르지 않습니다.")
            event = dict(payload, previous_status=row["status"], resulting_status="WITH_USER",
                         previous_location=row["location"], resulting_location=payload["target_location"])
            self._insert(conn, "card_handover_events", event)
            conn.execute("""UPDATE items SET status='WITH_USER',location=?,updated_at=?,
                            last_confirmed_status='WITH_USER',last_confirmed_location=?,last_confirmed_at=? WHERE item_id=?""",
                         (payload["target_location"], stamp, payload["target_location"], stamp, item_id))
        return event

    def attendance_history(self, user_id):
        _text(user_id, "user_id")
        with self._connection() as conn:
            self._require_user(conn, user_id)
            return [dict(row) for row in conn.execute(
                "SELECT * FROM attendance_events WHERE user_id=? ORDER BY occurred_at,rowid", (user_id,))]

    def item_history(self, item_id):
        _text(item_id, "item_id")
        with self._connection() as conn:
            if conn.execute("SELECT 1 FROM items WHERE item_id=?", (item_id,)).fetchone() is None:
                raise UnknownReferenceError(f"unknown item: {item_id}")
            events = [dict(row) for row in conn.execute(
                "SELECT * FROM item_events WHERE item_id=? ORDER BY occurred_at,rowid", (item_id,))]
            if conn.execute("SELECT 1 FROM sqlite_master WHERE name='card_handover_events'").fetchone():
                events += [dict(row) for row in conn.execute("SELECT * FROM card_handover_events WHERE item_id=?", (item_id,))]
            return sorted(events, key=lambda row: row["occurred_at"])
