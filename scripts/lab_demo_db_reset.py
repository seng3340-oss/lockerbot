"""Reset LockerBot lab SQLite DB and unknown-bin store to a clean demo state.

Usage:
    .venv/bin/python scripts/lab_demo_db_reset.py
    .venv/bin/python scripts/lab_demo_db_reset.py --db /path/to/lab.sqlite3

Creates a timestamped backup before replacing the DB atomically with:
  - All 4 registered users (jihwan, seungmuk, soeun, hojin) set to CHECK_OUT (퇴근)
  - 0 stored items, 0 item events, 0 unknown-bin items
"""

from __future__ import annotations

import argparse
from datetime import datetime, timedelta
import os
from pathlib import Path
import sqlite3
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
for _p in (str(ROOT), str(ROOT / "scripts"), str(ROOT / "ws_cobot2/src/lockerbot_storage")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from lab_unknown_bin_store import unknown_bin_store_path  # noqa: E402
from lab_web import NAMES, ON_DUTY, Panel  # noqa: E402
from lockerbot_storage import Storage  # noqa: E402


def reset_demo_db(db_path: Path, *, backup: bool = True) -> Path | None:
    db_path = Path(db_path).expanduser().resolve()
    db_path.parent.mkdir(parents=True, exist_ok=True)

    backup_path = None
    if backup and db_path.exists():
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        backup_path = db_path.parent / f"{db_path.stem}.bak-before-demo-{stamp}"
        with sqlite3.connect(db_path.as_uri() + "?mode=ro", uri=True) as src, sqlite3.connect(backup_path) as dst:
            src.backup(dst)

    with tempfile.NamedTemporaryFile(prefix=f"{db_path.stem}-", suffix=".tmp", dir=db_path.parent, delete=False) as tf:
        fresh = Path(tf.name)

    try:
        storage = Storage(fresh)
        storage.initialize()
        storage.initialize_departure()
        yesterday = (datetime.now().astimezone() - timedelta(days=1)).replace(hour=18, minute=0, second=0, microsecond=0)
        for uid, name in NAMES.items():
            storage.register_user(uid, name)
            storage.record_attendance(uid, "CHECK_OUT", event_id=f"demo-check-out-{uid}", occurred_at=yesterday)
        os.replace(fresh, db_path)
    finally:
        fresh.unlink(missing_ok=True)

    unk_path = unknown_bin_store_path(db_path)
    if unk_path.exists():
        unk_path.unlink()

    panel = Panel(db_path, admin=True)
    snap = panel.snapshot(admin=False)
    admin_snap = panel.snapshot(admin=True)
    assert snap["records"] == "ok"
    assert len(snap["people"]) == len(NAMES)
    assert all(p["status"] == ON_DUTY["CHECK_OUT"] for p in snap["people"])
    assert panel.inventory(1)["items"] == [] and panel.inventory(2)["items"] == []
    assert admin_snap["unknown_count"] == 0
    return backup_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--db", type=Path, default=Path.home() / ".local/state/lockerbot/lab.sqlite3")
    parser.add_argument("--no-backup", action="store_true", help="기존 DB 백업 생략")
    args = parser.parse_args(argv)
    backup_path = reset_demo_db(args.db, backup=not args.no_backup)
    if backup_path is not None:
        print(f"[백업] {backup_path}")
    print(f"[초기화 완료] {args.db} — 4명 전원 퇴근, 보관 물품 0건, 미인증 보관함 0건")


if __name__ == "__main__":
    main()
