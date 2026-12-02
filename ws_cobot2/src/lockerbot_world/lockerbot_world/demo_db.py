"""Create a demo lockerbot_storage DB (4 team members, a few stored items) for simulation.

  ros2 run lockerbot_world seed_demo_db --db /tmp/lockerbot_demo.sqlite3 [--force]
"""
import argparse
from datetime import datetime, timedelta, timezone
from pathlib import Path

MEMBERS = {"jihwan": "유지환", "seungmuk": "강승묵", "hojin": "소호진", "soeun": "이소은"}
D1, D2, CARDS = "drawer:main:level:1", "drawer:main:level:2", "cabinet-top:temporary"


def seed(path, force=False):
    from lockerbot_storage import Storage
    path = Path(path).expanduser()
    if path.exists():
        if not force:
            raise SystemExit(f"{path} 가 이미 있어요. 덮어쓰려면 --force")
        path.unlink()
    path.parent.mkdir(parents=True, exist_ok=True)
    storage = Storage(path)
    storage.initialize()
    now = datetime.now(timezone.utc) - timedelta(hours=1)
    for user, name in MEMBERS.items():
        storage.register_user(user, name)
    items = [  # (item_id, owner, name, kind, location)
        ("soeun-card", "soeun", "출입증", "ACCESS_CARD", CARDS),
        ("soeun-lip", "soeun", "립밤", "BELONGING", D1),
        ("soeun-earphone", "soeun", "이어폰", "BELONGING", D1),
        ("soeun-key", "soeun", "차키", "BELONGING", D2),
        ("jihwan-card", "jihwan", "출입증", "ACCESS_CARD", CARDS),
        ("jihwan-candy", "jihwan", "사탕캔", "BELONGING", D2),
    ]
    for item_id, owner, name, kind, location in items:
        storage.register_item(item_id, owner, name, kind, status="STORED", location=location, observed_at=now)
    # hojin is off duty and still holds his things: CHECK_IN stores them.
    for item_id, name, kind in (("hojin-card", "출입증", "ACCESS_CARD"), ("hojin-key", "차키", "BELONGING"),
                                ("hojin-earphone", "이어폰", "BELONGING")):
        storage.register_item(item_id, "hojin", name, kind, status="WITH_USER", location="user:hojin",
                              observed_at=now)
    for user in ("soeun", "jihwan"):
        storage.record_attendance(user, "CHECK_IN", event_id=f"seed-checkin-{user}", occurred_at=now)
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--db", default="/tmp/lockerbot_demo.sqlite3")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args(argv)
    print(f"demo DB: {seed(args.db, args.force)}")


if __name__ == "__main__":
    main()
