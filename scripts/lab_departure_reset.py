"""After an unfinished departure: record where an item really is and clear the 'unfinished' marker.

    .venv/bin/python scripts/lab_departure_reset.py --user jihwan --item car_key --location drawer:main:level:1
    .venv/bin/python scripts/lab_departure_reset.py --user jihwan --clear-only        # only clear the marker

A person must have looked at the real item first. The database is copied to <db>.bak-<time> before anything changes,
and the correction is stored as a normal STORE result (reason: checked by a person) so the history keeps it.
"""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import shutil
import sqlite3
import sys
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ws_cobot2/src/lockerbot_storage"))
from lockerbot_storage import Storage  # noqa: E402

LOCATIONS = ("drawer:main:level:1", "drawer:main:level:2", "badge-slot")  # badge-slot = this user's card holder slot


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--db", type=Path, default=Path.home() / ".local/state/lockerbot/lab.sqlite3")
    parser.add_argument("--user", required=True)
    parser.add_argument("--item", help="item_id to correct (e.g. car_key)")
    parser.add_argument("--location", choices=LOCATIONS, help="where the item really is")
    parser.add_argument("--clear-only", action="store_true", help="only clear the unfinished marker")
    args = parser.parse_args(argv)
    if not args.clear_only and not (args.item and args.location):
        parser.error("--item 과 --location 을 함께 주거나 --clear-only 를 쓰세요.")
    backup = args.db.with_name(f"{args.db.name}.bak-{datetime.now():%Y%m%d_%H%M%S}")
    shutil.copy2(args.db, backup)
    print(f"[백업] {backup}")
    storage = Storage(args.db)
    storage.initialize_departure()
    if not args.clear_only:
        rows = {row["item_id"]: row for row in storage.list_items(args.user)}
        if args.item not in rows and f"{args.user}_{args.item}" in rows:
            args.item = f"{args.user}_{args.item}"  # car_key -> jihwan_car_key (belongings are per user)
        if args.item not in rows:
            parser.error(f"{args.user} 의 물품에 {args.item} 이 없습니다: {sorted(rows)}")
        if args.location == "badge-slot":
            args.location = f"badge-slot:{args.user}"
        storage.record_item_result(args.user, args.item, "STORE", outcome="SUCCESS", target_location=args.location,
                                   event_id=str(uuid4()), occurred_at=datetime.now(timezone.utc),
                                   expected_updated_at=rows[args.item]["updated_at"],
                                   reason="사람이 실물 위치를 확인해 DB 를 바로잡음")
        print(f"[기록] {args.item} → {args.location}")
    with sqlite3.connect(args.db) as connection:
        tasks = [row[0] for row in connection.execute("SELECT task_id FROM lab_departure_pending")]
    for task in tasks:
        storage.clear_departure_pending(task)
    print(f"[미완료 표시] {len(tasks)}개 지움")
    for row in storage.list_items(args.user):
        print(f"  {row['item_id']}: {row['status']} {row['location']}")


if __name__ == "__main__":
    main()
