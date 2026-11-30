"""Call the existing Storage API without initializing or writing its database."""

import sqlite3
from contextlib import closing
from pathlib import Path

from .selection import (
    Code, ItemSnapshot, SelectionError, select_return_targets, validate_context,
)


def select_from_storage(storage, request, session, *, now):
    # Reject invalid authentication before querying user records.
    validate_context(request, session, now)
    from lockerbot_storage import StorageError, UnknownReferenceError

    try:
        records = storage.list_items(session.user_id, stored_only=False)
        path = getattr(storage, "db_path", None)
        if records and isinstance(path, Path):
            with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as connection:
                if connection.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='drawer_physical_positions'").fetchone():
                    physical = {row[0]: (row[1], row[2]) for row in connection.execute(
                        "SELECT item_id,current_location,needs_restore FROM drawer_physical_positions")}
                    records = [dict(row) for row in records]
                    for row in records:
                        position = physical.get(row["item_id"])
                        if position and (position[1] or position[0] != row["location"]):
                            # A temporary move is not a final STORE/RETURN. Block new
                            # selection until restoration or result reconciliation.
                            row["status"], row["location"] = "UNKNOWN", None
    except UnknownReferenceError as exc:
        raise SelectionError(Code.NOT_FOUND, str(exc)) from exc
    except (StorageError, sqlite3.Error) as exc:
        raise SelectionError(Code.STORAGE_ERROR, str(exc)) from exc
    items = tuple(ItemSnapshot.from_record(record) for record in records)
    return select_return_targets(request, session, items, now=now)
