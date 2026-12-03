"""World-model questions for the lab demo (ontology + the demo's SQLite DB, via lockerbot_world).

Used by lab_entry: "나 왔어" (ARRIVAL) is resolved from the identified user's attendance in the DB
instead of asking again. Everything degrades to None (= ask the user) when the world package,
rdflib or the DB is not available, so the demo never stops because of it.
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ws_cobot2" / "src"


def _world(db_path):
    for package in ("lockerbot_world", "lockerbot_storage"):
        path = str(SRC / package)
        if path not in sys.path:
            sys.path.insert(0, path)
    from lockerbot_world.world import WorldModel
    world = WorldModel()
    if Path(db_path).expanduser().exists():
        world.load_storage(Path(db_path).expanduser())
    return world


def arrival_task(user, db_path):
    """'CHECK_IN' (off duty) / 'RESUME' (outside) for an ARRIVAL, or None when the world cannot tell."""
    try:
        world = _world(db_path)
        rows = world.rows("arrival_task", user=user)
        state = world.attendance(user)
    except Exception as error:  # noqa: BLE001 - ImportError, DB/schema errors: fall back to asking
        print(f"[world] 근무 상태를 읽지 못해 다시 물어봅니다: {type(error).__name__}: {error}", flush=True)
        return None
    if state is None:            # not registered yet: first visit, so this is a check-in
        print(f"[world] {user}: DB에 없음 → 출근으로 판단", flush=True)
        return "CHECK_IN"
    task = rows[0]["task"] if rows else None
    intent = {"CHECK_IN": "CHECK_IN", "RETURN": "RESUME"}.get(task)
    print(f"[world] {user}: 근무 상태 {state} → {intent or '판단 불가(이미 출근 중)'}", flush=True)
    return intent
