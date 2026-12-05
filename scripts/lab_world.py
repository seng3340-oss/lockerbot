"""World-model questions for the lab demo (ontology + the demo's SQLite DB, via lockerbot_world).

Provides:
  - arrival_task(user, db_path): "나 왔어" (ARRIVAL) -> CHECK_IN / RESUME / None
  - world_context(user, db_path): non-restrictive RDF world context for NeuroSymbolic Explorer & Whisper biasing
  - answer_query(user, db_path, query_type, query_items): SPARQL World-Grounded QA (drawer locations, stored list, attendance)
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ws_cobot2" / "src"

STATE_LABELS = {"OFF_DUTY": "퇴근 상태", "AT_WORK": "출근 중", "OUTSIDE": "외출 중"}


def _world(db_path):
    for package in ("lockerbot_world", "lockerbot_storage"):
        path = str(SRC / package)
        if path not in sys.path:
            sys.path.insert(0, path)
    from lockerbot_world.world import WorldModel
    world = WorldModel()
    if db_path and Path(db_path).expanduser().exists():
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


def world_context(user, db_path):
    """Return RDF world context (stored items, drawer labels, attendance, ontology lexicon) or None."""
    try:
        world = _world(db_path)
        return world.rich_context(user)
    except Exception:  # noqa: BLE001
        return None


def answer_query(user, db_path, query_type="STORED_LIST", query_items=()):
    """Answer World-Grounded QA using live SPARQL queries over the SQLite-backed RDF graph."""
    try:
        world = _world(db_path)
        locs = {r["location"]: r["label"] for r in world.rows("locations")}
        if query_type == "ATTENDANCE":
            att = world.attendance(user) or "OFF_DUTY"
            return f"현재 근무 상태는 '{STATE_LABELS.get(att, att)}'입니다."
        stored = world.rows("stored_items", user=user)
        if query_type == "ITEM_LOCATION" and query_items:
            by_kind = {r["kind"]: r for r in stored}
            parts = []
            for kind in query_items:
                if kind in by_kind:
                    row = by_kind[kind]
                    loc_label = locs.get(row.get("location"), row.get("location") or "보관함")
                    parts.append(f"{row['name']}은(는) {loc_label}에 보관 중이에요.")
                else:
                    parts.append(f"요청하신 물품({kind})은 현재 보관 중이 아니에요.")
            return " ".join(parts)
        if not stored:
            return "현재 보관 중인 물품이 없어요."
        details = ", ".join(f"{r['name']}({locs.get(r.get('location'), r.get('location') or '보관함')})" for r in stored)
        return f"현재 보관 중인 물품은 {details}입니다."
    except Exception:  # noqa: BLE001
        return "현재 보관 기록을 조회할 수 없어요."
