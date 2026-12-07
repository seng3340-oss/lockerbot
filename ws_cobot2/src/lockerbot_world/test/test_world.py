"""World model: ontology + SQLite facts + runtime facts, answered by named SPARQL queries."""
import json
from pathlib import Path

import pytest

from lockerbot_world.demo_db import seed
from lockerbot_world.queries import QUERIES
from lockerbot_world.world import WorldModel

VOICE_ONTOLOGY = Path(__file__).resolve().parents[2] / "lockerbot_voice" / "config" / "ontology.json"


@pytest.fixture
def world(tmp_path):
    w = WorldModel()
    w.load_storage(seed(tmp_path / "demo.sqlite3"))
    return w


def keys(rows, field="item"):
    return [row[field] for row in rows]


def test_users_and_attendance_from_db(world):
    users = {row["user"]: row["state"] for row in world.rows("users")}
    assert users == {"hojin": "OFF_DUTY", "jihwan": "AT_WORK", "seungmuk": "OFF_DUTY", "soeun": "AT_WORK"}


def test_stored_items_have_kind_and_location(world):
    rows = {row["item"]: row for row in world.rows("stored_items", user="soeun")}
    assert set(rows) == {"soeun-card", "soeun-earphone", "soeun-key", "soeun-lip"}
    assert rows["soeun-card"]["kind"] == "badge"
    assert (rows["soeun-lip"]["kind"], rows["soeun-lip"]["level"]) == ("lip", 1)
    assert rows["soeun-key"]["location"] == "drawer:main:level:2"


def test_purpose_query_finds_only_own_items(world):
    assert keys(world.rows("items_for_purpose", user="soeun", purpose="lip_care")) == ["soeun-lip"]
    assert world.rows("items_for_purpose", user="soeun", purpose="sweet") == []      # candy is jihwan's
    assert keys(world.rows("items_for_purpose", user="jihwan", purpose="sweet")) == ["jihwan-candy"]


def test_kind_to_item_ids(world):
    assert keys(world.rows("items_of_kind", user="soeun", kind="car_key")) == ["soeun-key"]


def test_arrival_depends_on_world_state(world):
    # "나 왔어": off duty -> CHECK_IN, at work -> nothing to resolve (ask again)
    assert keys(world.rows("arrival_task", user="hojin"), "task") == ["CHECK_IN"]
    assert world.rows("arrival_task", user="soeun") == []
    world.load_records([("soeun", "이소은", "OUTSIDE", [])])
    assert keys(world.rows("arrival_task", user="soeun"), "task") == ["RETURN"]


def test_task_rules_from_ontology(world):
    rule = world.rows("task_rule", task="CHECK_OUT")
    assert {r["allowed"] for r in rule} == {"AT_WORK", "OUTSIDE"}
    assert rule[0]["result"] == "OFF_DUTY"
    goals = {(g["strength"], g["goal"]) for g in world.rows("task_goals", task="CHECK_OUT")}
    assert goals == {("require", "at_end:onTray:badge"), ("default", "at_end:onTray:*")}
    assert world.rows("task_rule", task="RETRIEVE_ITEMS")[0]["result"] is None   # attendance unchanged


def test_runtime_facts_survive_db_reload(world, tmp_path):
    world.set_occlusion("soeun-earphone", "soeun-lip")
    world.set_drawer_open("drawer:main:level:1")
    world.load_storage(tmp_path / "demo.sqlite3")
    assert keys(world.rows("blockers", item="soeun-lip"), "blocker") == ["soeun-earphone"]
    drawers = {r["location"]: r["open"] for r in world.rows("locations") if r["type"] == "Drawer"}
    assert drawers == {"drawer:main:level:1": True, "drawer:main:level:2": False}


def test_locations_count_stored_items(world):
    counts = {r["location"]: r["count"] for r in world.rows("locations")}
    assert counts["drawer:main:level:1"] == 2 and counts["drawer:main:level:2"] == 2 and counts["tray:1"] == 0


def test_action_catalog_has_costs_for_planner(world):
    catalog = {r["action"]: r for r in world.rows("action_catalog")}
    assert catalog["RETURN_BADGE"]["operation"] == "RETURN_ITEM"
    assert isinstance(catalog["OPEN_DRAWER"]["duration"], float)


def test_unknown_query_and_missing_parameter_are_rejected(world):
    with pytest.raises(KeyError):
        world.rows("DROP everything")
    with pytest.raises(ValueError):
        world.query("stored_items")


def test_every_query_parses():
    w = WorldModel()
    for name in QUERIES:
        w.query(name, **{p: "x" for p in QUERIES[name][0].split()})


def test_snapshot_is_json(world):
    json.dumps(world.snapshot("soeun"), ensure_ascii=False)


@pytest.mark.skipif(not VOICE_ONTOLOGY.is_file(), reason="lockerbot_voice not next to this package")
def test_voice_ontology_kinds_and_purposes_match_ttl():
    voice = json.loads(VOICE_ONTOLOGY.read_text(encoding="utf-8"))
    w = WorldModel()
    lexicon = w.rows("kind_lexicon")
    kinds = {r["kind"]: r["purpose"] for r in lexicon if r["kind"] != "badge"}
    assert kinds == {key: item["purpose"] for key, item in voice["items"].items()}
    ttl_aliases = {(r["kind"], r["alias"]) for r in lexicon}
    for key, item in voice["items"].items():
        assert {(key, a) for a in item["aliases"]} <= ttl_aliases, key


def test_kind_of_and_stored_items_support_english_db_class_names():
    w = WorldModel()
    w.load_records([
        ("jihwan", "유지환", "AT_WORK", [
            {"item_id": "jihwan_lip_balm", "name": "lip_balm", "kind": "BELONGING",
             "status": "STORED", "location": "drawer:main:level:1"},
            {"item_id": "jihwan_ear_phone_case", "name": "ear_phone_case", "kind": "BELONGING",
             "status": "STORED", "location": "drawer:main:level:2"},
            {"item_id": "jihwan_candy_can", "name": "candy_can", "kind": "BELONGING",
             "status": "STORED", "location": "drawer:main:level:2"},
            {"item_id": "jihwan_car_key", "name": "car_key", "kind": "BELONGING",
             "status": "STORED", "location": "drawer:main:level:1"},
        ]),
    ])
    rows = {row["item"]: row["kind"] for row in w.rows("stored_items", user="jihwan")}
    assert rows == {
        "jihwan_lip_balm": "lip",
        "jihwan_ear_phone_case": "earphone",
        "jihwan_candy_can": "candy_can",
        "jihwan_car_key": "car_key",
    }
