"""Goal conditions -> planner (tasks.build_problem_from_goals), Explorer, tell, OWL-RL inference."""
import pytest
from rdflib import RDF

from lockerbot_world.demo_db import seed
from lockerbot_world.planner import NoPlan, Problem, Step, astar
from lockerbot_world.tasks import TaskRejected, build_problem_from_goals
from lockerbot_world.world import LB, WorldModel

D1 = "drawer:main:level:1"


def g(macro=None, at_end=(), always=()):
    cond = lambda spec: dict(zip(("pred", "item"), spec.split(":")))
    return {"route": "TASK", "macro": macro, "at_end": [cond(c) for c in at_end], "always": [cond(c) for c in always]}


@pytest.fixture
def world(tmp_path):
    w = WorldModel()
    w.load_storage(seed(tmp_path / "demo.sqlite3"))
    return w


def test_item_goal_returns_only_that_item(world):
    problem, _, notes = build_problem_from_goals(world, "soeun", g(at_end=["onTray:earphone", "stored:car_key"]))
    assert problem.to_tray == {"soeun-earphone"} and notes == []


def test_wildcard_minus_exclusion(world):
    problem, _, _ = build_problem_from_goals(world, "soeun", g(at_end=["onTray:*", "stored:lip"]))
    assert problem.to_tray == {"soeun-earphone", "soeun-key"}          # access card is never part of "*"


def test_checkout_macro_default_and_required_badge(world):
    problem, _, notes = build_problem_from_goals(world, "soeun", g("CHECK_OUT", at_end=["stored:lip"]))
    assert problem.to_tray == {"soeun-card", "soeun-earphone", "soeun-key"} and notes == []
    only, _, _ = build_problem_from_goals(world, "soeun", g("CHECK_OUT", at_end=["onTray:car_key", "stored:*"]))
    assert only.to_tray == {"soeun-card", "soeun-key"}                  # user's "*" beats the macro default


def test_required_goal_overrides_user_with_note(world):
    _, _, notes = build_problem_from_goals(world, "soeun", g("CHECK_OUT", at_end=["stored:badge"]))
    assert notes == ["퇴근할 때는 출입증을 꼭 돌려드려야 해요."]
    problem, _, notes = build_problem_from_goals(world, "soeun", g(at_end=["onTray:badge", "onTray:lip"]))
    assert problem.to_tray == {"soeun-lip"} and notes == ["출입증은 퇴근할 때 돌려드릴게요."]


def test_structured_diagnoses(world):
    with pytest.raises(TaskRejected) as error:
        build_problem_from_goals(world, "soeun", g(at_end=["onTray:candy_can"]))
    assert error.value.diagnosis == {"code": "NOT_STORED", "item": "candy_can"}
    with pytest.raises(TaskRejected) as error:
        build_problem_from_goals(world, "hojin", g("CHECK_OUT"))
    assert error.value.diagnosis["code"] == "WRONG_STATE"
    with pytest.raises(TaskRejected) as error:
        build_problem_from_goals(world, "soeun", g(at_end=["onTray:lip", "stored:lip"]))
    assert error.value.diagnosis["code"] == "CONFLICT"
    with pytest.raises(TaskRejected) as error:
        build_problem_from_goals(world, "soeun", g(at_end=["stored:lip"]))
    assert error.value.diagnosis["code"] == "NOTHING_TO_DO"


def test_arrival_macro_is_resolved_by_the_world(world):
    problem, _, _ = build_problem_from_goals(world, "hojin", g("ARRIVAL"), presented=("hojin-card",))
    assert "hojin-card" in problem.to_store                           # off duty -> CHECK_IN
    with pytest.raises(TaskRejected) as error:
        build_problem_from_goals(world, "soeun", g("ARRIVAL"))       # already at work
    assert error.value.diagnosis["code"] == "ARRIVAL_AMBIGUOUS"


def test_at_end_stored_allows_moving_aside_but_always_does_not(world):
    world.set_occlusion("soeun-earphone", "soeun-lip")
    soft, _, _ = build_problem_from_goals(world, "soeun", g(at_end=["onTray:lip", "stored:earphone"]))
    assert "TEMP_MOVE_ITEM" in [s.action for s in astar(soft).steps]
    hard, _, _ = build_problem_from_goals(world, "soeun", g(at_end=["onTray:lip"], always=["stored:earphone"]))
    with pytest.raises(NoPlan) as error:
        astar(hard)
    assert error.value.diagnosis == {"code": "BLOCKED_BY_KEPT", "item": "soeun-lip", "by": "soeun-earphone"}


def test_planner_keep_never_moves_item():
    p = Problem(items={"a": D1, "b": D1}, drawers={D1: 4}, to_tray=frozenset("a"), keep=frozenset("b"))
    assert [s.item for s in astar(p).steps if s.item] == ["a"]


# ---------------------------------------------------------------- Explorer (ground) and inference
def test_explorer_finds_exact_items_and_hints(world):
    found = world.ground("soeun", "차키 말고 에어팟이랑 사탕 줘")
    assert {r["item"] for r in found["items"]} == {"soeun-earphone", "soeun-key"}
    assert found["hint"] == "사탕캔은 맡기신 적이 없어요."
    need = world.ground("soeun", "입술이 너무 건조해")                      # purpose cue via inferred servesPurpose
    assert [r["item"] for r in need["items"]] == ["soeun-lip"] and need["items"][0]["match"] == ["purpose"]
    assert world.ground("soeun", "오늘 날씨 좋다") == {"items": [], "empty": True, "hint": None}


def test_explorer_hint_for_item_not_in_storage(world):
    world.tell_item("soeun-lip", "", "WITH_USER")
    assert world.ground("soeun", "립밤 줘")["hint"] == "립밤은 지금 보관 중이 아니에요."


def test_owlrl_and_builtin_rules_derive_the_same_facts(tmp_path):
    pytest.importorskip("owlrl")
    db = seed(tmp_path / "demo.sqlite3")
    derived = {}
    for reasoner in ("owlrl", "rules"):
        w = WorldModel(reasoner=reasoner)
        w.load_storage(db)
        derived[reasoner] = ({t for t in w.graph.triples((None, LB.servesPurpose, None))},
                             {t for t in w.graph.triples((None, LB.owns, None))},
                             set(w.graph.subjects(RDF.type, LB.StoredItem)))
        assert w.rows("items_for_purpose", user="soeun", purpose="lip_care")[0]["item"] == "soeun-lip"
    assert derived["owlrl"] == derived["rules"] and derived["rules"][0]


def test_without_inference_purpose_queries_find_nothing(tmp_path):
    w = WorldModel(reasoner="none")
    w.load_storage(seed(tmp_path / "demo.sqlite3"))
    assert w.rows("items_for_purpose", user="soeun", purpose="lip_care") == []


# ---------------------------------------------------------------- tell
def test_tell_temp_move_survives_reload_and_plans_restore(tmp_path):
    db = seed(tmp_path / "demo.sqlite3")
    w = WorldModel()
    w.load_storage(db)
    w.apply_step(Step("TEMP_MOVE_ITEM", "TEMP_MOVE_ITEM", "soeun-earphone", D1, "temp:1"))
    w.load_storage(db)                                                # DB does not know about the temp area
    stored = {r["item"]: r["location"] for r in w.rows("stored_items", user="soeun")}
    assert stored["soeun-earphone"] == "temp:1" and w.home_of("soeun-earphone") == D1
    problem, _, _ = build_problem_from_goals(w, "soeun", g(at_end=["onTray:lip"]))
    steps = [(s.action, s.item) for s in astar(problem).steps]
    assert ("RESTORE_ITEM", "soeun-earphone") in steps                # the plan puts it back first


def test_tell_return_and_pickup(world):
    world.apply_step(Step("RETURN_ITEM", "RETURN_ITEM", "soeun-lip", D1, "tray:1"))
    assert [r["item"] for r in world.rows("items_on_tray")] == ["soeun-lip"]
    world.apply_step(Step("WAIT_PICKUP", "WAIT_PICKUP"))
    assert world.rows("items_on_tray") == []
    assert "soeun-lip" not in {r["item"] for r in world.rows("stored_items", user="soeun")}
