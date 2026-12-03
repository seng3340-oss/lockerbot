"""Goal conditions (goals.py), Formalizer request shape, Planning Manager repair, goal-aware task plans."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from lockerbot_voice import goals as G
from lockerbot_voice.nlu import FormalizerStage, Pipeline, formalizer_schema, rules_stage
from lockerbot_voice.nlu_eval import evaluate, grade_goal, load_rows
from lockerbot_voice.task_mapping import plan_goal


class FakeResponses:
    def __init__(self, *outputs):
        self.outputs, self.calls = list(outputs), []

    def create(self, **kwargs):
        self.calls.append(kwargs)
        usage = SimpleNamespace(input_tokens=380, output_tokens=40, input_tokens_details=SimpleNamespace(cached_tokens=0))
        return SimpleNamespace(status="completed", output_text=json.dumps(self.outputs.pop(0)), usage=usage)


def formalizer(*outputs):
    return FormalizerStage(client=SimpleNamespace(responses=FakeResponses(*outputs)))


def out(route="TASK", macro=None, at_end=(), always=(), question=None):
    return {"route": route, "macro": macro, "at_end": list(at_end), "always": list(always), "question": question}


# ---------------------------------------------------------------- conversions
@pytest.mark.parametrize("parsed, pending, text", [
    ({"intent": "CHECK_OUT", "scope": "ALL", "include": [], "exclude": ["badge", "lip"]}, None,
     "route:TASK;macro:CHECK_OUT;at_end:stored:badge;at_end:stored:lip"),
    ({"intent": "RETURN", "scope": "ALL", "include": [], "exclude": ["lip"]}, None,
     "route:TASK;at_end:stored:lip;at_end:onTray:*"),
    ({"intent": "GO_OUT", "scope": "DEFAULT", "include": [], "need": "drive"}, None,
     "route:TASK;macro:GO_OUT;at_end:onTray:car_key"),
    ({"intent": "NEED", "need": "lip_care"}, None, "route:OFFER;at_end:onTray:lip"),
    ({"intent": "YES"}, "lip", "route:TASK;at_end:onTray:lip"),
    ({"intent": "YES"}, None, "route:ASK_USER"),
    ({"intent": "NO"}, "lip", "route:CANCEL"),
])
def test_from_intent(parsed, pending, text):
    assert G.key(G.from_intent(parsed, pending)) == G.key(G.parse(text))


def test_text_form_round_trip_and_to_intent():
    goal = G.parse("route:TASK;macro:CHECK_OUT;at_end:onTray:car_key;at_end:stored:*")
    assert G.parse(G.format_goal(goal)) == goal
    assert G.to_intent(goal) == {"intent": "CHECK_OUT", "scope": "ONLY", "include": ["car_key"], "exclude": [],
                                 "unlisted_requested": []}
    ids = G.parse("route:TASK;at_end:onTray:soeun-lip")
    assert G.to_intent(ids, {"soeun-lip": "lip"})["include"] == ["lip"]


def test_keep_violation():
    expected = G.parse("route:TASK;at_end:onTray:*;at_end:stored:lip")
    assert G.violates_keep(expected, G.parse("route:TASK;at_end:onTray:*"))          # "*" would hand lip back
    assert not G.violates_keep(expected, expected)
    assert G.violates_keep(G.parse("route:TASK;at_end:stored:lip"), G.parse("route:TASK;at_end:onTray:lip"))


def test_predicates_are_the_ontology_goal_predicates():
    rdflib = pytest.importorskip("rdflib")
    ttl = Path(__file__).resolve().parents[2] / "lockerbot_world" / "config" / "lockerbot.ttl"
    graph = rdflib.Graph().parse(ttl)
    rows = graph.query("PREFIX lb: <https://github.com/seng3340-oss/lockerbot/ontology#> "
                       "SELECT ?k WHERE { ?p a lb:GoalPredicate ; lb:key ?k }")
    assert set(G.PREDICATES) <= {str(r[0]) for r in rows}


def test_csv_goal_labels_parse_and_match_intent_labels():
    rows = load_rows()
    assert all(G.parse(r["goal"]) for r in rows)
    ok = [grade_goal(r, G.parse(r["goal"]))[0] for r in rows]
    assert all(ok)


# ---------------------------------------------------------------- Formalizer (GPT, faked)
def test_formalizer_request_uses_explorer_ids_only():
    stage = formalizer(out(at_end=[{"pred": "onTray", "item": "soeun-earphone"},
                                   {"pred": "stored", "item": "soeun-key"}]))
    explored = {"items": [{"item": "soeun-earphone", "kind": "earphone", "name": "이어폰"},
                          {"item": "soeun-key", "kind": "car_key", "name": "차키"}], "empty": False, "hint": None}
    parsed, confident, tokens = stage("차키 말고 에어팟 가져다주세요", explored=explored)
    call = stage.client.responses.calls[0]
    schema = call["text"]["format"]["schema"]
    refs = schema["properties"]["at_end"]["items"]["properties"]["item"]["enum"]
    assert set(refs) == {"soeun-earphone", "soeun-key", "badge", "*"}                # no other user items
    assert schema["properties"]["always"]["items"]["properties"]["pred"]["enum"] == ["stored"]
    assert call["temperature"] == 0 and call["max_output_tokens"] <= 120 and "ontology" not in call["input"]
    assert parsed["goal"]["at_end"][0]["item"] == "soeun-earphone"
    assert parsed["intent"] == "RETURN" and parsed["include"] == ["earphone"] and parsed["exclude"] == ["car_key"]
    assert tokens == {"input": 380, "output": 40, "cached": 0} and confident


def test_formalizer_without_world_uses_catalog_keys_and_passes_hint():
    stage = formalizer(out("ASK_USER", question="사탕은 맡기신 적이 없어요. 다른 걸 드릴까요?"))
    parsed, _, _ = stage("사탕 줘", explored={"items": [], "empty": True, "hint": "사탕캔은 맡기신 적이 없어요."})
    payload = json.loads(stage.client.responses.calls[0]["input"])
    assert payload["hint"] == "사탕캔은 맡기신 적이 없어요." and "lip" in payload["items"]
    assert parsed["intent"] == "UNKNOWN" and parsed["goal"]["question"].startswith("사탕은")


def test_schema_is_strict():
    schema = formalizer_schema(["lip", "*"])
    assert schema["strict"] and set(schema["schema"]["required"]) == set(schema["schema"]["properties"])


def test_pipeline_rules_first_then_formalizer_and_repair():
    stage = formalizer(out(at_end=[{"pred": "onTray", "item": "earphone"}, {"pred": "stored", "item": "lip"}]),
                       out(at_end=[{"pred": "onTray", "item": "earphone"}], always=[]))
    pipe = Pipeline("rules+formalizer", [("rules", rules_stage), ("formalizer", stage)])
    sure = pipe("퇴근할게요")
    assert sure.stage == "rules" and G.format_goal(sure.goal) == "route:TASK;macro:CHECK_OUT"
    explored = []
    hard = pipe("이어폰 주고 립밤은 주지 마", explore=lambda text: explored.append(text) or None)
    assert hard.stage == "formalizer" and explored == ["이어폰 주고 립밤은 주지 마"]
    assert G.format_goal(hard.goal) == "route:TASK;at_end:onTray:earphone;at_end:stored:lip"
    goal, tokens = pipe.repair("이어폰 주고 립밤은 주지 마", hard.goal, {"code": "NOTHING_TO_DO"})
    request = stage.client.responses.calls[-1]
    assert json.loads(request["input"])["diagnosis"] == {"code": "NOTHING_TO_DO"}
    assert "[재시도]" in request["instructions"] and tokens["input"] == 380


def test_rules_only_pipeline_has_no_repair():
    assert Pipeline("rules", [("rules", rules_stage)]).repair("x", G.goal(), {"code": "X"}) is None


def test_evaluate_reports_goal_metrics_offline():
    summary, results = evaluate(Pipeline("rules", [("rules", rules_stage)]), load_rows())
    assert {"goal_accuracy", "keep_violations", "tokens_by_stage"} <= set(summary)
    assert summary["keep_violations"] == 0
    trusted = [r for r in results if r["stage"] == "rules"]
    assert trusted and all(r["goal_correct"] for r in trusted), [r["text"] for r in trusted if not r["goal_correct"]]


# ---------------------------------------------------------------- dialogue plans with goals
def test_plan_goal_attaches_goal_and_speaks_question():
    goal = G.parse("route:TASK;macro:CHECK_OUT;at_end:stored:lip")
    plan = plan_goal(goal, G.to_intent(goal))
    assert plan.kind == "TASK" and plan.task_type == "CHECK_OUT" and plan.goal["at_end"] == goal["at_end"]
    asking = plan_goal(G.goal("ASK_USER", question="어떤 물품을 드릴까요?"), {"intent": "UNKNOWN"})
    assert asking.kind == "ASK" and asking.reply == "어떤 물품을 드릴까요?" and asking.goal is None
    offer = G.parse("route:OFFER;at_end:onTray:lip")
    assert plan_goal(offer, G.to_intent(offer)).kind == "PROPOSE"
