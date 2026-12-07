"""Cascaded NLU (nlu.py): rule confidence, stage order, GPT request shape and token accounting."""
import json
from types import SimpleNamespace

import pytest

from lockerbot_voice.nlu import GptStage, Pipeline, build_pipeline, gpt_schema, rules_stage
from lockerbot_voice.nlu_eval import evaluate, grade, load_rows


@pytest.mark.parametrize("text, intent", [("출근했습니다", "CHECK_IN"), ("잠시 밖에 다녀오겠습니다", "GO_OUT"),
                                          ("다시 돌아왔어", "RESUME"), ("이제 집에 가겠습니다", "CHECK_OUT")])
def test_rules_trust_plain_attendance(text, intent):
    parsed, confident = rules_stage(text)
    assert confident and parsed["intent"] == intent


@pytest.mark.parametrize("text", ["립밤은 빼고 나머지만 주세요", "이어폰 주고 립밤은 주지 마", "퇴근할게 립밤은 빼 줘",
                                  "나갔다 왔다가 다시 나갈게", "당 떨어져", "차에 좀 갔다 올게"])
def test_rules_defer_anything_with_items_negation_or_needs(text):
    assert rules_stage(text)[1] is False


@pytest.mark.parametrize("text", ["나 퇴근할 거야 이어폰이랑 립밤 좀 줄 수 있어?", "립밤 좀 꺼내 주실 수 있나요?"])
def test_a_request_phrased_as_a_question_is_not_a_status_query(text):
    # real run: "…줄 수 있어?" matched the status-query rule ("있어?") and was trusted as QUERY
    parsed, confident = rules_stage(text)
    assert parsed["intent"] != "QUERY" and confident is False


@pytest.mark.parametrize("text", ["내 립밤 어디 있어?", "내 립밤 어디있어?", "차키 보관돼 있어?"])
def test_a_plain_status_question_is_still_a_query(text):
    parsed, confident = rules_stage(text)
    assert confident and parsed["intent"] == "QUERY"
    assert parsed["query_type"] == "ITEM_LOCATION"
    assert parsed["query_items"] == parsed["include"]


def test_multi_item_and_stored_list_queries_set_explicit_query_type():
    parsed, confident = rules_stage("립밤이랑 이어폰 어디있어?")
    assert confident and parsed["intent"] == "QUERY"
    assert parsed["query_type"] == "ITEM_LOCATION"
    assert parsed["query_items"] == ["lip", "earphone"]

    list_parsed, list_ok = rules_stage("내가 뭐 맡겼지?")
    assert list_ok and list_parsed["intent"] == "QUERY"
    assert list_parsed["query_type"] == "STORED_LIST"
    assert list_parsed["query_items"] == []


def test_rules_short_yes_no_only_when_plain():
    assert rules_stage("응 그걸로 해", "lip") == ({"intent": "YES"}, True)
    assert rules_stage("응 근데 이어폰만", "lip")[1] is False


class FakeResponses:
    def __init__(self, output):
        self.output, self.calls = output, []

    def create(self, **kwargs):
        self.calls.append(kwargs)
        usage = SimpleNamespace(input_tokens=420, output_tokens=30,
                                input_tokens_details=SimpleNamespace(cached_tokens=0))
        return SimpleNamespace(status="completed", output_text=json.dumps(self.output), usage=usage)


def fake_gpt(output):
    stage = GptStage.__new__(GptStage)
    stage.model = "gpt-4o"
    stage.client = SimpleNamespace(responses=FakeResponses(output))
    return stage


def test_gpt_request_is_compact_and_strict():
    stage = fake_gpt({"intent": "RETURN", "scope": "ALL", "include": [], "exclude": ["lip"], "need": None,
                      "unlisted": []})
    parsed, confident, tokens = stage("립밤은 빼고 나머지만 주세요", items=["lip", "earphone"])
    call = stage.client.responses.calls[0]
    schema = call["text"]["format"]
    assert schema["strict"] and set(schema["schema"]["required"]) == set(schema["schema"]["properties"])
    assert schema["schema"]["properties"]["include"]["items"]["enum"] == ["lip", "earphone"]   # world-limited
    assert json.loads(call["input"])["t"] == "립밤은 빼고 나머지만 주세요"
    assert "ontology" not in call["input"] and call["max_output_tokens"] <= 80
    assert parsed["exclude"] == ["lip"] and parsed["unlisted_requested"] == [] and confident
    assert tokens == {"input": 420, "output": 30, "cached": 0}


def test_pipeline_skips_gpt_when_rules_are_sure_and_counts_tokens():
    gpt = fake_gpt({"intent": "RETURN", "scope": "ONLY", "include": ["earphone"], "exclude": ["lip"],
                    "need": None, "unlisted": []})
    pipe = Pipeline("rules+gpt", [("rules", rules_stage), ("gpt", gpt)])
    sure = pipe("퇴근할게요")
    assert sure.stage == "rules" and sure.tokens["input"] == 0 and not gpt.client.responses.calls
    hard = pipe("이어폰 주고 립밤은 주지 마")
    assert hard.stage == "gpt" and hard.tokens == {"input": 420, "output": 30, "cached": 0}
    assert hard.parsed["include"] == ["earphone"]


def test_pipeline_falls_back_when_gpt_fails(monkeypatch):
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    trace = build_pipeline("rules+gpt", env_file="/nonexistent/.env")("이어폰 주고 립밤은 주지 마")
    assert trace.stage == "rules (fallback)" and "OPENAI_API_KEY" in trace.stages[-1]["error"]


def test_schema_enum_lists_only_given_items():
    assert gpt_schema(["lip"], ["lip_care"])["schema"]["properties"]["exclude"]["items"]["enum"] == ["lip"]


def test_grading_and_rules_baseline_on_utterances():
    rows = load_rows()
    assert len(rows) >= 40
    assert grade({"intent": "RETURN", "scope": "ONLY", "include": "earphone", "exclude": "lip", "need": ""},
                 {"intent": "RETURN", "scope": "ONLY", "include": ["earphone"], "exclude": ["lip"]})["exclude"]
    summary, results = evaluate(build_pipeline("rules"), rows)
    trusted = [r for r in results if r["stage"] == "rules"]
    # Whatever the rule stage claims to be sure about must be right (otherwise GPT is skipped wrongly).
    assert trusted and all(r["correct"] for r in trusted), [r["text"] for r in trusted if not r["correct"]]
