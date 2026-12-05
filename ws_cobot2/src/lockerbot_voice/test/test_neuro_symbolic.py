"""Tests for Neuro-Symbolic Voice Engine integrated into lockerbot_voice & lockerbot_world."""
import json
from types import SimpleNamespace

from lockerbot_voice.contextual_stt import build_bias_prompt
from lockerbot_voice.neuro_symbolic import (
    NeuroSymbolicStage,
    evaluate_knowno_gate,
    to_goal_and_intent,
    verify_formalization,
)
from lockerbot_voice.nlu import Pipeline, rules_stage
from lockerbot_voice.phonetic import explore_phonetic_and_ontology, phonetic_similarity


class FakeResponses:
    def __init__(self, *outputs):
        self.outputs = list(outputs)
        self.calls = []

    def create(self, **kwargs):
        self.calls.append(kwargs)
        usage = SimpleNamespace(input_tokens=480, output_tokens=95,
                                input_tokens_details=SimpleNamespace(cached_tokens=0))
        return SimpleNamespace(status="completed", output_text=json.dumps(self.outputs.pop(0), ensure_ascii=False),
                               usage=usage)


def fake_neuro(*outputs, **kwargs):
    return NeuroSymbolicStage(client=SimpleNamespace(responses=FakeResponses(*outputs)), **kwargs)


def base_out(**overrides):
    data = {
        "repaired_utterance": "퇴근할게 차키랑 립밤만 줘",
        "asr_corrected": False,
        "asr_corrections": [],
        "reasoning": "퇴근(CHECK_OUT) + '차키랑 립밤만' 한정 -> INCLUDE_ONLY",
        "route": "TASK",
        "task_macro": "CHECK_OUT",
        "selection_mode": "INCLUDE_ONLY",
        "target_items": ["car_key", "lip"],
        "query_type": "NONE",
        "query_items": [],
        "need_purpose": None,
        "situation": None,
        "unlisted_items": [],
        "confidence": 0.96,
        "ambiguity_reason": None,
        "reply_tts": "퇴근 처리로 차키와 립밤, 출입증을 꺼내 드릴게요.",
    }
    data.update(overrides)
    return data


def test_phonetic_similarity_recovers_stt_typos():
    assert phonetic_similarity("찾기", "차키") >= 0.80
    assert phonetic_similarity("조", "줘") >= 0.70
    assert phonetic_similarity("리밤", "립밤") >= 0.75
    assert phonetic_similarity("사탄캔", "사탕캔") >= 0.80
    ex = explore_phonetic_and_ontology("찾기랑 립밤만 조")
    assert any(p["kind"] == "car_key" for p in ex["phonetic_item_candidates"])
    assert any(v["canonical"] == "줘" for v in ex["verb_typo_hints"])


def test_bias_prompt_includes_stored_items():
    prompt = build_bias_prompt(["차키", "립밤"])
    assert "차키" in prompt and "립밤" in prompt


def test_checkout_include_only_adds_wildcard_stored_and_sets_only_scope():
    goal, parsed = to_goal_and_intent(base_out())
    assert goal["macro"] == "CHECK_OUT"
    assert goal["selection_mode"] == "INCLUDE_ONLY"
    assert {"pred": "stored", "item": "*"} in goal["at_end"]
    assert parsed["intent"] == "CHECK_OUT"
    assert parsed["scope"] == "ONLY"
    assert parsed["include"] == ["car_key", "lip"]


def test_verifier_triggers_self_repair_on_dropped_only_scope():
    bad = base_out(selection_mode="TASK_DEFAULT", target_items=[])
    assert any(i["code"] == "ONLY_SCOPE_DROPPED" for i in verify_formalization(bad))
    good = base_out()
    stage = fake_neuro(bad, good)
    pipe = Pipeline("rules+neuro", [("rules", rules_stage), ("neuro", stage)])
    trace = pipe("퇴근할게 차키랑 립밤만 줘")
    assert len(stage.client.responses.calls) == 2
    assert trace.parsed["scope"] == "ONLY"
    assert trace.parsed["include"] == ["car_key", "lip"]


def test_knowno_gate_requests_confirmation_on_asr_correction():
    repaired = base_out(
        repaired_utterance="차키랑 립밤만 줘",
        asr_corrected=True,
        asr_corrections=[{"heard": "찾기", "corrected": "차키", "reason": "발음 유사"}],
        task_macro=None,
    )
    gate = evaluate_knowno_gate(repaired)
    assert gate["needs_confirmation"] is True
    stage = fake_neuro(repaired)
    parsed, conf, _tokens = stage("찾기랑 립밤만 조")
    assert conf and parsed["needs_confirmation"] is True
    assert "차키" in parsed["confirmation_question"]
