"""최종 음성 경로를 API나 장비 없이 검증한다."""
import json
from types import SimpleNamespace

from lockerbot_voice import final_j, nlu, task_mapping
from lockerbot_voice.contextual_stt import ContextualWhisperSTT, build_bias_prompt
from lockerbot_voice.final_j_plan import plan_goal


def test_default_pipeline_uses_rules_without_gpt():
    pipeline = nlu.build_pipeline("rules+j")
    trace = pipeline("출근했어요")
    assert trace.stage == "rules"
    assert pipeline.gpt is None
    assert trace.goal["macro"] == "CHECK_IN"
    plan = plan_goal(trace.goal, trace.parsed)
    assert isinstance(plan, task_mapping.Plan)
    assert plan.kind == "TASK"
    assert plan.task_type == "CHECK_IN"


def test_j_preserves_explicit_checkout_return_and_card_policy():
    pipeline = nlu.build_pipeline("rules+j")
    calls = []

    def gpt(text, pending, items, *, hint):
        calls.append((text, pending, items, hint))
        return ({"intent": "CHECK_OUT", "scope": "DEFAULT", "include": ["earphone"],
                 "exclude": [], "unlisted_requested": [], "need": None},
                True, {"input": 10, "output": 5, "cached": 0})

    pipeline.gpt = gpt
    text = "퇴근할래 이어폰만 줘"
    trace = pipeline(text)
    assert len(calls) == 1 and calls[0][:3] == (text, None, None)
    assert trace.tokens == {"input": 10, "output": 5, "cached": 0}
    plan = plan_goal(trace.goal, trace.parsed)
    assert plan.kind == "TASK" and plan.task_type == "CHECK_OUT"
    assert plan.include == ["earphone"]
    assert {"pred": "stored", "item": "*"} in plan.goal["at_end"]
    assert json.loads(json.dumps(plan.goal)) == plan.goal
    assert pipeline.repair(text, plan.goal, {"code": "NOT_STORED"}) is None


def test_uncertain_gpt_failure_asks_without_task():
    pipeline = nlu.build_pipeline("rules+j")

    def unavailable(*args, **kwargs):
        raise TimeoutError

    pipeline.gpt = unavailable
    trace = pipeline("차키랑 이것저것 다 줘")
    assert trace.goal["route"] == "ASK_USER"
    assert trace.stages[-1]["error"] == "TimeoutError"
    assert plan_goal(trace.goal, trace.parsed).kind == "ASK"


def test_frozen_j_promotes_named_request_without_expanding_scope():
    raw = {"intent": "QUERY", "include": []}
    goal = final_j.goals.from_intent(raw)
    parsed, goal, applied = final_j.named_request("이어폰 좀 가져다주세요", raw, goal, None)
    assert applied == "named_request"
    assert parsed["include"] == ["earphone"]
    assert final_j.goals.given_items(goal) == {"earphone"}


def test_whisper_reuses_contextual_stt_contract():
    class Transcriptions:
        def create(self, *, model, file, language, prompt, temperature):
            assert model == "whisper-1" and language == "ko" and temperature == 0
            assert "이어폰" in prompt
            assert file.read(4) == b"RIFF"
            return SimpleNamespace(text=" 이어폰 주세요. ")

    client = SimpleNamespace(audio=SimpleNamespace(transcriptions=Transcriptions()))
    stt = ContextualWhisperSTT(model="whisper-1", client=client)
    pcm = b"\x00\x20" * 3200
    assert stt.transcribe(pcm, build_bias_prompt(["이어폰"])) == "이어폰 주세요."


def test_previous_neuro_pipeline_remains_selectable():
    pipeline = nlu.build_pipeline("rules+neuro")
    assert [name for name, _ in pipeline.stages] == ["rules", "neuro"]


def test_j_need_proposes_item_through_existing_plan():
    parsed = {"intent": "NEED", "need": "listen"}
    goal = final_j.goals.from_intent(parsed)
    plan = plan_goal(goal, parsed)
    assert plan.kind == "PROPOSE" and plan.pending == "earphone"
    accepted = {"intent": "YES"}
    next_goal = final_j.goals.from_intent(accepted, plan.pending)
    assert plan_goal(next_goal, accepted, plan.pending).include == ["earphone"]
