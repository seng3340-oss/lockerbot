"""Custody policy (decision.py, moved unchanged from WakeupWord_STT_LLM_v1) with a fake interpreter."""
import pytest

from lockerbot_voice.decision import ITEMS, World, apply, decide

ALL = ("badge", "lip", "earphone", "candy_can", "car_key")


def world(attendance="AT_WORK", stored=ALL):
    return World(attendance, tuple(stored))


def fixed(parsed):
    """Interpreter stub that always returns `parsed` and records the context it got."""
    calls = []

    def interpret(context):
        calls.append(context)
        return parsed
    interpret.calls = calls
    return interpret


def test_catalog_contains_badge_and_ontology_items():
    assert list(ITEMS) == ["badge", "lip", "earphone", "candy_can", "car_key"]


def test_world_from_message_validates_and_orders():
    w = World.from_message({"attendance": "AT_WORK", "stored": ["car_key", "badge"]})
    assert w.stored == ("badge", "car_key")
    with pytest.raises(ValueError):
        World.from_message({"attendance": "SLEEPING", "stored": []})
    with pytest.raises(ValueError):
        World.from_message({"attendance": "AT_WORK", "stored": ["umbrella"]})


def test_check_in_only_when_off_duty():
    assert decide("출근했어", world("OFF_DUTY"), None, fixed({"intent": "CHECK_IN"}))["action"] == "CHECK_IN"
    assert decide("출근했어", world("AT_WORK"), None, fixed({"intent": "CHECK_IN"}))["action"] == "ASK"


@pytest.mark.parametrize("attendance, action", [("OFF_DUTY", "CHECK_IN"), ("OUTSIDE", "RESUME"),
                                                ("AT_WORK", "ASK")])
def test_arrival_resolved_by_attendance(attendance, action):
    assert decide("나 왔어", world(attendance), None, fixed({"intent": "ARRIVAL"}))["action"] == action


def test_return_only_requested_item_and_respects_exclude():
    parsed = {"intent": "RETURN", "scope": "ONLY", "include": ["earphone"], "exclude": ["lip"]}
    plan = decide("나 이어폰 주고 립밤은 주지 마", world(), None, fixed(parsed))
    assert plan["action"] == "RETURN" and plan["items"] == ["earphone"]


def test_return_never_hands_back_badge_before_check_out():
    parsed = {"intent": "RETURN", "scope": "ONLY", "include": ["badge", "lip"]}
    plan = decide("출입증이랑 립밤 줘", world(), None, fixed(parsed))
    assert plan["items"] == ["lip"]
    assert "출입증은 퇴근할 때" in plan["reply"]


def test_check_out_returns_everything_including_badge():
    plan = decide("퇴근할게", world(), None, fixed({"intent": "CHECK_OUT", "scope": "DEFAULT"}))
    assert plan["action"] == "CHECK_OUT" and plan["items"] == list(ALL)


def test_check_out_keeps_badge_even_if_excluded():
    parsed = {"intent": "CHECK_OUT", "scope": "ALL", "exclude": ["badge", "lip"]}
    plan = decide("퇴근할게. 출입증이랑 립밤은 빼 줘", world(), None, fixed(parsed))
    assert "badge" in plan["items"] and "lip" not in plan["items"]
    assert "출입증을 꼭" in plan["reply"]


def test_check_out_held_without_stored_badge():
    plan = decide("퇴근", world(stored=("lip",)), None, fixed({"intent": "CHECK_OUT"}))
    assert plan["action"] == "HOLD"


def test_go_out_without_items():
    plan = decide("잠깐 나갔다 올게", world(), None, fixed({"intent": "GO_OUT", "scope": "DEFAULT"}))
    assert plan["action"] == "GO_OUT" and plan["items"] == []


def test_need_proposes_stored_item_then_yes_returns_it():
    plan = decide("입술이 건조해", world(), None, fixed({"intent": "NEED", "need": "lip_care"}))
    assert plan["action"] == "PROPOSE" and plan["pending"] == "lip"
    # Short confirmations are handled by regex without calling the model.
    interpret = fixed({"intent": "UNKNOWN"})
    plan = decide("응 꺼내줘", world(), "lip", interpret)
    assert plan["action"] == "RETURN" and plan["items"] == ["lip"] and interpret.calls == []
    assert decide("아니", world(), "lip", interpret)["action"] == "CANCEL"


def test_need_for_missing_item_is_unavailable():
    plan = decide("입술이 건조해", world(stored=("badge",)), None, fixed({"intent": "NEED", "need": "lip_care"}))
    assert plan["action"] == "UNAVAILABLE"


def test_bare_yes_without_offer_is_unknown():
    assert decide("응", world(), None, fixed({"intent": "YES"}))["action"] == "ASK"


def test_conflicting_include_and_exclude_asks_again():
    parsed = {"intent": "RETURN", "scope": "ONLY", "include": ["lip"], "exclude": ["lip"]}
    assert decide("립밤 줘 립밤 빼", world(), None, fixed(parsed))["action"] == "ASK"


def test_interpreter_receives_world_catalog_and_offer():
    interpret = fixed({"intent": "UNKNOWN"})
    decide("뭐라고?", world(), "earphone", interpret, use_model_for_confirmation=True)
    context = interpret.calls[0]
    assert context["transcript"] == "뭐라고?" and context["pending_offer"] == "이어폰"
    assert context["world"]["attendance"] == "AT_WORK" and "lip" in context["catalog"]


def test_apply_unknown_keeps_pending_offer():
    assert apply(world(), {"action": "UNKNOWN"}, "lip")["pending"] == "lip"
