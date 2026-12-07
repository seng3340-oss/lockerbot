"""Answers to DialogueContext questions and the offline keyword interpreter."""
import pytest

from lockerbot_voice.answers import (format_item_location_query, format_stored_locations, judge_yes_no,
                                   mentioned_items, select_items, short_answer)
from lockerbot_voice.keyword_intent import keyword_interpreter
from lockerbot_voice.task_mapping import plan_turn


@pytest.mark.parametrize("text", ["네", "응", "예 가져가세요", "네, 가져가도 돼요", "어 가져가", "가져가",
                                  "보관해줘", "승인", "수락할게요", "좋아요", "그래 부탁해",
                                  "네 진행해 주세요", "네 그렇게 해 주세요"])
def test_yes(text):
    assert short_answer(text) == "YES"


@pytest.mark.parametrize("text", ["아니요", "아뇨", "싫어", "됐어요", "괜찮아요", "하지 마", "거절", "안 맡길게요"])
def test_no(text):
    assert short_answer(text) == "NO"


@pytest.mark.parametrize("text", ["글쎄", "출근했어", "", "네 근데 이어폰만", "네 립밤 말고 차키", "응 안 해도 돼"])
def test_unclear_without_model(text):
    assert judge_yes_no(text) is None


def test_unclear_uses_router_with_question():
    class Router:
        def predict(self, state, questions, model):
            self.state = state
            return {"answers": {"answer": {"choice": "NO"}}}
    router = Router()
    assert judge_yes_no("음 그건 좀", "출입증을 가져가도 될까요?", router) == "NO"
    assert router.state["직전 질문"] == "출입증을 가져가도 될까요?"


def test_item_aliases_and_selection():
    assert mentioned_items("자동차 열쇠랑 입술 보호제 줘") == ["lip", "car_key"]
    assert select_items("차키만", ["item-1", "car_key"], {}) == ["car_key"]
    assert select_items("립밤", ["item-lip"], {"lip": "item-lip"}) == ["item-lip"]


@pytest.mark.parametrize("text, task_type", [
    ("출근했어", "CHECK_IN"), ("외출 갔다 왔어", "RETURN"), ("퇴근할게", "CHECK_OUT"),
    ("잠깐 나갔다 올게", "GO_OUT"), ("이어폰 줘", "RETRIEVE_ITEMS")])
def test_keyword_interpreter_end_to_end(text, task_type):
    plan = plan_turn(keyword_interpreter({"transcript": text}))
    assert (plan.kind, plan.task_type) == ("TASK", task_type)


def test_keyword_interpreter_exclusion_and_need():
    parsed = keyword_interpreter({"transcript": "퇴근할게 립밤은 빼 줘"})
    assert parsed["intent"] == "CHECK_OUT" and parsed["exclude"] == ["lip"]
    assert keyword_interpreter({"transcript": "입술이 건조해"}) == {"intent": "NEED", "need": "lip_care"}
    assert keyword_interpreter({"transcript": "응", "pending_offer": "립밤"}) == {"intent": "YES"}


def test_format_stored_locations_handles_all_drawer_and_badge_combinations():
    locs = {
        "cabinet-top:temporary": "출입증 수납함",
        "drawer:main:level:1": "1층 서랍",
        "drawer:main:level:2": "2층 서랍",
    }
    badge = {"kind": "badge", "name": "출입증", "location": "cabinet-top:temporary"}
    car_key = {"kind": "car_key", "name": "차키", "location": "drawer:main:level:1"}
    lip = {"kind": "lip", "name": "립밤", "location": "drawer:main:level:1"}
    earphone2 = {"kind": "earphone", "name": "이어폰", "location": "drawer:main:level:2"}
    candy2 = {"kind": "candy_can", "name": "사탕캔", "location": "drawer:main:level:2"}

    assert format_stored_locations([], locs) == "현재 보관 중인 물품이 없어요."
    assert format_stored_locations([badge], locs) == "출입증은 출입증 수납함에 보관 중이에요."
    assert format_stored_locations([car_key], locs) == "차키는 1층 서랍에 보관 중이에요."
    assert format_stored_locations([car_key, lip], locs) == "립밤과 차키는 1층 서랍에 보관 중이에요."
    assert format_stored_locations([earphone2], locs) == "이어폰은 2층 서랍에 보관 중이에요."
    assert (format_stored_locations([badge, car_key], locs)
            == "출입증은 출입증 수납함에 있고, 차키는 1층 서랍에 보관 중이에요.")
    assert (format_stored_locations([badge, earphone2], locs)
            == "출입증은 출입증 수납함에 있고, 이어폰은 2층 서랍에 보관 중이에요.")
    assert (format_stored_locations([earphone2, car_key], locs)
            == "차키는 1층 서랍에 있고, 이어폰은 2층 서랍에 보관 중이에요.")
    assert (format_stored_locations([earphone2, badge, car_key, candy2], locs)
            == "출입증은 출입증 수납함에 있고, 차키는 1층 서랍에, 이어폰과 사탕캔은 2층 서랍에 보관 중이에요.")


def test_format_item_location_query_reports_found_and_missing():
    rows = [
        {"kind": "car_key", "name": "차키", "loc_label": "1층 서랍"},
        {"kind": "lip", "name": "립밤", "loc_label": "2층 서랍"},
    ]
    assert format_item_location_query(rows, ["car_key"]) == "차키는 1층 서랍에 보관 중이에요."
    assert (format_item_location_query(rows, ["car_key", "lip", "earphone"])
            == "차키는 1층 서랍에 있고, 립밤은 2층 서랍에 보관 중이에요. 이어폰은 현재 보관 중이 아니에요.")


def test_format_location_query_normalizes_db_ids_badge_slots_and_tray_items():
    rows = [
        {"kind": "badge", "name": "jihwan_card", "location": "badge-slot:jihwan"},
        {"kind": "lip", "name": "lip_balm", "location": "drawer:main:level:1"},
        {"kind": "earphone", "name": "ear_phone_case", "location": "drawer:main:level:2"},
    ]
    assert (format_item_location_query(rows, ["lip", "earphone"])
            == "립밤은 1층 서랍에 있고, 이어폰은 2층 서랍에 보관 중이에요.")
    assert (format_stored_locations(rows)
            == "출입증은 출입증 수납함에 있고, 립밤은 1층 서랍에, 이어폰은 2층 서랍에 보관 중이에요.")
    assert (format_item_location_query(rows[:2], ["lip", "earphone"], tray_kinds=["earphone"])
            == "립밤은 1층 서랍에 보관 중이에요. 이어폰은 현재 반환 트레이에 놓여 있어요.")
