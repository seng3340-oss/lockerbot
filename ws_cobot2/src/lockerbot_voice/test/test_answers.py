"""Answers to DialogueContext questions and the offline keyword interpreter."""
import pytest

from lockerbot_voice.answers import judge_yes_no, mentioned_items, select_items, short_answer
from lockerbot_voice.keyword_intent import keyword_interpreter
from lockerbot_voice.task_mapping import plan_turn


@pytest.mark.parametrize("text", ["네", "응", "예 가져가세요", "네, 가져가도 돼요", "좋아요", "그래 부탁해",
                                  "네 진행해 주세요", "네 그렇게 해 주세요"])
def test_yes(text):
    assert short_answer(text) == "YES"


@pytest.mark.parametrize("text", ["아니요", "아뇨", "싫어", "됐어요", "괜찮아요", "하지 마"])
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
