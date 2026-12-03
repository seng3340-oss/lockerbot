"""Voice intent -> ExecuteTask goal fields (task_mapping.plan_turn)."""
import pytest

from lockerbot_voice.task_mapping import CATALOG, plan_turn


def p(intent, **kw):
    return {"intent": intent, **kw}


@pytest.mark.parametrize("intent, task_type", [("CHECK_IN", "CHECK_IN"), ("RESUME", "RETURN")])
def test_attendance_only_tasks_send_no_items(intent, task_type):
    plan = plan_turn(p(intent))
    assert (plan.kind, plan.task_type, plan.include, plan.exclude) == ("TASK", task_type, [], [])


def test_voice_return_maps_to_retrieve_items():
    plan = plan_turn(p("RETURN", scope="ONLY", include=["earphone"], exclude=["lip"]))
    assert (plan.kind, plan.task_type, plan.include) == ("TASK", "RETRIEVE_ITEMS", ["earphone"])


def test_retrieve_drops_badge_and_explains():
    plan = plan_turn(p("RETURN", scope="ONLY", include=["badge", "lip"]))
    assert plan.include == ["lip"] and not plan.return_access_card
    assert "출입증은 퇴근할 때" in plan.reply


def test_retrieve_without_items_asks_which():
    assert plan_turn(p("RETURN", scope="DEFAULT", include=[])).kind == "ASK"


def test_retrieve_all_except():
    plan = plan_turn(p("RETURN", scope="ALL", exclude=["lip"]))
    assert (plan.task_type, plan.include, plan.exclude) == ("RETRIEVE_ITEMS", [], ["lip"])


def test_need_offer_then_yes_retrieves_offered_item():
    offer = plan_turn(p("NEED", need="lip_care"))
    assert offer.kind == "PROPOSE" and offer.pending == "lip"
    plan = plan_turn(p("YES"), offer.pending)
    assert (plan.kind, plan.task_type, plan.include) == ("TASK", "RETRIEVE_ITEMS", ["lip"])
    assert plan_turn(p("NO"), offer.pending).kind == "CANCEL"


def test_need_without_matching_item_asks():
    assert plan_turn(p("NEED", need="unknown_purpose")).kind == "ASK"


def test_go_out_with_badge_sets_return_access_card():
    plan = plan_turn(p("GO_OUT", scope="ONLY", include=["badge", "car_key"]))
    assert (plan.task_type, plan.include, plan.return_access_card) == ("GO_OUT", ["car_key"], True)
    assert "badge" not in plan.include + plan.exclude


def test_go_out_without_items_excludes_every_item():
    # Empty include means "all items" in ExecuteTask, so "nothing" is all excluded.
    plan = plan_turn(p("GO_OUT", scope="DEFAULT"))
    assert (plan.include, plan.exclude, plan.return_access_card) == ([], list(CATALOG), False)


def test_go_out_with_need_hands_back_that_item():
    plan = plan_turn(p("GO_OUT", scope="DEFAULT", need="drive"))
    assert plan.include == ["car_key"]


def test_check_out_returns_all_but_excluded_and_never_lists_badge():
    plan = plan_turn(p("CHECK_OUT", scope="ALL", exclude=["badge", "lip"]))
    assert (plan.task_type, plan.include, plan.exclude) == ("CHECK_OUT", [], ["lip"])
    assert "출입증을 꼭" in plan.reply


def test_check_out_none_keeps_items_but_badge_policy_is_server_side():
    plan = plan_turn(p("CHECK_OUT", scope="NONE"))
    assert plan.exclude == list(CATALOG)


def test_conflict_and_unknown_and_arrival_ask_again():
    assert plan_turn(p("RETURN", scope="ONLY", include=["lip"], exclude=["lip"])).kind == "ASK"
    assert plan_turn(p("UNKNOWN")).kind == "ASK"
    assert plan_turn(p("YES")).kind == "ASK"          # yes without an offer
    assert plan_turn(p("ARRIVAL")).kind == "ASK"      # attendance unknown to dialogue_node


def test_everything_requested_including_unlisted_is_not_trusted():
    # Real Laya v1 output for "이어폰 주고 립밤은 주지 마".
    parsed = p("RETURN", scope="ONLY", include=["badge", "lip", "earphone", "candy_can", "car_key"],
               exclude=[], unlisted_requested=["우산", "지갑", "가방", "물병"])
    assert plan_turn(parsed).kind == "ASK"


def test_item_id_map_translates_only_mapped_keys():
    plan = plan_turn(p("RETURN", scope="ONLY", include=["lip", "car_key"]))
    assert plan.item_ids({"lip": "item-7"}) == (["item-7", "car_key"], [])
