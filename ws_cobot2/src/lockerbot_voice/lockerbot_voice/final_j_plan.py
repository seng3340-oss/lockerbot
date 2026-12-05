"""J 평가와 동일한 변환을 기존 Plan 인터페이스로 제공한다."""

from . import final_j_goals as goals
from .decision import ITEMS
from .task_mapping import (
    BADGE, CATALOG, GOAL_TASK_TYPE, TASK_TYPE, Plan, ask, items_for_need, ordered, task,
)

def plan_turn(parsed, pending=""):
    """parsed: interpreter output. pending: item key from a previous PROPOSE, else ""."""
    parsed, rejected = goals.normalize_return(parsed)
    if rejected:
        return ask(rejected["question"], pending)
    intent = parsed.get("intent", "UNKNOWN")
    if intent == "QUERY":
        return Plan("QUERY", "조회 요청으로 이해했어요.", include=ordered(parsed.get("include") or []))
    if intent == "CANCEL":
        return Plan("CANCEL", "알겠어요. 이번 요청은 취소할게요.")
    if intent == "YES" and pending:
        return task("RETRIEVE_ITEMS", include=[pending])
    if intent == "NO" and pending:
        return Plan("CANCEL", "알겠어요. 물품은 그대로 보관할게요.")
    if intent in {"YES", "NO", "UNKNOWN"} or intent not in {*TASK_TYPE, "NEED", "ARRIVAL"}:
        return ask("어떤 용건인지 다시 말씀해 주세요.", pending)
    if intent == "ARRIVAL":
        return ask("출근이세요, 아니면 외출하고 복귀하신 건가요?")
    if intent == "CHECK_IN":
        return task("CHECK_IN")
    if intent == "RESUME":
        return task("RETURN")

    need = parsed.get("need")
    offers = items_for_need(need) if need else []
    if intent == "NEED":
        if not offers:
            return ask("어떤 물품이 필요하세요?")
        offer = offers[0]
        return Plan("PROPOSE", f"맡겨 두신 {ITEMS[offer]}, 꺼내 드릴까요?", pending=offer)

    include = set(parsed.get("include") or [])
    exclude = set(parsed.get("exclude") or [])
    # GO_OUT / CHECK_OUT with a stated need ("차 가지러 나갔다 올게") also hands that item back.
    include |= set(offers[:1])
    scope = parsed.get("scope") or "DEFAULT"
    notes = []
    task_type = TASK_TYPE[intent]

    if intent == "CHECK_OUT":
        # The access card always goes back at check-out; it never appears in include/exclude.
        if BADGE in exclude:
            notes.append("퇴근할 때는 출입증을 꼭 돌려드려야 해요.")
        badge_requested = BADGE in include
        include.discard(BADGE)
        exclude.discard(BADGE)
        if scope == "NONE" or (scope == "ONLY" and badge_requested and not include):
            return task(task_type, notes, exclude=[goals.WILDCARD])
        if scope == "ONLY":
            if not include:
                return ask("어떤 물품을 돌려드릴까요?")
            return task(task_type, notes, include=ordered(include), exclude=ordered(exclude))
        return task(task_type, notes, exclude=ordered(exclude))   # DEFAULT / ALL: everything else

    return_card = BADGE in include and intent == "GO_OUT"
    if BADGE in include and intent == "RETURN":
        notes.append("출입증은 퇴근할 때 돌려드릴게요.")
    include.discard(BADGE)
    exclude.discard(BADGE)
    if scope == "ALL":
        return task(task_type, notes, include=[goals.WILDCARD], exclude=ordered(exclude),
                    return_access_card=return_card)

    if intent == "RETURN":
        if not include:
            if notes:
                return ask(f"{notes[0]} 어떤 물품을 돌려드릴까요?")
            return ask("어떤 물품을 돌려드릴까요?")
        return task(task_type, notes, include=ordered(include), exclude=ordered(exclude))

    # GO_OUT with DEFAULT / ONLY / NONE: only what was asked for. An empty include list means
    # "every item" in ExecuteTask, so "nothing" is sent as every catalog item excluded.
    if scope == "ONLY" and not include and not return_card:
        return ask("어떤 물품을 돌려드릴까요?")
    if scope == "NONE" or not include:
        return task(task_type, notes, exclude=CATALOG, return_access_card=return_card)
    return task(task_type, notes, include=ordered(include), exclude=ordered(exclude),
                return_access_card=return_card)


def plan_goal(goal, parsed, pending=""):
    """Same dialogue moves as plan_turn (ask / propose / cancel / task), with the goal attached to tasks.
    A Formalizer question (route ASK_USER) is spoken as is."""
    parsed, goal = goals.normalize_return(parsed, goal)
    if goal and goal.get("route") == "ASK_USER":
        return ask(goal.get("question") or "어떤 용건인지 다시 말씀해 주세요.", pending)
    # plan_turn도 단독 호출되므로 명시적 전체 범위를 호환 필드에 전달한다.
    if goals.WILDCARD in goals.given_items(goal):
        parsed = {**parsed, "scope": "ALL"}
    plan = plan_turn(parsed, pending)
    if plan.kind == "TASK" and goal and goal.get("route") == "TASK":
        plan.goal = {k: goal.get(k) for k in ("route", "macro", "at_end", "always")}
        plan.task_type = GOAL_TASK_TYPE.get(goal.get("macro"), plan.task_type)
    return plan
