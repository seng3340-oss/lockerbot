"""평가에 사용한 J의 Goal 변환과 반환 범위 정규화."""

from .decision import ITEMS
from .goals import BADGE, WILDCARD, cond, given_items, goal, items_for_need, kept_items

def from_intent(parsed, pending=None):
    """Older interpreter output (intent/scope/include/exclude/need) -> goal conditions."""
    intent = (parsed or {}).get("intent", "UNKNOWN")
    include = [k for k in (parsed.get("include") or []) if k in ITEMS]
    exclude = [k for k in (parsed.get("exclude") or []) if k in ITEMS]
    scope = parsed.get("scope") or "DEFAULT"
    need = parsed.get("need")
    if intent == "QUERY":
        return {**goal("QUERY"), "about": include}
    if intent == "CANCEL" or (intent == "NO" and pending):
        return goal("CANCEL")
    if intent == "YES" and pending:
        return goal("TASK", at_end=[cond("onTray", pending)])
    if intent == "NEED":
        offers = items_for_need(need)
        return goal("OFFER", at_end=[cond("onTray", offers[0])]) if offers else goal("ASK_USER")
    if intent in ("CHECK_IN", "RESUME", "ARRIVAL"):
        return goal("TASK", intent)
    if intent not in ("GO_OUT", "CHECK_OUT", "RETURN"):
        return goal("ASK_USER")
    macro = None if intent == "RETURN" else intent
    if intent == "RETURN" and not include and scope != "ALL":
        return goal("ASK_USER")
    give = list(include) + [k for k in items_for_need(need)[:1] if k not in include and intent == "GO_OUT"]
    at_end = [cond("onTray", k) for k in give]
    at_end += [cond("stored", k) for k in exclude if k not in give]
    if scope == "ALL" and (intent != "CHECK_OUT" or give):
        at_end.append(cond("onTray", WILDCARD))
    if (scope == "ONLY" and intent == "CHECK_OUT") or scope == "NONE":
        at_end.append(cond("stored", WILDCARD))
    return goal("TASK", macro, at_end)


def normalize_return(parsed, g=None):
    """반환 범위를 의도와 목표에 동일하게 반영한다."""
    intent = parsed.get("intent")
    if intent not in ("CHECK_OUT", "GO_OUT", "RETURN"):
        return parsed, g
    if g and g.get("route") != "TASK":
        return parsed, g

    include = set(parsed.get("include") or [])
    exclude = set(parsed.get("exclude") or [])
    if parsed.get("unlisted_requested") or (include | exclude) - set(ITEMS) or include & exclude:
        question = "요청하신 물품을 확인할 수 없어요. 돌려드릴 물품을 다시 말씀해 주세요."
        return {"intent": "UNKNOWN"}, goal("ASK_USER", question=question)
    if intent != "CHECK_OUT":
        return parsed, g

    scope = parsed.get("scope") or "DEFAULT"
    give = given_items(g)
    keep = kept_items(g)
    if (WILDCARD in give and WILDCARD in keep) or (scope == "NONE" and include):
        return {"intent": "UNKNOWN"}, goal("ASK_USER", question="어떤 물품을 돌려드릴까요?")
    if scope != "ALL" and WILDCARD not in give and (include or give):
        parsed = {**parsed, "scope": "ONLY"}
        if g and WILDCARD not in keep:
            g = {**g, "at_end": [*g.get("at_end", []), cond("stored", WILDCARD)]}
    return parsed, g
