"""Turn one interpreted voice turn into an ExecuteTask goal or a follow-up question.

The interpreters (laya_intent / openai_intent / keyword_intent) return the same dict that
decision.decide() consumes: intent, scope, include, exclude, unlisted_requested, need.

decision.apply() also needs the employee's attendance and stored items. In the ROS design those
belong to task_manager_node (the user is only identified inside ExecuteTask), so this module keeps
only the parts that depend on what was *said*:

  voice intent           -> ExecuteTask.task_type
  CHECK_IN               -> CHECK_IN
  RESUME                 -> RETURN            (ExecuteTask RETURN means "back from going out")
  GO_OUT / CHECK_OUT     -> GO_OUT / CHECK_OUT with include/exclude item lists
  RETURN (items only)    -> RETRIEVE_ITEMS    (new type: hand items back, attendance unchanged)
  NEED -> offer -> YES   -> RETRIEVE_ITEMS
  ARRIVAL / UNKNOWN      -> ask again (attendance is unknown here)

Stock checks, ownership and the badge rules that need DB state stay in task_manager_node.

plan_goal() adds the goal conditions (lockerbot_voice.goals) to a TASK plan; dialogue_node sends them as
ExecuteTask.goal_json so the task manager plans from goals (the old fields stay for compatibility).
"""
from dataclasses import dataclass, field

from .decision import ITEMS, ONTOLOGY

BADGE = "badge"
CATALOG = tuple(key for key in ITEMS if key != BADGE)
MISSING = "요청하신 물품 중 등록되지 않은 물품이 있어요."

TASK_TYPE = {
    "CHECK_IN": "CHECK_IN",
    "RESUME": "RETURN",
    "GO_OUT": "GO_OUT",
    "CHECK_OUT": "CHECK_OUT",
    "RETURN": "RETRIEVE_ITEMS",
}
START_TEXT = {
    "CHECK_IN": "출근 처리를 시작할게요.",
    "RETURN": "복귀 처리를 시작할게요.",
    "GO_OUT": "외출 처리를 시작할게요.",
    "CHECK_OUT": "퇴근 처리를 시작할게요.",
    "RETRIEVE_ITEMS": "물품을 꺼내 드릴게요.",
}


@dataclass
class Plan:
    """kind: TASK (send ExecuteTask), ASK / PROPOSE (speak and listen again), CANCEL (end turn)."""
    kind: str
    reply: str
    task_type: str = ""
    include: list = field(default_factory=list)
    exclude: list = field(default_factory=list)
    return_access_card: bool = False
    pending: str = ""          # item key offered by PROPOSE; the next YES/NO answers it
    goal: dict = None          # goal conditions for ExecuteTask.goal_json (TASK only)

    def item_ids(self, id_map):
        """include/exclude with catalog keys translated to DB item IDs (identity when unmapped)."""
        return ([id_map.get(key, key) for key in self.include],
                [id_map.get(key, key) for key in self.exclude])


def ask(text, pending=""):
    return Plan("ASK", text, pending=pending)


def task(task_type, notes=(), include=(), exclude=(), return_access_card=False):
    reply = " ".join([*notes, START_TEXT[task_type]])
    return Plan("TASK", reply, task_type, list(include), list(exclude), return_access_card)


def ordered(keys):
    return [key for key in ITEMS if key in keys]


def items_for_need(need):
    return [key for key, item in ONTOLOGY["items"].items() if item["purpose"] == need]


def plan_turn(parsed, pending=""):
    """parsed: interpreter output. pending: item key from a previous PROPOSE, else ""."""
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
    if set(ITEMS) <= include and parsed.get("unlisted_requested"):
        # Laya v1 sometimes answers TAKE for every item question (catalog and non-catalog alike),
        # e.g. "이어폰 주고 립밤은 주지 마". Never hand back everything on such an answer.
        return ask("필요한 물품 이름을 다시 말씀해 주세요.")
    if include & exclude:
        return ask("같은 물품을 달라는 요청과 빼 달라는 요청이 있어요. 다시 말씀해 주세요.")
    # GO_OUT / CHECK_OUT with a stated need ("차 가지러 나갔다 올게") also hands that item back.
    include |= set(offers[:1])
    scope = parsed.get("scope") or "DEFAULT"
    notes = [MISSING] if parsed.get("unlisted_requested") else []
    task_type = TASK_TYPE[intent]

    if intent == "CHECK_OUT":
        # The access card always goes back at check-out; it never appears in include/exclude.
        if BADGE in exclude:
            notes.append("퇴근할 때는 출입증을 꼭 돌려드려야 해요.")
        include.discard(BADGE)
        exclude.discard(BADGE)
        if scope == "NONE":
            return task(task_type, notes, exclude=CATALOG)
        if scope == "ONLY":
            if not include:
                return ask("어떤 물품을 돌려드릴까요?")
            return task(task_type, notes, include=ordered(include))
        return task(task_type, notes, exclude=ordered(exclude))   # DEFAULT / ALL: everything else

    return_card = BADGE in include and intent == "GO_OUT"
    if BADGE in include and intent == "RETURN":
        notes.append("출입증은 퇴근할 때 돌려드릴게요.")
    include.discard(BADGE)
    exclude.discard(BADGE)
    if scope == "ALL":
        if include:
            return task(task_type, notes, include=ordered(include), return_access_card=return_card)
        return task(task_type, notes, exclude=ordered(exclude), return_access_card=return_card)

    if intent == "RETURN":
        if not include:
            if notes:
                return ask(" ".join([*notes, "어떤 물품을 돌려드릴까요?"]))
            return ask("어떤 물품을 돌려드릴까요?")
        return task(task_type, notes, include=ordered(include))

    # GO_OUT with DEFAULT / ONLY / NONE: only what was asked for. An empty include list means
    # "every item" in ExecuteTask, so "nothing" is sent as every catalog item excluded.
    if scope == "ONLY" and not include and not return_card:
        return ask("어떤 물품을 돌려드릴까요?")
    if scope == "NONE" or not include:
        return task(task_type, notes, exclude=CATALOG, return_access_card=return_card)
    return task(task_type, notes, include=ordered(include), return_access_card=return_card)


GOAL_TASK_TYPE = {"CHECK_IN": "CHECK_IN", "RESUME": "RETURN", "GO_OUT": "GO_OUT", "CHECK_OUT": "CHECK_OUT"}


def plan_goal(goal, parsed, pending=""):
    """Same dialogue moves as plan_turn (ask / propose / cancel / task), with the goal attached to tasks.
    A Formalizer question (route ASK_USER) is spoken as is."""
    if goal and goal.get("route") == "ASK_USER" and goal.get("question"):
        return ask(goal["question"], pending)
    plan = plan_turn(parsed, pending)
    if plan.kind == "TASK" and goal and goal.get("route") == "TASK":
        plan.goal = {k: goal.get(k) for k in ("route", "macro", "at_end", "always")}
        plan.task_type = GOAL_TASK_TYPE.get(goal.get("macro"), plan.task_type)
    return plan
