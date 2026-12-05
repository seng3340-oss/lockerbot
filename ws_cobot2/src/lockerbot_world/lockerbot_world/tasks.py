"""Goal conditions + world (SPARQL) -> validated planning Problem (ONTOPLAN Task Formalizer -> planner).

A goal is what the LLM (or the rule stage) writes; *how* to reach it is left to the planner:

  {"route": "TASK", "macro": "CHECK_OUT" | "CHECK_IN" | "RESUME" | "ARRIVAL" | "GO_OUT" | null,
   "at_end": [{"pred": "onTray", "item": "earphone"}],   # must hold when the task ends
   "always": [{"pred": "stored", "item": "car_key"}]}    # must hold during the whole task

Predicates are the ontology's lb:GoalPredicate keys:
  at_end onTray x   x goes back to the user (Problem.to_tray)
  at_end stored x   x is not handed back (may be moved aside and put back)
  always stored x   x is not touched at all, not even moved aside (Problem.keep)
Item references: a DB item ID, a kind key (lip, car_key, badge …) or "*" = all of the user's stored
belongings (access card excluded).

Macros are ExecuteTask task types. Their rules live only in the ontology (task_rule, task_goals):
allowed attendance state, `require` goals the user cannot override (access-card rules, with the sentence
to say) and `default` goals that apply unless the user said otherwise. Rejections carry a structured
`diagnosis` so the Planning Manager can hand it back to the LLM instead of only speaking a sentence.

build_problem(world, TaskRequest) keeps the old include/exclude interface: it turns the request into
goals and calls build_problem_from_goals.
"""
from dataclasses import dataclass

from .planner import CARD_HOLDER, PRESENTED, Problem, TRAY

ITEM_KEYS = ("badge", "lip", "earphone", "candy_can", "car_key")
WILDCARD = "*"
MACRO_TASK = {"RESUME": "RETURN"}            # voice macro -> ExecuteTask task type
TASK_MACRO = {"RETURN": "RESUME", "RETRIEVE_ITEMS": None}


class TaskRejected(ValueError):
    def __init__(self, message, diagnosis=None):
        super().__init__(message)
        self.diagnosis = diagnosis or {"code": "REJECTED"}


@dataclass
class TaskRequest:
    user: str
    task_type: str
    include: tuple = ()          # kind keys or DB item IDs
    exclude: tuple = ()
    return_access_card: bool = False
    presented: tuple = ()        # CHECK_IN / RETURN: item IDs the user put on the tray (incl. badge)
    goal: dict = None            # goal conditions (ExecuteTask.goal_json); when set, include/exclude are ignored


def parse_spec(spec):
    """'at_end:onTray:badge' -> ('at_end', 'onTray', 'badge')."""
    when, pred, item = spec.split(":", 2)
    return when, pred, item


def request_goals(request):
    """Old ExecuteTask fields -> goal conditions (same behavior as before goals existed)."""
    at_end = [{"pred": "onTray", "item": ref} for ref in request.include]
    at_end += [{"pred": "stored", "item": ref} for ref in request.exclude]
    if request.return_access_card:
        at_end.append({"pred": "onTray", "item": "badge"})
    if request.task_type == "CHECK_OUT" and request.include:
        at_end.append({"pred": "stored", "item": WILDCARD})          # include list = only these
    macro = TASK_MACRO.get(request.task_type, request.task_type)
    return {"route": "TASK", "macro": macro, "at_end": at_end, "always": []}


def task_type_of(world, user, goal):
    macro = goal.get("macro")
    if macro == "ARRIVAL":
        rows = world.rows("arrival_task", user=user)
        if not rows:
            raise TaskRejected("출근인지 복귀인지 알 수 없어요", {"code": "ARRIVAL_AMBIGUOUS"})
        return rows[0]["task"]
    if not macro:
        return "RETRIEVE_ITEMS"
    return MACRO_TASK.get(macro, macro)


def build_problem(world, request: TaskRequest, costs=None):
    """Returns (Problem, names, notes). Raises TaskRejected when the rules forbid the task."""
    goal = request.goal or request_goals(request)
    return build_problem_from_goals(world, request.user, goal, request.presented, costs)


def build_problem_from_goals(world, user, goal, presented=(), costs=None):
    """Returns (Problem, names, notes). Raises TaskRejected (with .diagnosis) when the goal cannot be planned."""
    task = task_type_of(world, user, goal)
    rules = world.rows("task_rule", task=task)
    if not rules:
        raise TaskRejected(f"알 수 없는 업무: {task}", {"code": "UNKNOWN_TASK", "task": task})
    state = world.attendance(user)
    if state is None:
        raise TaskRejected(f"등록되지 않은 사용자: {user}", {"code": "UNKNOWN_USER"})
    allowed = {r["allowed"] for r in rules if r["allowed"]}
    if state not in allowed:
        raise TaskRejected(f"{task}은(는) {state} 상태에서 할 수 없어요 (가능: {sorted(allowed)})",
                           {"code": "WRONG_STATE", "task": task, "state": state, "allowed": sorted(allowed)})

    stored = {row["item"]: row for row in world.rows("stored_items", user=user)}
    names = {item: row["name"] for item, row in stored.items()}
    badges = {item for item, row in stored.items() if row["kind"] == "badge"}
    belongings = set(stored) - badges

    def resolve(ref, strict):
        if ref == WILDCARD:
            return set(belongings)
        if ref == "presented":
            return set(presented)
        if ref in stored:
            return {ref}
        if ref in ITEM_KEYS:
            ids = {row["item"] for row in world.rows("items_of_kind", user=user, kind=ref)}
            if strict and not ids:
                raise TaskRejected(f"보관 중이 아닌 물품: {ref}", {"code": "NOT_STORED", "item": ref})
            return ids
        if strict:
            raise TaskRejected(f"알 수 없거나 보관 중이 아닌 물품: {ref}", {"code": "NOT_STORED", "item": ref})
        return set()

    # user goals: explicit items beat wildcards; at_end onTray must name something that is stored
    tray, notray, keep = {"exp": set(), "wild": set()}, {"exp": set(), "wild": set()}, {"exp": set(), "wild": set()}
    for when in ("at_end", "always"):
        for cond in goal.get(when) or []:
            pred, ref = cond["pred"], cond["item"]
            target = {("at_end", "onTray"): tray, ("at_end", "stored"): notray,
                      ("always", "stored"): keep}.get((when, pred))
            if target is None:
                raise TaskRejected(f"쓸 수 없는 목표: {when} {pred}", {"code": "BAD_GOAL", "when": when, "pred": pred})
            target["wild" if ref == WILDCARD else "exp"] |= resolve(ref, strict=target is tray)
    notes = []

    macro_goals = world.rows("task_goals", task=task)
    # Explicit INCLUDE_ONLY selection_mode (e.g. "퇴근할게 차키랑 립밤만 줘") suppresses macro default '*'
    explicit_include_only = goal.get("selection_mode") == "INCLUDE_ONLY" and bool(tray["exp"])
    for row in macro_goals:
        if row["strength"] != "default":
            continue
        when, pred, ref = parse_spec(row["goal"])
        if (when, pred) == ("at_end", "onTray") and not (notray["wild"] or keep["wild"] or explicit_include_only):
            (tray["wild"] if ref == WILDCARD else tray["exp"]).update(resolve(ref, strict=False))

    conflict = tray["exp"] & (notray["exp"] | keep["exp"])
    if conflict:
        raise TaskRejected("같은 물품이 포함과 제외에 모두 있어요", {"code": "CONFLICT", "items": sorted(conflict)})
    to_tray = tray["exp"] | (tray["wild"] - notray["exp"] - keep["exp"])
    hard_keep = keep["exp"] | (keep["wild"] - tray["exp"])
    to_tray -= hard_keep | (notray["wild"] - tray["exp"])

    to_store = set()
    for row in macro_goals:
        if row["strength"] != "require":
            continue
        when, pred, ref = parse_spec(row["goal"])
        targets = badges if ref == "badge" else resolve(ref, strict=False)
        if (when, pred) == ("at_end", "onTray"):
            if not targets:
                raise TaskRejected(row["missing"] or f"{ref}이(가) 없어요", {"code": "NOT_STORED", "item": ref})
            if targets & (notray["exp"] | hard_keep) and row["note"]:
                notes.append(row["note"])
            to_tray |= targets
            hard_keep -= targets
        elif (when, pred) == ("always", "stored"):
            if targets & to_tray and row["note"]:
                notes.append(row["note"])
            to_tray -= targets
            hard_keep |= targets
        elif (when, pred, ref) == ("at_end", "stored", "presented"):
            to_store |= targets
    if task == "RETRIEVE_ITEMS" and not to_tray:
        raise TaskRejected("돌려드릴 물품을 찾지 못했어요", {"code": "NOTHING_TO_DO"})

    items = {item: row["location"] for item, row in stored.items()}
    if to_store:
        for item in to_store:
            items[item] = PRESENTED
            names.setdefault(item, item)
        badges |= {i for i in to_store if i.endswith("card") or i.endswith("badge")}

    locations = world.rows("locations")
    names.update({r["location"]: r["label"] for r in locations})
    drawers = {r["location"]: int(r["capacity"]) for r in locations if r["type"] == "Drawer"}
    capacity = {r["location"]: int(r["capacity"]) for r in locations}
    occludes = frozenset(pair for pair in world.runtime["occludes"] if pair[0] in items and pair[1] in items)
    catalog = {r["action"]: r["duration"] for r in world.rows("action_catalog")}
    homes = {item: world.home_of(item) for item in items if world.home_of(item)}
    problem = Problem(items=items, drawers=drawers, to_tray=frozenset(to_tray), to_store=frozenset(to_store),
                      badges=frozenset(badges), occludes=occludes,
                      tray_capacity=capacity.get(TRAY, 3), temp_capacity=capacity.get("temp:1", 2),
                      costs={**catalog, **(costs or {})}, keep=frozenset(hard_keep & set(items)), homes=homes)
    # Items elsewhere (card holder for badges not requested, user's hands) are simply untouched.
    for item, loc in list(problem.items.items()):
        if loc not in drawers and loc not in (TRAY, CARD_HOLDER, PRESENTED, "temp:1"):
            problem.items[item] = loc
    return problem, names, notes
