"""ExecuteTask request + world (SPARQL) -> validated planning Problem.

Voice sends catalog kind keys (lip, car_key …) in include/exclude because it cannot know DB item
IDs before the user is identified; this module resolves them to the user's stored item IDs with
the `items_of_kind` query and applies the task rules stored in the ontology (`task_rule`):
allowed attendance state, badge policy, which items go back.
"""
from dataclasses import dataclass

from .planner import CARD_HOLDER, PRESENTED, Problem, TRAY

ITEM_KEYS = ("badge", "lip", "earphone", "candy_can", "car_key")


class TaskRejected(ValueError):
    pass


@dataclass
class TaskRequest:
    user: str
    task_type: str
    include: tuple = ()          # kind keys or DB item IDs
    exclude: tuple = ()
    return_access_card: bool = False
    presented: tuple = ()        # CHECK_IN / RETURN: item IDs the user put on the tray (incl. badge)


def _resolve(world, user, refs):
    """kind keys or item IDs -> stored item IDs of this user."""
    stored = {row["item"]: row for row in world.rows("stored_items", user=user)}
    ids = []
    for ref in refs:
        if ref in stored:
            ids.append(ref)
        elif ref in ITEM_KEYS:
            ids += [row["item"] for row in world.rows("items_of_kind", user=user, kind=ref)]
        else:
            raise TaskRejected(f"알 수 없거나 보관 중이 아닌 물품: {ref}")
    return ids


def build_problem(world, request: TaskRequest, costs=None):
    """Returns (Problem, names, notes). Raises TaskRejected when the rules forbid the task."""
    rules = world.rows("task_rule", task=request.task_type)
    if not rules:
        raise TaskRejected(f"알 수 없는 업무: {request.task_type}")
    state = world.attendance(request.user)
    if state is None:
        raise TaskRejected(f"등록되지 않은 사용자: {request.user}")
    allowed = {r["allowed"] for r in rules if r["allowed"]}
    if state not in allowed:
        raise TaskRejected(f"{request.task_type}은(는) {state} 상태에서 할 수 없어요 (가능: {sorted(allowed)})")
    rule = rules[0]

    stored = {row["item"]: row for row in world.rows("stored_items", user=request.user)}
    names = {item: row["name"] for item, row in stored.items()}
    badges = {item for item, row in stored.items() if row["kind"] == "badge"}
    include = set(_resolve(world, request.user, request.include))
    exclude = set(_resolve(world, request.user, request.exclude))
    if include & exclude:
        raise TaskRejected("같은 물품이 포함과 제외에 모두 있어요")
    notes = []

    belongings = {i for i in stored if i not in badges}
    if rule["returns"] == "ALL_BUT_EXCLUDED":
        to_tray = (include or belongings) - exclude - badges
    elif rule["returns"] == "SELECTED":
        to_tray = include - badges
    else:
        to_tray = set()
    if rule["badge"] == "MUST_RETURN":
        if not badges:
            raise TaskRejected("보관된 출입증이 없어 퇴근을 진행할 수 없어요")
        if badges & exclude:
            notes.append("퇴근할 때는 출입증을 꼭 돌려드려야 해요.")
        to_tray |= badges
    elif rule["badge"] == "MAY_RETURN" and (request.return_access_card or badges & include):
        to_tray |= badges
    elif badges & include:
        notes.append("출입증은 퇴근할 때 돌려드릴게요.")
    if rule["returns"] == "SELECTED" and not to_tray and request.task_type == "RETRIEVE_ITEMS":
        raise TaskRejected("돌려드릴 물품을 찾지 못했어요")

    items = {item: row["location"] for item, row in stored.items()}
    to_store = set()
    if rule["stores"]:
        for item in request.presented:
            items[item] = PRESENTED
            to_store.add(item)
            names.setdefault(item, item)
        badges |= {i for i in request.presented if i.endswith("card") or i.endswith("badge")}

    locations = world.rows("locations")
    names.update({r["location"]: r["label"] for r in locations})
    drawers = {r["location"]: int(r["capacity"]) for r in locations if r["type"] == "Drawer"}
    capacity = {r["location"]: int(r["capacity"]) for r in locations}
    occludes = frozenset(pair for pair in world.runtime["occludes"] if pair[0] in items and pair[1] in items)
    catalog = {r["action"]: r["duration"] for r in world.rows("action_catalog")}
    problem = Problem(items=items, drawers=drawers, to_tray=frozenset(to_tray), to_store=frozenset(to_store),
                      badges=frozenset(badges), occludes=occludes,
                      tray_capacity=capacity.get(TRAY, 3), temp_capacity=capacity.get("temp:1", 2),
                      costs={**catalog, **(costs or {})})
    # Items elsewhere (card holder for badges not requested, user's hands) are simply untouched.
    for item, loc in list(problem.items.items()):
        if loc not in drawers and loc not in (TRAY, CARD_HOLDER, PRESENTED, "temp:1"):
            problem.items[item] = loc
    return problem, names, notes
