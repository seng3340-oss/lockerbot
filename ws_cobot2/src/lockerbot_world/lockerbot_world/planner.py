"""Symbolic action planner: BFS (fewest steps) and A* (least time) over the locker world.

State   = where every relevant item is + which drawer is open (at most one at a time).
Actions = ExecuteRobotStep-level steps whose costs come from the ontology (action_catalog):
          OPEN_DRAWER, CLOSE_DRAWER, RETURN_ITEM, STORE_ITEM, TEMP_MOVE_ITEM, RESTORE_ITEM,
          RETURN_BADGE, STORE_BADGE.
Goal    = requested items on the tray, items to store inside a drawer / card holder, nothing left
          in the temp area, every drawer closed.

Why search instead of a fixed script: the best order depends on the world. If the earphone
blocks the lip balm and both must go back, returning the earphone first saves a temp-move and a
restore; if only the lip balm goes back, the earphone has to be moved aside and put back. With
items spread over two drawers, each drawer should be opened once. BFS finds the plan with the
fewest robot steps; A* (with an admissible heuristic) finds the plan with the least total time.
`naive_plan` is the fixed per-item script, kept to show what the search saves.

`always` goals (Problem.keep: "this item stays stored the whole time") are enforced here by never
generating a move of a kept item, so the search cannot satisfy the goal by violating them. When no
plan exists, NoPlan carries a structured `diagnosis` that the Planning Manager hands back to the LLM.
"""
from collections import deque
from dataclasses import dataclass, field
import heapq
import itertools

TRAY, TEMP, CARD_HOLDER, PRESENTED, HANDED = "tray:1", "temp:1", "cabinet-top:temporary", "presented", "handed"
DEFAULT_COSTS = {"OPEN_DRAWER": 10.0, "CLOSE_DRAWER": 8.0, "RETURN_ITEM": 20.0, "STORE_ITEM": 20.0,
                 "TEMP_MOVE_ITEM": 15.0, "RESTORE_ITEM": 15.0, "RETURN_BADGE": 18.0, "STORE_BADGE": 25.0,
                 "WAIT_PICKUP": 12.0}
OPERATION = {"RETURN_BADGE": "RETURN_ITEM", "STORE_BADGE": "STORE_ITEM"}


@dataclass(frozen=True)
class Step:
    action: str              # planner action (ontology lb:key)
    operation: str           # ExecuteRobotStep.operation
    item: str = ""           # DB item ID
    source: str = ""
    target: str = ""
    cost: float = 0.0

    def describe(self, names=None):
        names = names or {}
        name = names.get(self.item, self.item)
        place = lambda loc: names.get(loc, loc)
        return {"OPEN_DRAWER": f"{place(self.target)} 열기", "CLOSE_DRAWER": f"{place(self.source)} 닫기",
                "RETURN_ITEM": f"{name} 트레이로 반환", "RETURN_BADGE": f"{name} 트레이로 반환",
                "STORE_ITEM": f"{name}을(를) {place(self.target)}에 보관", "STORE_BADGE": f"{name} 수납함에 보관",
                "TEMP_MOVE_ITEM": f"{name} 임시 공간으로 옮기기",
                "RESTORE_ITEM": f"{name} 원래 서랍에 되돌리기",
                "WAIT_PICKUP": "트레이의 물품을 가져가실 때까지 대기"}[self.action]


@dataclass
class Problem:
    items: dict                       # item_id -> current location (drawer id, tray, card holder, presented)
    drawers: dict                     # drawer location id -> capacity
    to_tray: frozenset = frozenset()  # items that must end ON the tray
    to_store: frozenset = frozenset() # items that must end STORED (drawer or, for badges, card holder)
    badges: frozenset = frozenset()   # access cards (card holder, never in drawers)
    occludes: frozenset = frozenset() # (blocker, target) pairs, valid while both are in the same drawer
    tray_capacity: int = 3
    temp_capacity: int = 2
    costs: dict = field(default_factory=lambda: dict(DEFAULT_COSTS))
    open_drawer: str = ""
    keep: frozenset = frozenset()     # always-stored items: never moved, not even aside
    homes: dict = field(default_factory=dict)  # item in the temp area at start -> its drawer

    def home(self, item):
        return self.homes.get(item) or self.items[item]

    def start(self):
        return (tuple(sorted(self.items.items())), self.open_drawer)


@dataclass
class Plan:
    steps: list
    cost: float
    expanded: int
    algorithm: str

    def summary(self, names=None):
        return [step.describe(names) for step in self.steps]


class NoPlan(RuntimeError):
    def __init__(self, message, diagnosis=None):
        super().__init__(message)
        self.diagnosis = diagnosis or {"code": "UNREACHABLE"}


def diagnose(p: Problem):
    """Why a goal cannot be reached, as data: the LLM repairs sub-goals from this, the user hears the message."""
    for blocker, target in sorted(p.occludes):
        if target in p.to_tray and blocker in p.keep and p.items.get(blocker) == p.items.get(target):
            return {"code": "BLOCKED_BY_KEPT", "item": target, "by": blocker}
    storing = [i for i in p.to_store if i not in p.badges and p.items[i] in (TRAY, PRESENTED)]
    if storing and not any(cap - sum(1 for v in p.items.values() if v == d) >= len(storing)
                           for d, cap in p.drawers.items()):
        return {"code": "NO_SPACE", "items": sorted(storing)}
    return {"code": "UNREACHABLE"}


def _no_plan(p, reason):
    diagnosis = diagnose(p)
    message = {"BLOCKED_BY_KEPT": "그대로 두기로 한 물품이 꺼낼 물품을 가리고 있어요",
               "NO_SPACE": "서랍에 넣을 자리가 부족해요"}.get(diagnosis["code"], reason)
    return NoPlan(message, diagnosis)


# ---------------------------------------------------------------------- transition model
def _blocked(item, where, occludes):
    here = where[item]
    return any(t == item and where.get(b) == here for b, t in occludes)


def successors(p: Problem, state):
    where, open_d = dict(state[0]), state[1]
    count = lambda loc: sum(1 for v in where.values() if v == loc)
    home = p.home       # original drawer: RESTORE puts an item back where it was

    def move(item, loc):
        new = dict(where)
        new[item] = loc
        return tuple(sorted(new.items()))

    def step(action, item="", source="", target=""):
        return Step(action, OPERATION.get(action, action), item, source, target, p.costs[action])

    if not open_d:
        for d in p.drawers:
            yield step("OPEN_DRAWER", target=d), (state[0], d)
    else:
        if not any(loc == TEMP and home(i) == open_d for i, loc in where.items()):
            yield step("CLOSE_DRAWER", source=open_d), (state[0], "")
        for item, loc in where.items():
            if loc == open_d and not _blocked(item, where, p.occludes):
                if item in p.to_tray and count(TRAY) < p.tray_capacity:
                    yield step("RETURN_ITEM", item, open_d, TRAY), (move(item, TRAY), open_d)
                blocks = any(b == item and where.get(t) == open_d for b, t in p.occludes)
                if blocks and item not in p.to_tray and item not in p.keep and count(TEMP) < p.temp_capacity:
                    yield step("TEMP_MOVE_ITEM", item, open_d, TEMP), (move(item, TEMP), open_d)
            elif loc == TEMP and home(item) == open_d:
                yield step("RESTORE_ITEM", item, TEMP, open_d), (move(item, open_d), open_d)
            elif (loc in (TRAY, PRESENTED) and item in p.to_store and item not in p.badges
                  and count(open_d) < p.drawers[open_d]):
                yield step("STORE_ITEM", item, loc, open_d), (move(item, open_d), open_d)
    on_tray = [i for i, loc in where.items() if loc == TRAY and i in p.to_tray]
    if on_tray and any(where[i] not in (TRAY, HANDED) for i in p.to_tray):
        # Tray is the bottleneck: let the user take what is there (only useful while work remains).
        new = dict(where)
        for i in on_tray:
            new[i] = HANDED
        yield step("WAIT_PICKUP"), (tuple(sorted(new.items())), open_d)
    for item in p.badges:            # card holder actions do not need a drawer
        loc = where.get(item)
        if loc == CARD_HOLDER and item in p.to_tray and item not in p.keep and count(TRAY) < p.tray_capacity:
            yield step("RETURN_BADGE", item, CARD_HOLDER, TRAY), (move(item, TRAY), open_d)
        elif loc in (TRAY, PRESENTED) and item in p.to_store:
            yield step("STORE_BADGE", item, loc, CARD_HOLDER), (move(item, CARD_HOLDER), open_d)


def is_goal(p: Problem, state):
    where, open_d = dict(state[0]), state[1]
    return (not open_d
            and all(where[i] in (TRAY, HANDED) for i in p.to_tray)
            and all(where[i] not in (TRAY, PRESENTED, TEMP) for i in p.to_store)
            and all(loc != TEMP for loc in where.values()))


def heuristic(p: Problem, state):
    """Admissible lower bound on remaining time: every unfinished item needs its own move, and
    every drawer that still has work must be opened (unless open) and closed once."""
    where, open_d = dict(state[0]), state[1]
    h, drawers = 0.0, set()
    for item in p.to_tray:
        if where[item] not in (TRAY, HANDED):
            h += p.costs["RETURN_BADGE" if item in p.badges else "RETURN_ITEM"]
            if item not in p.badges and where[item] in p.drawers:
                drawers.add(where[item])
    pending_store = [i for i in p.to_store if where[i] in (TRAY, PRESENTED)]
    for item in pending_store:
        h += p.costs["STORE_BADGE" if item in p.badges else "STORE_ITEM"]
    if any(i not in p.badges for i in pending_store) and not open_d:
        drawers.add("<any>")
    for item, loc in where.items():
        if loc == TEMP:
            h += p.costs["RESTORE_ITEM"]
            drawers.add(p.home(item))
    for d in drawers:
        h += (0.0 if d == open_d else p.costs["OPEN_DRAWER"]) + p.costs["CLOSE_DRAWER"]
    if open_d and open_d not in drawers:
        h += p.costs["CLOSE_DRAWER"]
    return h


# ---------------------------------------------------------------------- search
def bfs(p: Problem, limit=200_000):
    """Breadth-first search: plan with the fewest steps (every action counts 1)."""
    start = p.start()
    parent = {start: None}
    queue = deque([start])
    while queue:
        state = queue.popleft()
        if is_goal(p, state):
            return _plan(parent, state, "BFS")
        for step, nxt in successors(p, state):
            if nxt not in parent:
                parent[nxt] = (state, step)
                if len(parent) > limit:
                    raise NoPlan("search space too large", {"code": "TOO_LARGE"})
                queue.append(nxt)
    raise _no_plan(p, "목표 상태에 도달할 수 없어요 (용량·가림 조건 확인)")


def astar(p: Problem, limit=200_000):
    """A*: plan with the least total time (action durations from the ontology)."""
    start = p.start()
    tie = itertools.count()
    frontier = [(heuristic(p, start), next(tie), 0.0, start)]
    best = {start: 0.0}
    parent = {start: None}
    while frontier:
        _, _, g, state = heapq.heappop(frontier)
        if g > best.get(state, float("inf")):
            continue
        if is_goal(p, state):
            return _plan(parent, state, "A*")
        for step, nxt in successors(p, state):
            cost = g + step.cost
            if cost < best.get(nxt, float("inf")):
                best[nxt] = cost
                parent[nxt] = (state, step)
                if len(best) > limit:
                    raise NoPlan("search space too large", {"code": "TOO_LARGE"})
                heapq.heappush(frontier, (cost + heuristic(p, nxt), next(tie), cost, nxt))
    raise _no_plan(p, "목표 상태에 도달할 수 없어요 (용량·가림 조건 확인)")


def _plan(parent, state, algorithm):
    steps = []
    while parent[state] is not None:
        state, step = parent[state]
        steps.append(step)
    steps.reverse()
    return Plan(steps, sum(s.cost for s in steps), len(parent), algorithm)


def naive_plan(p: Problem):
    """Fixed script for comparison: handle requested items one by one in ID order; for each,
    open its drawer, move every blocker aside, return it, put the blockers back, close."""
    steps, where = [], dict(p.items)
    cost = lambda a: p.costs[a]
    for item in sorted(p.to_tray):
        if item in p.badges:
            steps.append(Step("RETURN_BADGE", "RETURN_ITEM", item, CARD_HOLDER, TRAY, cost("RETURN_BADGE")))
            continue
        d = where[item]
        blockers = [b for b, t in p.occludes if t == item and where.get(b) == d]
        steps.append(Step("OPEN_DRAWER", "OPEN_DRAWER", target=d, cost=cost("OPEN_DRAWER")))
        steps += [Step("TEMP_MOVE_ITEM", "TEMP_MOVE_ITEM", b, d, TEMP, cost("TEMP_MOVE_ITEM")) for b in blockers]
        steps.append(Step("RETURN_ITEM", "RETURN_ITEM", item, d, TRAY, cost("RETURN_ITEM")))
        where[item] = TRAY
        steps += [Step("RESTORE_ITEM", "RESTORE_ITEM", b, TEMP, d, cost("RESTORE_ITEM")) for b in blockers]
        steps.append(Step("CLOSE_DRAWER", "CLOSE_DRAWER", source=d, cost=cost("CLOSE_DRAWER")))
    return Plan(steps, sum(s.cost for s in steps), 0, "naive")
