"""Behavior tree execution of a planned step list (py_trees), with retry and replanning.

  Sequence "task"(memory)
   ├─ Sequence "plan"(memory)            <- the BFS/A* steps, in order
   │   ├─ Retry(2): RobotStep(OPEN_DRAWER drawer:1)
   │   ├─ Retry(2): RobotStep(RETURN_ITEM lip)
   │   └─ …
   └─ RobotStep(MOVE_NAMED_POSE standby_down)  <- also run after a failure (safe stop)

A step that still fails after its retries fails the tree; `run_task` then reloads the world and
plans again from the real state (max_replans), so a robot that dropped an item or found a drawer
different from the DB continues from where it is instead of replaying the old script.

Every step that succeeds is told to the world (WorldModel.apply_step), including moves the DB never
sees (an item put aside in the temp area), so the replan and the next utterance start from the truth.
When the goal cannot be planned, the outcome carries the structured diagnosis for the Planning Manager.

Executors implement start(step) -> handle and poll(handle) -> "RUNNING" | "SUCCESS" | "FAILURE".
MockExecutor simulates; a real executor would send ExecuteRobotStep goals.
"""
from dataclasses import dataclass, field
from datetime import datetime, timezone
import time
import uuid

import py_trees
from py_trees.common import Status

from .planner import NoPlan, Step, astar, bfs, naive_plan
from .tasks import TaskRejected, build_problem

HOME = Step("MOVE_NAMED_POSE", "MOVE_NAMED_POSE", target="standby_down", cost=5.0)
ALGORITHMS = {"astar": astar, "bfs": bfs, "naive": naive_plan}


class RobotStep(py_trees.behaviour.Behaviour):
    def __init__(self, step, executor, events):
        super().__init__(name=f"{step.action}:{step.item or step.target or step.source}")
        self.step, self.executor, self.events, self.handle = step, executor, events, None

    def initialise(self):
        self.handle = self.executor.start(self.step)
        self.events("step_start", self.step)

    def update(self):
        state = self.executor.poll(self.handle)
        if state == "SUCCESS":
            self.events("step_done", self.step)
            return Status.SUCCESS
        if state == "FAILURE":
            self.events("step_failed", self.step)
            return Status.FAILURE
        return Status.RUNNING


def build_tree(plan, executor, events, retries=2):
    steps = [py_trees.decorators.Retry(f"retry {i}", RobotStep(s, executor, events), retries)
             for i, s in enumerate(plan.steps)]
    body = py_trees.composites.Sequence("plan", memory=True, children=steps)
    return py_trees.composites.Sequence("task", memory=True, children=[body, RobotStep(HOME, executor, events)])


def tick_until_done(tree, period=0.0, timeout=600.0):
    tree.setup_with_descendants()
    deadline = time.monotonic() + timeout
    while True:
        tree.tick_once()
        if tree.status != Status.RUNNING:
            return tree.status
        if time.monotonic() > deadline:
            tree.stop(Status.INVALID)
            return Status.FAILURE
        if period:
            time.sleep(period)


# ---------------------------------------------------------------------- executors
@dataclass
class MockExecutor:
    """Simulated robot: every step takes `ticks` ticks. `fail` = {(action, item): times} makes a
    step fail that many times (to exercise retry/replan)."""
    ticks: int = 1
    fail: dict = field(default_factory=dict)
    log: list = field(default_factory=list)

    def start(self, step):
        handle = {"step": step, "left": self.ticks}
        return handle

    def poll(self, handle):
        handle["left"] -= 1
        if handle["left"] > 0:
            return "RUNNING"
        key = (handle["step"].action, handle["step"].item)
        if self.fail.get(key, 0) > 0:
            self.fail[key] -= 1
            self.log.append(("FAIL", handle["step"]))
            return "FAILURE"
        self.log.append(("OK", handle["step"]))
        return "SUCCESS"


class StorageRecorder:
    """Writes confirmed per-item results to lockerbot_storage, as task_manager must (docs/sqlite_storage.md).
    TEMP_MOVE / RESTORE are not STORE/RETURN events."""

    def __init__(self, db_path, user):
        from lockerbot_storage import Storage
        self.storage, self.user = Storage(db_path), user
        self.results = []

    def __call__(self, step):
        action = {"RETURN_ITEM": "RETURN", "RETURN_BADGE": "RETURN",
                  "STORE_ITEM": "STORE", "STORE_BADGE": "STORE"}.get(step.action)
        if not action or not step.item:
            return
        item = next(i for i in self.storage.list_items(self.user) if i["item_id"] == step.item)
        self.results.append(self.storage.record_item_result(
            self.user, step.item, action, outcome="SUCCESS", target_location=step.target,
            event_id=f"sim-{uuid.uuid4()}", occurred_at=datetime.now(timezone.utc),
            expected_updated_at=item["updated_at"]))

    def attendance(self, task_type):
        if task_type in ("CHECK_IN", "RETURN", "GO_OUT", "CHECK_OUT"):
            self.storage.record_attendance(self.user, task_type, event_id=f"sim-{uuid.uuid4()}",
                                           occurred_at=datetime.now(timezone.utc))


# ---------------------------------------------------------------------- one task, end to end
@dataclass
class TaskOutcome:
    success: bool
    message: str
    plans: list = field(default_factory=list)      # [(algorithm, [step descriptions], cost)]
    executed: list = field(default_factory=list)   # executed Steps
    naive_cost: float = 0.0
    notes: list = field(default_factory=list)
    diagnosis: dict = None                         # TaskRejected / NoPlan diagnosis when planning failed


def run_task(world, request, executor, *, reload=None, record=None, algorithm="astar", max_replans=1,
             events=None, period=0.0):
    """Plan with the world, run the BT, replan after a failed step. `reload()` refreshes the world
    from the DB; `record(step)` stores confirmed item results; `events(kind, payload)` reports."""
    events = events or (lambda *_: None)
    outcome = TaskOutcome(False, "")

    def on_event(kind, step):
        if kind == "step_done":
            outcome.executed.append(step)
            world.apply_step(step)        # tell: the world follows the robot step by step
            if record:
                record(step)
        events(kind, step)

    for attempt in range(max_replans + 1):
        try:
            problem, names, notes = build_problem(world, request)
        except TaskRejected as error:
            outcome.message, outcome.diagnosis = str(error), error.diagnosis
            return outcome
        outcome.notes = notes
        if attempt == 0:
            outcome.naive_cost = naive_plan(problem).cost if problem.to_tray else 0.0
        try:
            plan = ALGORITHMS[algorithm](problem)
        except NoPlan as error:
            outcome.message, outcome.diagnosis = str(error), error.diagnosis
            return outcome
        outcome.plans.append((plan.algorithm, plan.summary(names), plan.cost))
        events("plan", plan)
        status = tick_until_done(build_tree(plan, executor, on_event), period)
        if status == Status.SUCCESS:
            outcome.success, outcome.message = True, "완료"
            return outcome
        tick_until_done(RobotStep(HOME, executor, on_event), period)   # safe stop after a failure
        if reload:
            reload()
        events("replan", attempt + 1)
    outcome.message = "재계획 후에도 실패했어요"
    return outcome
