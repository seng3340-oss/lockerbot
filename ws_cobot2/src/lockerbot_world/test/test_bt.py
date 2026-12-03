"""Behavior tree execution with the mock robot, DB recording, retry and replanning."""
import pytest
from py_trees.common import Status

from lockerbot_world.bt import MockExecutor, StorageRecorder, build_tree, run_task, tick_until_done
from lockerbot_world.demo_db import seed
from lockerbot_world.planner import Problem, astar
from lockerbot_world.tasks import TaskRequest
from lockerbot_world.world import WorldModel

D1 = "drawer:main:level:1"


@pytest.fixture
def env(tmp_path):
    db = seed(tmp_path / "demo.sqlite3")
    world = WorldModel()
    world.load_storage(db)
    return world, db


def test_tree_runs_steps_in_order_then_goes_home():
    plan = astar(Problem(items={"a": D1}, drawers={D1: 4}, to_tray=frozenset({"a"})))
    executor = MockExecutor(ticks=3)
    assert tick_until_done(build_tree(plan, executor, lambda *_: None)) == Status.SUCCESS
    assert [s.action for _, s in executor.log] == ["OPEN_DRAWER", "RETURN_ITEM", "CLOSE_DRAWER", "MOVE_NAMED_POSE"]


def test_retry_absorbs_a_single_failure():
    plan = astar(Problem(items={"a": D1}, drawers={D1: 4}, to_tray=frozenset({"a"})))
    executor = MockExecutor(fail={("RETURN_ITEM", "a"): 1})
    assert tick_until_done(build_tree(plan, executor, lambda *_: None)) == Status.SUCCESS
    assert ("FAIL", plan.steps[1]) in executor.log


def test_retrieve_with_occlusion_records_db_and_world(env):
    world, db = env
    world.set_occlusion("soeun-earphone", "soeun-lip")
    recorder = StorageRecorder(db, "soeun")
    out = run_task(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("lip",)), MockExecutor(),
                   record=recorder, reload=lambda: world.load_storage(db))
    assert out.success
    assert [s.action for s in out.executed][:5] == ["OPEN_DRAWER", "TEMP_MOVE_ITEM", "RETURN_ITEM",
                                                     "RESTORE_ITEM", "CLOSE_DRAWER"]
    world.load_storage(db)
    assert "soeun-lip" not in {r["item"] for r in world.rows("stored_items", user="soeun")}


def test_checkout_beats_fixed_script_and_updates_attendance(env):
    world, db = env
    world.set_occlusion("soeun-earphone", "soeun-lip")
    recorder = StorageRecorder(db, "soeun")
    out = run_task(world, TaskRequest("soeun", "CHECK_OUT"), MockExecutor(), record=recorder)
    assert out.success and out.plans[0][2] < out.naive_cost
    recorder.attendance("CHECK_OUT")
    world.load_storage(db)
    assert world.attendance("soeun") == "OFF_DUTY" and world.rows("stored_items", user="soeun") == []


def test_check_in_stores_what_the_user_holds(env):
    world, db = env
    presented = ("hojin-card", "hojin-earphone", "hojin-key")
    out = run_task(world, TaskRequest("hojin", "CHECK_IN", presented=presented), MockExecutor(),
                   record=StorageRecorder(db, "hojin"))
    assert out.success
    world.load_storage(db)
    assert {r["item"] for r in world.rows("stored_items", user="hojin")} == set(presented)


def test_failed_step_triggers_replan(env):
    world, db = env
    executor = MockExecutor(fail={("RETURN_ITEM", "soeun-key"): 2})       # exhausts the step's retries
    events = []
    out = run_task(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("car_key",)), executor,
                   record=StorageRecorder(db, "soeun"), reload=lambda: world.load_storage(db),
                   events=lambda kind, payload: events.append(kind))
    assert out.success and "replan" in events and len(out.plans) == 2


def test_rejected_task_does_not_move(env):
    world, _ = env
    executor = MockExecutor()
    out = run_task(world, TaskRequest("hojin", "GO_OUT"), executor)
    assert not out.success and "OFF_DUTY" in out.message and executor.log == []


def test_replan_after_failure_starts_from_told_state(env):
    """RETURN_ITEM keeps failing after the earphone was moved aside: the replan must know the earphone is in
    the temp area (only the world's tell knows, not the DB) and put it back."""
    world, db = env
    world.set_occlusion("soeun-earphone", "soeun-lip")
    executor = MockExecutor(fail={("RETURN_ITEM", "soeun-lip"): 3})
    out = run_task(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("lip",)), executor,
                   reload=lambda: world.load_storage(db), max_replans=1)
    assert out.success and len(out.plans) == 2
    second = out.plans[1][1]
    assert not any("임시 공간으로" in s for s in second)          # not moved aside twice
    assert any("원래 서랍에 되돌리기" in s for s in second)


def test_goal_request_and_diagnosis(env):
    world, _ = env
    goal = {"route": "TASK", "macro": None, "at_end": [{"pred": "onTray", "item": "candy_can"}], "always": []}
    out = run_task(world, TaskRequest("soeun", "RETRIEVE_ITEMS", goal=goal), MockExecutor())
    assert not out.success and out.diagnosis == {"code": "NOT_STORED", "item": "candy_can"}
