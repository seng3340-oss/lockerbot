"""BFS / A* planner and task -> problem rules (lockerbot_world.planner / tasks)."""
import pytest

from lockerbot_world.demo_db import seed
from lockerbot_world.planner import NoPlan, Problem, astar, bfs, naive_plan
from lockerbot_world.tasks import TaskRejected, TaskRequest, build_problem
from lockerbot_world.world import WorldModel

D1, D2 = "drawer:main:level:1", "drawer:main:level:2"


def actions(plan):
    return [(s.action, s.item or s.target or s.source) for s in plan.steps]


def drawers_closed(plan):
    kinds = [s.action for s in plan.steps]
    return kinds.count("OPEN_DRAWER") == kinds.count("CLOSE_DRAWER")


@pytest.fixture
def world(tmp_path):
    w = WorldModel()
    w.load_storage(seed(tmp_path / "demo.sqlite3"))
    return w


def test_blocked_item_needs_temp_move_and_restore():
    p = Problem(items={"lip": D1, "ear": D1}, drawers={D1: 4}, to_tray=frozenset({"lip"}),
                occludes=frozenset({("ear", "lip")}))
    plan = bfs(p)
    assert actions(plan) == [("OPEN_DRAWER", D1), ("TEMP_MOVE_ITEM", "ear"), ("RETURN_ITEM", "lip"),
                             ("RESTORE_ITEM", "ear"), ("CLOSE_DRAWER", D1)]


def test_returning_the_blocker_first_avoids_temp_move():
    p = Problem(items={"lip": D1, "ear": D1}, drawers={D1: 4}, to_tray=frozenset({"lip", "ear"}),
                occludes=frozenset({("ear", "lip")}))
    plan = astar(p)
    assert actions(plan) == [("OPEN_DRAWER", D1), ("RETURN_ITEM", "ear"), ("RETURN_ITEM", "lip"),
                             ("CLOSE_DRAWER", D1)]
    assert plan.cost < naive_plan(p).cost        # the fixed script moves 'ear' aside first


def test_each_drawer_is_opened_once():
    p = Problem(items={"a": D1, "b": D2, "c": D1}, drawers={D1: 4, D2: 4}, to_tray=frozenset({"a", "b", "c"}))
    plan = astar(p)
    opened = [s.target for s in plan.steps if s.action == "OPEN_DRAWER"]
    assert sorted(opened) == [D1, D2]
    assert plan.cost < naive_plan(p).cost


def test_astar_and_bfs_agree_on_length_and_astar_is_never_slower():
    p = Problem(items={"a": D1, "b": D2, "x": D1}, drawers={D1: 4, D2: 4}, to_tray=frozenset({"a", "b"}),
                occludes=frozenset({("x", "a")}))
    by_steps, by_time = bfs(p), astar(p)
    assert len(by_steps.steps) == len(by_time.steps)
    assert by_time.cost <= by_steps.cost


def test_store_goes_into_one_drawer_with_space():
    p = Problem(items={"a": "presented", "b": "presented"}, drawers={D1: 1, D2: 4},
                to_store=frozenset({"a", "b"}))
    plan = astar(p)
    assert {s.target for s in plan.steps if s.action == "STORE_ITEM"} == {D2}   # D1 is too small
    assert [s.action for s in plan.steps].count("OPEN_DRAWER") == 1


def test_impossible_goal_raises():
    p = Problem(items={"a": "presented", "b": "presented"}, drawers={D1: 1}, to_store=frozenset("ab"))
    with pytest.raises(NoPlan):
        bfs(p)                                   # two items, one drawer slot


# ---------------------------------------------------------------- task rules from the ontology
def test_checkout_returns_everything_and_badge(world):
    problem, names, notes = build_problem(world, TaskRequest("soeun", "CHECK_OUT", exclude=("lip",)))
    assert problem.to_tray == {"soeun-card", "soeun-earphone", "soeun-key"}
    plan = astar(problem)
    assert drawers_closed(plan)
    assert {s.item for s in plan.steps if s.action.startswith("RETURN")} == problem.to_tray


def test_checkout_never_excludes_badge(world):
    _, _, notes = build_problem(world, TaskRequest("soeun", "CHECK_OUT", exclude=("badge",)))
    assert notes == ["퇴근할 때는 출입증을 꼭 돌려드려야 해요."]


def test_retrieve_uses_kind_keys_and_keeps_badge(world):
    problem, _, notes = build_problem(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("lip", "badge")))
    assert problem.to_tray == {"soeun-lip"} and notes == ["출입증은 퇴근할 때 돌려드릴게요."]


def test_go_out_card_only_when_asked(world):
    assert build_problem(world, TaskRequest("soeun", "GO_OUT", include=("car_key",)))[0].to_tray == {"soeun-key"}
    problem = build_problem(world, TaskRequest("soeun", "GO_OUT", return_access_card=True))[0]
    assert problem.to_tray == {"soeun-card"}


def test_rules_reject_wrong_state_and_foreign_items(world):
    with pytest.raises(TaskRejected):
        build_problem(world, TaskRequest("hojin", "CHECK_OUT"))          # hojin is off duty
    with pytest.raises(TaskRejected):
        build_problem(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("jihwan-candy",)))
    with pytest.raises(TaskRejected):
        build_problem(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("candy_can",)))   # none stored


def test_check_in_stores_presented_items_and_badge(world):
    problem, _, _ = build_problem(world, TaskRequest("hojin", "CHECK_IN", presented=("hojin-card", "hojin-key")))
    plan = astar(problem)
    kinds = [s.action for s in plan.steps]
    assert "STORE_BADGE" in kinds and kinds.count("STORE_ITEM") == 1 and drawers_closed(plan)


def test_occlusion_from_world_changes_the_plan(world):
    world.set_occlusion("soeun-earphone", "soeun-lip")
    problem, _, _ = build_problem(world, TaskRequest("soeun", "RETRIEVE_ITEMS", include=("lip",)))
    assert "TEMP_MOVE_ITEM" in [s.action for s in astar(problem).steps]


def test_full_tray_waits_for_pickup_only_when_needed():
    p = Problem(items={"a": D1, "b": D1, "c": D1, "d": D1}, drawers={D1: 4}, to_tray=frozenset("abcd"),
                tray_capacity=3)
    plan = astar(p)
    kinds = [s.action for s in plan.steps]
    assert kinds.count("WAIT_PICKUP") == 1 and kinds.count("RETURN_ITEM") == 4
    small = astar(Problem(items={"a": D1}, drawers={D1: 4}, to_tray=frozenset("a")))
    assert "WAIT_PICKUP" not in [s.action for s in small.steps]
