"""sim_task_manager: task_manager_node stand-in that plans with the world model and runs a behavior
tree on a simulated robot. Nothing moves; the SQLite DB is updated as if it had.

  /lockerbot/start_session  (StartSession)      session for the simulated user (param `user`)
  /lockerbot/execute_task   (ExecuteTask)       world(SPARQL) -> rules -> A*/BFS plan -> confirm -> BT
                                                goal_json (목표 조건)이 있으면 그것으로 계획하고, 계획할 수 없으면
                                                말하지 않고 Result.diagnosis_json 으로 돌려준다 (dialogue_node 가
                                                LLM 으로 1회 고치거나 되묻는다 = Planning Manager)
  /lockerbot/submit_answer  (SubmitAnswer)      answers the plan confirmation question
  /lockerbot/tablet_state, /lockerbot/dialogue_context   guidance + YES/NO confirmation of the plan
  /lockerbot/world/fact     (std_msgs/String)   occlusion / drawer facts for the next plan; executed steps are
                                                published back here as item_at / drawer_open facts (tell)

Params: db_path, user, algorithm (astar|bfs|naive), confirm_plan, step_seconds, fail
("RETURN_ITEM:soeun-key:2,..." makes steps fail to show retry/replan).
"""
import json
import threading
import time
import uuid

import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from builtin_interfaces.msg import Time

from lockerbot_interfaces.action import ExecuteTask
from lockerbot_interfaces.msg import DialogueContext, ItemResult, OperationStatus, TabletState
from lockerbot_interfaces.srv import StartSession, SubmitAnswer

from .bt import MockExecutor, StorageRecorder, run_task
from .tasks import TaskRequest
from .world import WorldModel

NAMES = {"CHECK_IN": "출근", "RETURN": "복귀", "GO_OUT": "외출", "CHECK_OUT": "퇴근", "RETRIEVE_ITEMS": "물품 반환"}


def stamp(offset=0.0):
    t = time.time() + offset
    return Time(sec=int(t), nanosec=int(t % 1 * 1e9))


def status(code=OperationStatus.OK, message=""):
    return OperationStatus(success=code == OperationStatus.OK, code=code, message=message)


class SimTaskManager(Node):
    def __init__(self):
        super().__init__("sim_task_manager")
        p = lambda name, value: self.declare_parameter(name, value).value
        self.db_path = p("db_path", "/tmp/lockerbot_demo.sqlite3")
        self.user = p("user", "soeun")
        self.algorithm = p("algorithm", "astar")
        self.confirm_plan = p("confirm_plan", True)
        self.step_seconds = p("step_seconds", 0.4)
        self.device_id = p("device_id", "pc-01")
        self.fail = {}
        for spec in filter(None, p("fail", "").split(",")):
            action, item, times = spec.split(":")
            self.fail[(action, item)] = int(times)
        self.world = WorldModel()
        self.world.load_storage(self.db_path)
        group = ReentrantCallbackGroup()
        self.create_service(StartSession, "/lockerbot/start_session", self.start_session, callback_group=group)
        self.create_service(SubmitAnswer, "/lockerbot/submit_answer", self.submit_answer, callback_group=group)
        ActionServer(self, ExecuteTask, "/lockerbot/execute_task", self.execute, goal_callback=self.check_goal,
                     callback_group=group)
        self.create_subscription(String, "/lockerbot/world/fact", self.on_fact, 10, callback_group=group)
        self.tablet = self.create_publisher(TabletState, "/lockerbot/tablet_state", 10)
        self.context_pub = self.create_publisher(DialogueContext, "/lockerbot/dialogue_context", 10)
        self.plan_pub = self.create_publisher(String, "~/plan", 10)
        self.fact_pub = self.create_publisher(String, "/lockerbot/world/fact", 10)
        self.sessions, self.busy, self.answer, self.answered = {}, False, None, threading.Event()
        self.get_logger().info(f"시뮬레이션 작업 관리자: user={self.user}, db={self.db_path}, 계획={self.algorithm} "
                               "(로봇은 움직이지 않아요)")

    # ------------------------------------------------------------------ services
    def start_session(self, request, response):
        if self.busy:
            response.status = status(OperationStatus.BUSY, "다른 작업이 진행 중")
            return response
        response.session_id = f"sim-{uuid.uuid4().hex[:8]}"
        response.expires_at = stamp(180)
        self.sessions[response.session_id] = time.time() + 180
        response.status = status()
        return response

    def submit_answer(self, request, response):
        self.answer = request.answer_type
        self.answered.set()
        response.status = status()
        return response

    def on_fact(self, msg):
        fact = json.loads(msg.data)
        if fact.get("fact") == "occludes":
            self.world.set_occlusion(fact["blocker"], fact["target"], bool(fact.get("value", True)))
        elif fact.get("fact") == "clear_occlusions":
            self.world.clear_occlusions()
        elif fact.get("source") == self.get_name():
            return                                   # our own tell, already applied
        elif fact.get("fact") == "item_at":
            self.world.tell_item(fact["item"], fact.get("location", ""), fact.get("status", "STORED"))
        elif fact.get("fact") == "drawer_open":
            self.world.set_drawer_open(fact["location"], bool(fact.get("value", True)))
        self.get_logger().info(f"world fact: {fact}")

    def tell(self, step):
        """Mirror an executed step to world_state_node (which has its own copy of the world)."""
        source = {"source": self.get_name()}
        if step.action in ("OPEN_DRAWER", "CLOSE_DRAWER"):
            fact = {"fact": "drawer_open", "location": step.target or step.source, "value": step.action == "OPEN_DRAWER"}
        elif step.item and step.action != "MOVE_NAMED_POSE":
            location, status = self.world.runtime["moved"].get(step.item, (step.target, "STORED"))
            fact = {"fact": "item_at", "item": step.item, "location": location, "status": status}
        else:
            return
        self.fact_pub.publish(String(data=json.dumps({**fact, **source}, ensure_ascii=False)))

    def check_goal(self, goal):
        if self.sessions.get(goal.session_id, 0) < time.time() or self.busy:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ helpers
    def say(self, session, text, mode=TabletState.TEXT, progress=-1.0):
        self.get_logger().info(f"[안내] {text}")
        self.tablet.publish(TabletState(device_id=self.device_id, session_id=session, event_id=f"ui-{uuid.uuid4().hex[:8]}",
                                        screen_mode=mode, text=text, speak=True, progress=progress))

    def ask(self, goal, prompt, timeout=25.0):
        qid = f"q-{uuid.uuid4().hex[:6]}"
        self.answered.clear()
        self.context_pub.publish(DialogueContext(session_id=goal.session_id, task_id=goal.task_id, question_id=qid,
                                                 question_type=DialogueContext.YES_NO, prompt=prompt,
                                                 expires_at=stamp(timeout)))
        self.say(goal.session_id, prompt)
        got = self.answered.wait(timeout)
        self.context_pub.publish(DialogueContext(session_id=goal.session_id, task_id=goal.task_id))
        return got and self.answer == SubmitAnswer.Request.YES

    def names(self):
        """item ID / location ID -> spoken name, from the world (all of the user's items, any status)."""
        from lockerbot_storage import Storage
        names = {r["location"]: r["label"] for r in self.world.rows("locations")}
        names.update({i["item_id"]: i["name"] for i in Storage(self.db_path).list_items(self.user)})
        return names

    def presented(self, task_type):
        """CHECK_IN / RETURN(복귀): what the user is holding is put on the tray to be stored."""
        if task_type not in ("CHECK_IN", "RETURN"):
            return ()
        from lockerbot_storage import Storage
        return tuple(i["item_id"] for i in Storage(self.db_path).list_items(self.user)
                     if i["status"] in ("WITH_USER", "ON_TRAY"))

    # ------------------------------------------------------------------ ExecuteTask
    def execute(self, handle):
        goal = handle.request
        self.busy = True
        name = NAMES.get(goal.task_type, goal.task_type)
        result = ExecuteTask.Result(task_id=goal.task_id, user_id=self.user)
        try:
            self.world.load_storage(self.db_path)
            goals = json.loads(goal.goal_json) if goal.goal_json else None
            if goals is not None:
                from .tasks import task_type_of
                try:
                    task_type = task_type_of(self.world, self.user, goals)
                except Exception:  # noqa: BLE001 - ARRIVAL that the world cannot resolve: build_problem reports it
                    task_type = goal.task_type
                name = NAMES.get(task_type, task_type)
                self.get_logger().info(f"목표 조건: {goals}")
            else:
                task_type = goal.task_type
            request = TaskRequest(self.user, task_type, tuple(goal.include_item_ids), tuple(goal.exclude_item_ids),
                                  goal.return_access_card, self.presented(task_type), goals)
            recorder = StorageRecorder(self.db_path, self.user)
            executor = MockExecutor(fail=dict(self.fail))
            total = {"n": 1, "done": 0}

            def events(kind, payload):
                if kind == "plan":
                    total["n"], total["done"] = max(1, len(payload.steps)), 0
                    summary = payload.summary(self.names())
                    self.get_logger().info(f"[{payload.algorithm}] 계획 {len(payload.steps)}단계, 예상 {payload.cost:.0f}초, "
                                           f"탐색 상태 {payload.expanded}개: " + " → ".join(summary))
                    self.plan_pub.publish(String(data=json.dumps(
                        {"task": goal.task_type, "algorithm": payload.algorithm, "cost": payload.cost,
                         "expanded": payload.expanded, "steps": summary}, ensure_ascii=False)))
                elif kind in ("step_start", "step_done", "step_failed"):
                    if kind == "step_done":
                        total["done"] += 1
                        self.tell(payload)
                    text = payload.describe(self.names()) if payload.action != "MOVE_NAMED_POSE" else "대기 자세로 이동"
                    label = {"step_start": "시작", "step_done": "완료", "step_failed": "실패"}[kind]
                    handle.publish_feedback(ExecuteTask.Feedback(
                        task_id=goal.task_id, stage=payload.action, progress=min(1.0, total["done"] / total["n"]),
                        current_item_id=payload.item, completed_items=total["done"], total_items=total["n"],
                        message=f"{text} {label}"))
                    if kind == "step_start" and payload.action == "WAIT_PICKUP":
                        self.say(goal.session_id, "트레이에 놓인 물품을 가져가 주세요.")
                    if kind == "step_start" and self.step_seconds:
                        time.sleep(self.step_seconds)
                elif kind == "replan":
                    self.say(goal.session_id, "동작이 실패해서 현재 상태로 다시 계획할게요.")

            # 1) plan first (dry run on a copy of the world) to tell the user what will happen
            from .planner import naive_plan
            from .tasks import build_problem
            from .bt import ALGORITHMS
            try:
                problem, names, notes = build_problem(self.world, request)
                preview = ALGORITHMS[self.algorithm](problem)
            except Exception as error:  # noqa: BLE001 - TaskRejected / NoPlan, reported to the user
                diagnosis = getattr(error, "diagnosis", None)
                if goals is None or diagnosis is None:
                    self.say(goal.session_id, f"{name}을(를) 진행할 수 없어요. {error}")
                self.get_logger().info(f"계획 불가: {error} 진단={diagnosis}")
                result.status = status(OperationStatus.INVALID_REQUEST, str(error))
                result.diagnosis_json = json.dumps(diagnosis or {}, ensure_ascii=False)
                handle.abort()
                return result
            temp = [names.get(s.item, s.item) for s in preview.steps if s.action == "TEMP_MOVE_ITEM"]
            naive = naive_plan(problem).cost if problem.to_tray else preview.cost
            self.get_logger().info(f"최적화: {self.algorithm} {preview.cost:.0f}초 vs 고정 순서 {naive:.0f}초")
            prompt = " ".join([*notes, f"{name}을(를) {len(preview.steps)}단계로 진행할게요."] +
                              ([f"{', '.join(temp)}을(를) 잠시 옮겨야 해요."] if temp else []) + ["진행할까요?"])
            if self.confirm_plan and not self.ask(goal, prompt):
                self.say(goal.session_id, f"{name}을(를) 취소했어요.")
                result.status = status(OperationStatus.CANCELLED, "사용자가 계획을 거절")
                handle.abort()
                return result

            # 2) execute with the behavior tree (retry + replan), record results in the DB
            outcome = run_task(self.world, request, executor, reload=lambda: self.world.load_storage(self.db_path),
                               record=recorder, algorithm=self.algorithm, events=events)
            for r in recorder.results:
                result.item_results.append(ItemResult(
                    event_id=r["event_id"], user_id=r["user_id"], item_id=r["item_id"], action=r["action"],
                    outcome=r["outcome"], target_location=r["target_location"], occurred_at=stamp(),
                    expected_updated_at=r["expected_updated_at"], reason=r.get("reason", "")))
            if outcome.diagnosis:
                result.diagnosis_json = json.dumps(outcome.diagnosis, ensure_ascii=False)
            if outcome.success:
                recorder.attendance(task_type)
                self.say(goal.session_id, f"{name}을(를) 마쳤어요.", TabletState.PROGRESS, 1.0)
                result.status = status()
                handle.succeed()
            else:
                self.say(goal.session_id, f"{name}을(를) 끝내지 못했어요. {outcome.message}")
                result.status = status(OperationStatus.EXECUTION_FAILED, outcome.message)
                handle.abort()
            self.world.load_storage(self.db_path)
            return result
        finally:
            self.busy = False
            self.sessions.pop(goal.session_id, None)


def main(args=None):
    rclpy.init(args=args)
    node = SimTaskManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
