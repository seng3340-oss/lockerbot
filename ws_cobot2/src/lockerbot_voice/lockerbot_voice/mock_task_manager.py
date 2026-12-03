"""Stand-in task_manager_node for testing dialogue_node without the robot.

Serves /lockerbot/start_session, /lockerbot/submit_answer and the /lockerbot/execute_task action
following docs/ros_interfaces.md, publishes /lockerbot/tablet_state guidance and (ask_question:=true)
one YES_NO /lockerbot/dialogue_context question per task. Nothing moves; every task succeeds.
The last goal is published as JSON on ~/last_goal so tests can check what dialogue_node sent.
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
from lockerbot_interfaces.msg import DialogueContext, OperationStatus, TabletState
from lockerbot_interfaces.srv import StartSession, SubmitAnswer

TASK_TYPES = {ExecuteTask.Goal.CHECK_IN, ExecuteTask.Goal.RETURN, ExecuteTask.Goal.GO_OUT,
              ExecuteTask.Goal.CHECK_OUT, ExecuteTask.Goal.RETRIEVE_ITEMS}
TASK_NAMES = {"CHECK_IN": "출근", "RETURN": "복귀", "GO_OUT": "외출", "CHECK_OUT": "퇴근",
              "RETRIEVE_ITEMS": "물품 반환"}


def stamp(seconds_from_now=0.0):
    t = time.time() + seconds_from_now
    return Time(sec=int(t), nanosec=int(t % 1 * 1e9))


def status(code=OperationStatus.OK, message=""):
    return OperationStatus(success=code == OperationStatus.OK, code=code, message=message)


class MockTaskManager(Node):
    def __init__(self):
        super().__init__("mock_task_manager")
        self.ask_question = self.declare_parameter("ask_question", True).value
        self.session_seconds = self.declare_parameter("session_seconds", 120.0).value
        self.device_id = self.declare_parameter("device_id", "pc-01").value
        group = ReentrantCallbackGroup()
        self.create_service(StartSession, "/lockerbot/start_session", self.start_session, callback_group=group)
        self.create_service(SubmitAnswer, "/lockerbot/submit_answer", self.submit_answer, callback_group=group)
        ActionServer(self, ExecuteTask, "/lockerbot/execute_task", self.execute,
                     goal_callback=self.check_goal, callback_group=group)
        self.tablet = self.create_publisher(TabletState, "/lockerbot/tablet_state", 10)
        self.context_pub = self.create_publisher(DialogueContext, "/lockerbot/dialogue_context", 10)
        self.last_goal = self.create_publisher(String, "~/last_goal", 10)
        self.sessions = {}
        self.busy = False
        self.answer = None
        self.answered = threading.Event()
        self.get_logger().info("가짜 작업 관리자 준비 완료 (로봇은 움직이지 않아요)")

    def start_session(self, request, response):
        if self.busy:
            response.status = status(OperationStatus.BUSY, "다른 작업이 진행 중")
            return response
        response.session_id = f"session-{uuid.uuid4().hex[:8]}"
        response.expires_at = stamp(self.session_seconds)
        response.status = status()
        self.sessions[response.session_id] = time.time() + self.session_seconds
        self.get_logger().info(f"StartSession {request.device_id} '{request.wake_word}' -> {response.session_id}")
        return response

    def check_goal(self, goal):
        if goal.session_id not in self.sessions or self.sessions[goal.session_id] < time.time():
            self.get_logger().warn(f"거절: 알 수 없거나 만료된 세션 {goal.session_id}")
            return GoalResponse.REJECT
        if goal.task_type not in TASK_TYPES or self.busy:
            self.get_logger().warn(f"거절: task_type={goal.task_type} busy={self.busy}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def say(self, session_id, text, mode=TabletState.TEXT, progress=-1.0):
        self.tablet.publish(TabletState(device_id=self.device_id, session_id=session_id,
                                        event_id=f"ui-{uuid.uuid4().hex[:8]}", screen_mode=mode,
                                        text=text, speak=True, progress=progress))

    def execute(self, handle):
        goal = handle.request
        self.busy = True
        data = {"session_id": goal.session_id, "task_id": goal.task_id, "task_type": goal.task_type,
                "utterance": goal.utterance, "include_item_ids": list(goal.include_item_ids),
                "exclude_item_ids": list(goal.exclude_item_ids),
                "return_access_card": goal.return_access_card, "timeout_sec": goal.timeout.sec}
        self.get_logger().info("ExecuteTask 수신: " + json.dumps(data, ensure_ascii=False))
        self.last_goal.publish(String(data=json.dumps(data, ensure_ascii=False)))
        name = TASK_NAMES.get(goal.task_type, goal.task_type)
        result = ExecuteTask.Result(task_id=goal.task_id, user_id="mock-user")
        try:
            for stage, progress in (("AUTHENTICATING", 0.2), ("WAITING_CONSENT", 0.4)):
                handle.publish_feedback(ExecuteTask.Feedback(task_id=goal.task_id, stage=stage,
                                                             progress=progress, message=f"{name} {stage}"))
                time.sleep(0.5)
            if self.ask_question:
                question_id = f"q-{uuid.uuid4().hex[:6]}"
                self.answered.clear()
                self.context_pub.publish(DialogueContext(
                    session_id=goal.session_id, task_id=goal.task_id, question_id=question_id,
                    question_type=DialogueContext.YES_NO, prompt=f"{name}을 진행해도 될까요?",
                    plan_summary=json.dumps(data, ensure_ascii=False), expires_at=stamp(20.0)))
                self.say(goal.session_id, f"{name}을 진행해도 될까요? 예 또는 아니요로 말씀해 주세요.")
                got = self.answered.wait(25.0)
                self.context_pub.publish(DialogueContext(session_id=goal.session_id, task_id=goal.task_id))
                if not got or self.answer != SubmitAnswer.Request.YES:
                    reason = "응답 시간 초과" if not got else "사용자가 거절"
                    self.say(goal.session_id, f"{name}을 취소했어요.")
                    result.status = status(OperationStatus.CANCELLED, reason)
                    handle.abort()
                    return result
            handle.publish_feedback(ExecuteTask.Feedback(task_id=goal.task_id, stage="DONE", progress=1.0,
                                                         message=f"{name} 완료"))
            self.say(goal.session_id, f"{name}을 완료했어요. (가짜 작업 관리자)", TabletState.PROGRESS, 1.0)
            result.status = status()
            handle.succeed()
            return result
        finally:
            self.busy = False
            self.sessions.pop(goal.session_id, None)

    def submit_answer(self, request, response):
        self.get_logger().info(f"SubmitAnswer {request.question_id}: {request.answer_type} "
                               f"'{request.transcript}' {list(request.selected_item_ids)}")
        self.answer = request.answer_type
        self.answered.set()
        response.status = status()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MockTaskManager()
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
        except KeyboardInterrupt:   # second Ctrl+C / SIGINT from ros2 launch during cleanup
            pass


if __name__ == "__main__":
    main()
