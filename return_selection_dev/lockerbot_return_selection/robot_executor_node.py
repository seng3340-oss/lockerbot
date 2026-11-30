"""ExecuteRobotStep action wiring; importing this module never starts ROS.

The standalone entry point is disabled and creates no hardware clients. An
integrator supplies ONE ItemTransferExecutor and a read-only admission validator.
No perception, session registry, TF, or storage service contract is invented here.
"""

import threading

from .item_transfer import OPERATIONS
from .selection import Code, OperationStatus, SelectionError, require_text


ACTION_NAME = "/lockerbot/execute_robot_step"
STATIC_OPERATIONS = ("MOVE_NAMED_POSE", "OPEN_DRAWER", "CLOSE_DRAWER")


def validate_request(goal):
    """Cheap shape validation, before accepting a goal; live checks are injected."""
    from .ros_adapter import _duration_seconds

    for field in ("session_id", "task_id", "step_id", "operation"):
        require_text(getattr(goal, field, None), field)
    _duration_seconds(goal.timeout)
    if goal.operation not in STATIC_OPERATIONS + OPERATIONS:
        raise SelectionError(Code.INVALID_REQUEST, "지원하지 않는 로봇 단계입니다.")
    if goal.operation == "MOVE_NAMED_POSE":
        require_text(goal.named_pose, "named_pose")
    else:
        for field in ("user_id", "target_location"):
            require_text(getattr(goal, field, None), field)
    if goal.operation in OPERATIONS:
        for field in ("item_id", "source_location", "expected_updated_at"):
            require_text(getattr(goal, field, None), field)
        if goal.operation in ("STORE_ITEM", "RETURN_ITEM"):
            require_text(goal.result_event_id, "result_event_id")


class RobotExecutorServer:
    """One action server on a caller-owned node, with no request queue.

    validate_goal(goal) -> OperationStatus is a READ-ONLY, bounded callback for
    live authentication/ownership/admission. It runs at admission and just before
    dispatch. ItemTransferExecutor still performs all execution-time checks.
    The node must spin in a MultiThreadedExecutor (>= 2 threads); hardware/service
    callbacks must have a different or reentrant callback group.

    Cancellation is rejected: the backend has no cooperative stop/ack protocol.
    Rejection does not stop a running step. The original result remains available.
    """

    def __init__(self, node, *, item_executor=None, execution_enabled=False,
                 validate_goal=None, action_name=ACTION_NAME):
        if type(execution_enabled) is not bool:
            raise ValueError("execution_enabled는 bool이어야 합니다.")
        if execution_enabled and (not callable(getattr(item_executor, "execute_goal", None))
                                  or not callable(validate_goal)):
            raise ValueError("실행부와 최신 인증·소유자 검사 연결이 필요합니다.")
        require_text(action_name, "action_name")
        from lockerbot_interfaces.action import ExecuteRobotStep
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup

        self.node, self.item_executor = node, item_executor
        self.execution_enabled, self.validate_goal = execution_enabled, validate_goal
        self._action_type = ExecuteRobotStep
        self._goal_response, self._cancel_response = GoalResponse, CancelResponse
        self._reservation = threading.Lock()
        self._faulted = False
        self.server = ActionServer(
            node, ExecuteRobotStep, action_name, execute_callback=self._execute,
            goal_callback=self._accept, cancel_callback=self._cancel,
            callback_group=ReentrantCallbackGroup())

    def destroy(self):
        """Caller must finish active callbacks before destroying the server."""
        self.server.destroy()

    def _live_status(self, goal):
        status = self.validate_goal(goal)
        if not isinstance(status, OperationStatus):
            raise SelectionError(Code.STATE_UNKNOWN, "최신 요청 검사 결과를 확인하지 못했습니다.")
        if not status.success:
            raise SelectionError(status.code, status.message)

    def _accept(self, goal):
        # Reserve at ACCEPT time, not when execution eventually starts.
        if not self._reservation.acquire(blocking=False):
            return self._goal_response.REJECT
        accepted = False
        try:
            validate_request(goal)
            if self._faulted:
                raise SelectionError(Code.STATE_UNKNOWN, "실행부 예외 후 상태 확인이 필요합니다.")
            if self.execution_enabled:
                self._live_status(goal)
            accepted = True
            return self._goal_response.ACCEPT
        except Exception as exc:
            self.node.get_logger().warning(f"로봇 단계 접수 거절: {exc}")
            return self._goal_response.REJECT
        finally:
            if not accepted:
                self._reservation.release()

    def _cancel(self, goal_handle):
        self.node.get_logger().warning("취소 거절: 동작 중 안전 정지·결과 확인 연결이 없습니다. 원래 결과를 확인하세요.")
        return self._cancel_response.REJECT

    def _failure(self, code, message):
        from .ros_adapter import _set_status
        result = self._action_type.Result()
        _set_status(result.status, OperationStatus(code, message))
        return result

    def _feedback(self, handle, stage, progress, message):
        feedback = self._action_type.Feedback()
        feedback.step_id, feedback.stage = handle.request.step_id, stage
        feedback.progress, feedback.message = float(progress), message
        try:
            handle.publish_feedback(feedback)
        except Exception as exc:
            # A feedback delivery error must never discard a physical outcome.
            self.node.get_logger().warning(f"실행 피드백 전달 실패: {exc}")

    def _execute(self, handle):
        result = None
        try:
            self._feedback(handle, "VALIDATING", -1., "실행 연결과 최신 요청 상태를 확인합니다.")
            if not self.execution_enabled:
                result = self._failure(Code.STATE_UNKNOWN, "ROS 실행 노드는 기본 비활성 상태입니다. 로봇 서비스는 연결하지 않았습니다.")
            else:
                try:
                    self._live_status(handle.request)
                except SelectionError as exc:
                    result = self._failure(exc.code, str(exc))
                else:
                    self._feedback(handle, "EXECUTING", -1., "실행부의 완료·물품 결과 확인을 기다립니다.")
                    result = self.item_executor.execute_goal(handle.request)
                    if not isinstance(result, self._action_type.Result):
                        raise TypeError("ExecuteRobotStep.Result 응답이 필요합니다.")
                    from .ros_adapter import _status_from_message
                    _status_from_message(result.status)
        except Exception as exc:
            # Never retry, release the gripper, or fabricate an ItemResult here.
            # ItemTransferExecutor's journal retains any started/confirmed work.
            self._faulted = True
            failure = self._failure(Code.STATE_UNKNOWN, f"실행부 응답 미확정: {exc}. 자동 재실행하지 않습니다.")
            if isinstance(result, self._action_type.Result):
                # Preserve an already returned item event even if its overall
                # status is malformed; never erase a confirmed physical result.
                result.status = failure.status
            else:
                result = failure
        try:
            success = result.status.success
            self._feedback(handle, "COMPLETED" if success else "FAILED",
                           1. if success else -1., result.status.message)
            if success:
                handle.succeed()
            else:
                handle.abort()
            return result
        finally:
            self._reservation.release()


def create_robot_executor_node(*, context=None, **server_options):
    """Create a node only after the caller initializes rclpy; no driver factory."""
    from rclpy.node import Node
    node = Node("robot_executor_node", context=context)
    try:
        node.robot_executor_server = RobotExecutorServer(node, **server_options)
    except BaseException:
        node.destroy_node()
        raise
    return node


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

    rclpy.init(args=args)
    node = create_robot_executor_node()
    executor = MultiThreadedExecutor(num_threads=4, context=node.context)
    executor.add_node(node)
    node.get_logger().info("ExecuteRobotStep 대기 중; 실행 비활성, 로봇·그리퍼 클라이언트 없음.")
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.robot_executor_server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
