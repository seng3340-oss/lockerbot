"""Action -> executor -> isolated fake DDS services -> /tmp DB; no real drivers."""
from dataclasses import replace
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import uuid

from _support import DEV_ROOT
import test_item_transfer as fixtures
from lockerbot_return_selection.item_transfer import _encoded
from lockerbot_return_selection.robot_executor_node import (
    RobotExecutorServer, create_robot_executor_node, validate_request,
)
from lockerbot_return_selection.selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.ros_executor_lifecycle import create_draining_executor


class RequestValidationTests(unittest.TestCase):
    def goal(self, **changes):
        fields = dict(session_id="session", task_id="task", step_id="step",
                      operation="RETURN_ITEM", user_id="u1", item_id="item",
                      source_location="drawer:main:level:1", target_location="tray:1",
                      result_event_id="event", expected_updated_at="version",
                      timeout=SimpleNamespace(sec=10, nanosec=0))
        fields.update(changes)
        return SimpleNamespace(**fields)

    def test_missing_input_rejected(self):
        for field in ("session_id", "task_id", "step_id", "user_id", "item_id",
                      "source_location", "target_location", "expected_updated_at", "result_event_id"):
            with self.subTest(field=field), self.assertRaises(SelectionError):
                validate_request(self.goal(**{field: ""}))
        with self.assertRaises(SelectionError):
            validate_request(self.goal(operation="UNSUPPORTED"))

    def test_invalid_timeout_rejected(self):
        for sec, nanosec in ((0, 0), (-1, 0), (0, 1_000_000_000)):
            with self.assertRaises(SelectionError):
                validate_request(self.goal(timeout=SimpleNamespace(sec=sec, nanosec=nanosec)))

    def test_temporary_operations_need_no_final_event(self):
        for operation in ("TEMP_MOVE_ITEM", "RESTORE_ITEM"):
            validate_request(self.goal(operation=operation, result_event_id=""))

    def test_import_does_not_load_ros(self):
        code = ("import sys; import lockerbot_return_selection.robot_executor_node; "
                "assert 'rclpy' not in sys.modules; assert 'dsr_msgs2' not in sys.modules")
        result = subprocess.run([sys.executable, "-c", code], cwd=DEV_ROOT,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(0, result.returncode, result.stderr)


class StaticJournalTests(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.ItemTransferTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.goal = self.fixture.fixture.fixture.goal()

    def restart(self):
        f = self.fixture
        f.driver = f.fixture.make()  # Drop backend caches and the in-memory fault latch.
        f.restart()

    def test_completed_static_replays_and_changed_identity_conflicts(self):
        f = self.fixture
        self.assertTrue(f.executor.execute_static(self.goal).status.success)
        before = list(f.transport.calls)
        self.restart()
        self.assertTrue(f.executor.execute_static(self.goal).status.success)
        self.assertEqual(before, f.transport.calls)
        self.goal.named_pose = "camera_main_level_2_view_45"
        self.assertEqual(Code.EVENT_CONFLICT, f.executor.execute_static(self.goal).status.code)

    def test_started_static_blocks_same_new_and_transfer_requests_after_restart(self):
        f = self.fixture
        step = f.executor._static.prepare(self.goal)
        key = json.dumps([step.session_id, step.task_id, step.step_id])
        fingerprint = json.dumps(_encoded(step), sort_keys=True, allow_nan=False)
        f.journal.begin(key, fingerprint, None)
        self.restart()
        self.assertEqual(Code.STATE_UNKNOWN, f.executor.execute_static(self.goal).status.code)
        self.goal.step_id = "new-static"
        self.assertEqual(Code.STATE_UNKNOWN, f.executor.execute_static(self.goal).status.code)
        self.assertEqual(Code.STATE_UNKNOWN, f.run_step().status.code)
        self.assertEqual([], f.transport.calls)

    def test_static_transport_failure_survives_restart(self):
        f = self.fixture
        f.transport.raise_key = "move_line"
        self.assertFalse(f.executor.execute_static(self.goal).status.success)
        before = list(f.transport.calls)
        self.restart()
        self.assertFalse(f.executor.execute_static(self.goal).status.success)
        self.goal.step_id = "another-static"
        self.assertFalse(f.executor.execute_static(self.goal).status.success)
        self.assertEqual(before, f.transport.calls)

    def test_pre_motion_rejection_does_not_block_new_step(self):
        f = self.fixture
        original = f.driver.validate_path
        f.driver.validate_path = lambda *args: OperationStatus(Code.POSE_INVALID, "fake path blocked")
        self.assertFalse(f.executor.execute_static(self.goal).status.success)
        self.assertEqual([], f.journal.blockers())
        f.driver.validate_path = original
        self.goal.step_id = "fresh-static"
        self.assertTrue(f.executor.execute_static(self.goal).status.success)

    def test_static_and_transfer_cannot_reuse_step_identity(self):
        f = self.fixture
        self.goal.step_id = f.step.step_id
        self.assertTrue(f.executor.execute_static(self.goal).status.success)
        before = list(f.transport.calls)
        self.assertEqual(Code.EVENT_CONFLICT, f.run_step().status.code)
        self.assertEqual(before, f.transport.calls)

    def test_result_save_failure_leaves_restart_blocker(self):
        f = self.fixture
        def fail(*args, **kwargs):
            raise OSError("fake journal unavailable after movement")
        f.journal.finish_static = fail
        self.assertEqual(Code.STORAGE_ERROR, f.executor.execute_static(self.goal).status.code)
        before = list(f.transport.calls)
        self.restart()
        self.assertEqual(Code.STATE_UNKNOWN, f.executor.execute_static(self.goal).status.code)
        self.assertEqual(before, f.transport.calls)


HAS_ROS = all(importlib.util.find_spec(name) is not None
              for name in ("rclpy", "lockerbot_interfaces", "dsr_msgs2", "onrobot_rg_msgs"))


@unittest.skipUnless(HAS_ROS, "ROS 인터페이스·드라이버 타입 미설치")
class NativeRobotExecutorTests(unittest.TestCase):
    def setUp(self, *, onrobot=False, digital=False):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from lockerbot_interfaces.action import ExecuteRobotStep
        from lockerbot_return_selection.ros_driver_transport import (
            SERVICE_SUFFIXES, DIGITAL_OUTPUT_SUFFIXES, connect_doosan_backend, driver_service_types,
        )
        self.fixture = fixtures.ItemTransferTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        f = self.fixture
        environment = patch.dict(os.environ, {
            "ROS_LOG_DIR": str(f.root / "ros-log"),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        })
        environment.start()
        for key in ("ROS_LOCALHOST_ONLY", "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_STATIC_PEERS"):
            os.environ.pop(key, None)
        self.addCleanup(environment.stop)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=170 + os.getpid() % 40,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.addCleanup(self.context.shutdown)
        self.node = Node("robot_executor_node", context=self.context)
        self.fake_node = Node("fake_driver", context=self.context)
        self.client_node = Node("test_request", context=self.context)
        self.addCleanup(self.client_node.destroy_node)
        self.addCleanup(self.fake_node.destroy_node)
        self.addCleanup(self.node.destroy_node)
        self.prefix = "/test_executor_" + uuid.uuid4().hex
        self.settings = replace(f.driver.settings, namespace=self.prefix + "/dsr",
            gripper_service=self.prefix + "/gripper", gripper_topic=self.prefix + "/joints",
            service_timeout_seconds=.5, poll_seconds=.005)
        if digital:
            onrobot = True
        if onrobot:
            self.settings = replace(self.settings, feedback_source="onrobot",
                status_topic=self.prefix + "/status", open_width_mm=110., width_tolerance_mm=.5,
                busy_index=None, grip_index=None, joint_name=None, open_joint_rad=None, joint_tolerance_rad=None)
        if digital:
            from test_control_box_gripper import digital_settings, FakeDigitalDevice
            self.settings = digital_settings(self.settings, pulse_seconds=.02)
            f.transport = FakeDigitalDevice(self.settings, f.fixture.clock)
        self.status_bits_override = None
        self.types = driver_service_types(gripper=not digital, digital_output=digital)
        self.dropped_key = None
        self.services = {}
        self.group = ReentrantCallbackGroup()
        for key, service_type in self.types.items():
            name = (self.settings.gripper_service if key == "gripper_command" else
                    self.settings.namespace + "/" + {**SERVICE_SUFFIXES, **DIGITAL_OUTPUT_SUFFIXES}[key])
            def callback(request, response, key=key):
                fields = {field: getattr(request, field) for field in request.get_fields_and_field_types()}
                value = f.transport.call(key, fields, 1.)
                if onrobot and key == "gripper_command" and fields["command"] == "1100":
                    f.transport.grip = False
                    f.transport.joint = f.transport.settings.open_joint_rad
                if self.dropped_key == key:
                    time.sleep(.7)  # Applied fake command; acknowledgement misses deadline.
                for field, data in vars(value).items():
                    setattr(response, field, data)
                return response
            self.services[key] = self.fake_node.create_service(
                service_type, name, callback, callback_group=self.group)
        if onrobot:
            from onrobot_rg_msgs.msg import OnRobotRGInput
            publisher = self.fake_node.create_publisher(OnRobotRGInput, self.settings.status_topic, 1)
        else:
            publisher = self.fake_node.create_publisher(JointState, self.settings.gripper_topic, 10)
        def publish_joint():
            if onrobot:
                message = OnRobotRGInput()
                message.gfof = 0
                message.ggwd = message.gwdf = 200 if f.transport.grip else 1100
                message.gsta = (int(f.transport.busy) | (int(f.transport.grip) << 1)
                    if self.status_bits_override is None else self.status_bits_override)
            else:
                message = JointState()
                message.name, message.position = [self.settings.joint_name], [float(f.transport.joint)]
            publisher.publish(message)
        self.joint_timer = self.fake_node.create_timer(.005, publish_joint, callback_group=self.group)
        # This explicit connection targets only our unique fake service namespace.
        backend = connect_doosan_backend(self.node, f.driver.teaching, f.driver.policy,
            self.settings, allow_real_robot=True, validate_path=f.path)
        self.addCleanup(backend.transport.close)
        f.driver = backend
        f.executor = f.make()
        self.admission_status = OperationStatus(Code.OK, "fake authenticated session")
        self.admission_calls = 0
        self.server = RobotExecutorServer(self.node, item_executor=f.executor,
            execution_enabled=True, validate_goal=self.admit, action_name=self.prefix + "/execute")
        self.addCleanup(lambda: self.server.destroy())
        self.client = ActionClient(self.client_node, ExecuteRobotStep, self.prefix + "/execute")
        self.addCleanup(self.client.destroy)
        self.spin_errors = []
        self.start_spin()
        self.addCleanup(self.stop_spin)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.))

    def start_spin(self):
        self.joint_timer.reset()
        self.spin = create_draining_executor(num_threads=6, context=self.context)
        for node in (self.node, self.fake_node, self.client_node):
            self.spin.add_node(node)
        def spin():
            try:
                self.spin.spin()
            except Exception as exc:
                self.spin_errors.append(exc)
        self.thread = threading.Thread(target=spin)
        self.thread.start()

    def stop_spin(self):
        self.server.close_admission()
        self.joint_timer.cancel()
        if self.thread.is_alive():
            self.assertTrue(self.spin.shutdown(timeout_sec=5.))
        self.thread.join(timeout=5.)
        self.assertFalse(self.thread.is_alive())
        self.assertEqual([], self.spin_errors, "ROS 백그라운드 예외를 테스트 실패로 보고합니다.")

    def admit(self, goal):
        self.admission_calls += 1
        return self.admission_status

    def goal(self):
        helper = fixtures.NativeItemTransferTests()
        helper.fixture = self.fixture
        return helper.goal()

    def static_goal(self, operation="MOVE_NAMED_POSE", step_id="static-1"):
        goal = self.goal()
        goal.operation, goal.step_id = operation, step_id
        goal.named_pose = "camera_main_level_1_view_45"
        goal.target_location = "drawer:main:level:1"
        return goal

    def wait_future(self, future, timeout=8.):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        self.assertTrue(event.wait(timeout), "ROS future timeout")
        return future.result()

    def send(self, goal=None, **kwargs):
        handle = self.wait_future(self.client.send_goal_async(self.goal() if goal is None else goal, **kwargs))
        self.assertTrue(handle.accepted)
        return self.wait_future(handle.get_result_async())

    def restart(self):
        from lockerbot_return_selection.doosan_driver import DoosanRG2Backend
        f = self.fixture
        old = f.driver
        f.driver = DoosanRG2Backend(old.teaching, old.policy, old.settings,
            transport=old.transport, validate_path=old.validate_path)
        f.restart()

    def test_default_node_blocks_without_driver_clients(self):
        node = create_robot_executor_node(context=self.context, node_name="disabled_executor_test",
                                          action_name=self.prefix + "/disabled")
        self.spin.add_node(node)
        client = type(self.client)(self.client_node, self.server._action_type, self.prefix + "/disabled")
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=5.))
            handle = self.wait_future(client.send_goal_async(self.goal()))
            self.assertTrue(handle.accepted)
            response = self.wait_future(handle.get_result_async())
            self.assertEqual(Code.STATE_UNKNOWN, response.result.status.code)
            self.assertEqual(6, response.status)  # STATUS_ABORTED
            self.assertEqual([], list(node.clients))
            self.assertEqual([], self.fixture.transport.calls)
        finally:
            node.robot_executor_server.close_admission()
            self.stop_spin()
            client.destroy()
            node.robot_executor_server.destroy()
            node.destroy_node()

    def test_normal_return_crosses_dds_and_records_item_event(self):
        feedback = []
        response = self.send(feedback_callback=lambda value: feedback.append(value.feedback))
        self.assertEqual(4, response.status)  # STATUS_SUCCEEDED
        self.assertTrue(response.result.status.success, response.result.status.message)
        self.assertTrue(response.result.has_item_result)
        self.assertEqual("SUCCESS", response.result.item_result.outcome)
        self.assertEqual("ON_TRAY", self.fixture.db.list_items("u1")[0]["status"])
        self.assertEqual(6, self.fixture.transport.moves)
        self.assertGreaterEqual(self.admission_calls, 2)
        self.assertTrue(any(value.stage == "EXECUTING" for value in feedback))
        self.assertTrue(all(-1. <= value.progress <= 1. for value in feedback))

    def test_force_limit_stops_item_executor_over_dds(self):
        from dsr_msgs2 import srv
        from lockerbot_return_selection.exception_manager import load_policy
        from lockerbot_return_selection.motion_monitor import load_motion_policy
        from lockerbot_return_selection.ros_driver_transport import (
            TOOL_FORCE_SUFFIX, connect_doosan_backend, driver_service_types,
        )
        from lockerbot_return_selection.safety_stop import StopSettings
        import yaml

        if not hasattr(srv, 'GetToolForce'):
            self.skipTest('GetToolForce ROS 인터페이스 미설치')

        def report_force(request, response):
            response.success = request.ref == 0
            response.tool_force = [10., 0., 0., 0., 0., 0.]
            return response

        self.fake_node.create_service(srv.GetToolForce, self.settings.namespace + '/' + TOOL_FORCE_SUFFIX,
                                      report_force, callback_group=self.group)
        f = self.fixture
        config = Path(__file__).resolve().parents[1] / 'config'
        backend = connect_doosan_backend(
            self.node, f.driver.teaching, f.driver.policy, self.settings,
            allow_real_robot=True, validate_path=f.path,
            service_types=driver_service_types(gripper=True, motion_monitor=True),
            stop_settings=StopSettings(1, poll_interval_sec=.005),
            motion_policy=load_motion_policy(config / 'motion_monitor_test.yaml'),
            grip_policy=yaml.safe_load((config / 'safety_policy.yaml').read_text(encoding='utf-8')),
            exception_policy=load_policy(config / 'exception_policy.yaml'),
            read_grip=lambda timeout: self.fail('파지 중이 아닌 이동에서 RG2 상태를 읽었습니다.'),
        )
        try:
            f.executor.driver = backend
            response = self.send()
            self.assertEqual(Code.STATE_UNKNOWN, response.result.status.code)
            self.assertIn('RB-06', response.result.status.message)
            self.assertEqual(1, f.transport.moves)
            self.assertEqual(1, sum(key == 'move_stop' for key, _, _ in f.transport.calls))
        finally:
            self.stop_spin()
            backend.transport.close()

    def test_missing_input_and_expired_session_rejected(self):
        goal = self.goal()
        goal.item_id = ""
        self.assertFalse(self.wait_future(self.client.send_goal_async(goal)).accepted)
        self.admission_status = OperationStatus(Code.SESSION_EXPIRED, "fake expired session")
        self.assertFalse(self.wait_future(self.client.send_goal_async(self.goal())).accepted)
        self.assertEqual([], self.fixture.transport.calls)

    def test_session_rechecked_before_dispatch(self):
        def admit(goal):
            self.admission_calls += 1
            return OperationStatus(Code.OK if self.admission_calls == 1 else Code.SESSION_EXPIRED, "fake session")
        self.server.validate_goal = admit
        self.assertEqual(Code.SESSION_EXPIRED, self.send().result.status.code)
        self.assertEqual([], self.fixture.transport.calls)

    def test_missing_observation_fails_without_motion(self):
        f = self.fixture
        def missing(step):
            raise SelectionError(Code.NOT_FOUND, "fake missing item")
        f.executor.resolve_context = missing
        response = self.send()
        self.assertEqual(Code.NOT_FOUND, response.result.status.code)
        self.assertFalse(response.result.has_item_result)
        self.assertEqual([], f.transport.mutations())

    def test_db_failure_preserves_success_and_records_only_retry(self):
        f = self.fixture
        def fail(**payload):
            raise OSError("fake DB down")
        f.executor.record_result = fail
        response = self.send()
        self.assertEqual(Code.STORAGE_ERROR, response.result.status.code)
        self.assertTrue(response.result.has_item_result)
        self.assertEqual("SUCCESS", response.result.item_result.outcome)
        original = response.result.item_result
        before = list(f.transport.calls)
        f.executor.record_result = f.db.record_item_result
        self.assertTrue(f.executor.retry_records().success)
        replay = self.send().result
        self.assertTrue(replay.status.success)
        self.assertEqual(original, replay.item_result)
        self.assertEqual(before, f.transport.calls)

    def test_lost_ack_returns_unknown_and_never_reissues_move(self):
        f = self.fixture
        self.dropped_key = "move_line"
        response = self.send()
        self.assertEqual(Code.TIMEOUT, response.result.status.code)
        self.assertTrue(response.result.has_item_result)
        self.assertEqual("UNKNOWN", response.result.item_result.outcome)
        self.assertEqual(1, f.transport.moves)
        self.assertEqual(response.result.item_result, self.send().result.item_result)
        self.assertEqual(1, f.transport.moves)
        self.assertEqual("UNKNOWN", f.db.list_items("u1")[0]["status"])

    def test_unavailable_service_never_sends_motion(self):
        self.stop_spin()
        self.server._closing.clear()  # stop_spin closes admission for shutdown; this test keeps using the server
        self.fake_node.destroy_service(self.services.pop("get_current_tcp"))
        self.start_spin()
        self.assertFalse(self.send().result.status.success)
        self.assertEqual([], self.fixture.transport.mutations())

    def test_restart_replays_transfer_and_static_results(self):
        f = self.fixture
        first = self.send()
        static = self.send(self.static_goal())
        self.assertTrue(static.result.status.success, static.result.status.message)
        before = list(f.transport.calls)
        self.stop_spin()
        self.server.destroy()
        self.restart()
        self.server = RobotExecutorServer(self.node, item_executor=f.executor,
            execution_enabled=True, validate_goal=self.admit, action_name=self.prefix + "/execute")
        self.start_spin()
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.))
        self.assertEqual(first.result.item_result, self.send().result.item_result)
        self.assertTrue(self.send(self.static_goal()).result.status.success)
        self.assertEqual(before, f.transport.calls)

    def test_restart_started_record_blocks_old_and_new_motion(self):
        f = self.fixture
        key = json.dumps([f.step.session_id, f.step.task_id, f.step.step_id])
        fingerprint = json.dumps(_encoded(f.step), sort_keys=True, allow_nan=False)
        f.journal.begin(key, fingerprint, f.step.result_event_id)
        self.restart()
        self.server.item_executor = f.executor
        self.assertEqual(Code.STATE_UNKNOWN, self.send().result.status.code)
        self.assertEqual(Code.STATE_UNKNOWN, self.send(self.static_goal()).result.status.code)
        self.assertEqual([], f.transport.calls)

    def test_pending_restore_blocks_close(self):
        f = self.fixture
        f.move_temporarily()
        before = list(f.transport.calls)
        self.assertEqual(Code.STATE_UNKNOWN, self.send(self.static_goal("CLOSE_DRAWER")).result.status.code)
        self.assertEqual(before, f.transport.calls)

    def test_busy_and_cancel_rejection_preserve_original_result(self):
        f = self.fixture
        entered, proceed = threading.Event(), threading.Event()
        original = f.executor.verify_placement
        def block(*args):
            entered.set()
            if not proceed.wait(5.):
                raise TimeoutError("test synchronization timeout")
            return original(*args)
        f.executor.verify_placement = block
        handle = self.wait_future(self.client.send_goal_async(self.goal()))
        try:
            self.assertTrue(handle.accepted)
            self.assertTrue(entered.wait(5.))
            self.assertFalse(self.wait_future(self.client.send_goal_async(self.goal())).accepted)
            self.assertEqual([], list(self.wait_future(handle.cancel_goal_async()).goals_canceling))
        finally:
            proceed.set()
        response = self.wait_future(handle.get_result_async())
        self.assertTrue(response.result.status.success, response.result.status.message)
        self.assertEqual(6, f.transport.moves)

    def test_unexpected_exception_latches_admission(self):
        def fail(goal):
            raise OSError("fake response lost")
        self.server.item_executor = SimpleNamespace(execute_goal=fail)
        self.assertEqual(Code.STATE_UNKNOWN, self.send().result.status.code)
        self.assertFalse(self.wait_future(self.client.send_goal_async(self.goal())).accepted)
        self.assertEqual([], self.fixture.transport.calls)

    def test_shutdown_admission_preserves_active_goal_and_rejects_early_destroy(self):
        entered, proceed = threading.Event(), threading.Event()
        original = self.fixture.executor.verify_placement
        def block(*args):
            entered.set()
            if not proceed.wait(5.):raise TimeoutError("test synchronization timeout")
            return original(*args)
        self.fixture.executor.verify_placement = block
        handle = self.wait_future(self.client.send_goal_async(self.goal()))
        try:
            self.assertTrue(entered.wait(5.))
            with self.assertRaises(RuntimeError):
                self.server.destroy()
            self.assertFalse(self.wait_future(self.client.send_goal_async(self.goal())).accepted)
        finally:
            proceed.set()
        self.assertTrue(self.wait_future(handle.get_result_async()).result.status.success)
        self.assertEqual(6, self.fixture.transport.moves)

    def test_enabled_server_requires_executor_and_validator(self):
        for options in ({}, {"item_executor": self.fixture.executor}):
            with self.assertRaises(ValueError):
                RobotExecutorServer(self.node, execution_enabled=True, **options)

    def test_partial_failure_preserves_confirmed_item_result(self):
        original = self.fixture.executor.execute_goal
        def partial(goal):
            result = original(goal)
            result.status.success = False
            result.status.code = int(Code.PARTIAL_FAILURE)
            result.status.message = "fake overall partial failure"
            return result
        self.server.item_executor = SimpleNamespace(execute_goal=partial)
        response = self.send()
        self.assertEqual(6, response.status)
        self.assertEqual(Code.PARTIAL_FAILURE, response.result.status.code)
        self.assertTrue(response.result.has_item_result)
        self.assertEqual("SUCCESS", response.result.item_result.outcome)

    def test_invalid_overall_status_keeps_returned_item_event(self):
        original = self.fixture.executor.execute_goal
        def invalid(goal):
            result = original(goal)
            result.status.code = int(Code.INVALID_REQUEST)  # Deliberate success/code contradiction.
            return result
        self.server.item_executor = SimpleNamespace(execute_goal=invalid)
        response = self.send()
        self.assertEqual(Code.STATE_UNKNOWN, response.result.status.code)
        self.assertTrue(response.result.has_item_result)
        self.assertEqual("SUCCESS", response.result.item_result.outcome)

    def test_installed_entrypoint_in_separate_process_remains_disabled(self):
        self.check_installed_entrypoint(signal.SIGINT)

    def test_installed_entrypoint_sigterm_drains_without_cleanup_errors(self):
        self.check_installed_entrypoint(signal.SIGTERM)

    def check_installed_entrypoint(self, stop_signal):
        from ament_index_python.packages import get_package_prefix, PackageNotFoundError
        try:
            prefix = Path(get_package_prefix("lockerbot_return_selection"))
        except PackageNotFoundError:
            self.skipTest("새 ament 패키지 빌드 미설치")
        executable = prefix / "lib/lockerbot_return_selection/robot_executor_node"
        environment = dict(os.environ, ROS_DOMAIN_ID=str(170 + os.getpid() % 40))
        process = subprocess.Popen([str(executable), "--ros-args", "-r", "__node:=disabled_cli"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=environment)
        client = type(self.client)(self.client_node, self.server._action_type, "/lockerbot/execute_robot_step")
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=8.),
                            f"domain={self.context.get_domain_id()}, nodes={self.client_node.get_node_names_and_namespaces()}")
            handle = self.wait_future(client.send_goal_async(self.goal()))
            self.assertTrue(handle.accepted)
            result = self.wait_future(handle.get_result_async())
            self.assertEqual(Code.STATE_UNKNOWN, result.result.status.code)
            self.assertEqual([], self.fixture.transport.calls)
        finally:
            self.stop_spin()
            client.destroy()
            process.send_signal(stop_signal)
            process.send_signal(stop_signal)  # 반복 종료 요청도 context를 먼저 파괴하면 안 된다.
            try:
                stdout, stderr = process.communicate(timeout=8.)
            except subprocess.TimeoutExpired:
                process.kill()
                stdout, stderr = process.communicate()
            self.assertEqual(0, process.returncode, stdout + stderr)
            for marker in ("InvalidHandle", "The following exception was never retrieved", "Exception in thread"):
                self.assertNotIn(marker, stderr, stdout + stderr)
