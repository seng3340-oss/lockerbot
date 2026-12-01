"""가짜 타이머·콜백만 사용해 종료 순서와 종료 실패 검출을 확인한다."""

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import threading
import unittest

from _support import DEV_ROOT
from lockerbot_return_selection.ros_executor_lifecycle import create_draining_executor


class StrictRunnerTests(unittest.TestCase):
    def child(self, body):
        code = ("import sys,unittest,threading; "
                f"sys.path.insert(0,{str(DEV_ROOT / 'tests')!r}); "
                "from run_ros_tests import run_suite\n" + body +
                "\nraise SystemExit(run_suite(unittest.defaultTestLoader.loadTestsFromTestCase(Case)))")
        return subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=10)

    def test_background_thread_error_fails_otherwise_successful_suite(self):
        result = self.child("""
class Case(unittest.TestCase):
    def test_thread(self):
        def fail():raise ValueError('expected isolated thread error')
        thread=threading.Thread(target=fail);thread.start();thread.join()
""")
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("ROS 종료 검증 실패", result.stderr)

    def test_clean_suite_passes(self):
        result = self.child("""
class Case(unittest.TestCase):
    def test_clean(self):self.assertTrue(True)
""")
        self.assertEqual(0, result.returncode, result.stderr)
        self.assertIn("예외 0건", result.stderr)


HAS_ROS = importlib.util.find_spec("rclpy") is not None


@unittest.skipUnless(HAS_ROS, "ROS 미설치")
class ExecutorLifecycleTests(unittest.TestCase):
    def setUp(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        self.context = Context()
        rclpy.init(context=self.context, domain_id=170 + os.getpid() % 40,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.addCleanup(self.context.shutdown)
        self.node = Node("lifecycle_fake_timer", context=self.context)
        self.addCleanup(self.node.destroy_node)
        self.executor = create_draining_executor(num_threads=3, context=self.context)
        self.executor.add_node(self.node)
        self.thread = None
        self.spin_errors = []
        self.addCleanup(self.stop)

    def start(self):
        def spin():
            try:
                self.executor.spin()
            except Exception as exc:
                self.spin_errors.append(exc)
        self.thread = threading.Thread(target=spin)
        self.thread.start()

    def stop(self):
        self.assertTrue(self.executor.shutdown(timeout_sec=3.))
        if self.thread is not None:
            self.thread.join(3.)
            self.assertFalse(self.thread.is_alive())

    def test_take_handler_finishes_before_guard_and_workers_are_destroyed(self):
        entered, release, finished = threading.Event(), threading.Event(), threading.Event()
        original = self.executor._take_timer
        def take(timer):
            result = original(timer)
            entered.set()
            if not release.wait(2.):raise TimeoutError("test gate")
            return result
        self.executor._take_timer = take
        timer = self.node.create_timer(.001, finished.set)
        self.addCleanup(release.set)
        self.start()
        self.assertTrue(entered.wait(2.))
        timer.cancel()
        outcomes = []
        shutdown = threading.Thread(target=lambda: outcomes.append(self.executor.shutdown(timeout_sec=3.)))
        shutdown.start()
        try:
            self.assertFalse(finished.wait(.03))
            self.assertTrue(shutdown.is_alive())
            self.assertFalse(self.executor.resources_stopped)
            self.executor.wake()  # guard가 아직 유효해야 한다.
        finally:
            release.set()
            shutdown.join(3.)
        self.assertEqual([True], outcomes)
        self.assertTrue(finished.is_set())
        self.assertFalse(self.spin_errors)

    def test_timeout_does_not_destroy_context_or_cancel_running_work(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        def callback():
            entered.set()
            if not release.wait(2.):raise TimeoutError("test gate")
            return "finished"
        future = self.executor.create_task(callback)
        self.start()
        self.assertTrue(entered.wait(2.))
        self.assertFalse(self.executor.shutdown(timeout_sec=.02))
        self.assertFalse(self.executor.resources_stopped)
        self.assertTrue(self.context.ok())
        self.assertFalse(future.cancelled())
        self.executor.wake()
        release.set()
        self.assertTrue(self.executor.shutdown(timeout_sec=3.))
        self.assertEqual("finished", future.result())

    def test_done_callback_chain_is_drained_without_a_spin_thread(self):
        completed = []
        first = self.executor.create_task(lambda: completed.append("first"))
        def after(_):
            self.executor.create_task(lambda: completed.append("last"))
        first.add_done_callback(after)
        self.assertTrue(self.executor.shutdown(timeout_sec=3.))
        self.assertEqual(["first", "last"], completed)
        self.assertTrue(self.executor.shutdown(timeout_sec=0.))

    def test_callback_exception_is_reported_instead_of_silently_consumed(self):
        def fail():raise ValueError("expected callback failure")
        self.executor.create_task(fail)
        with self.assertRaises(RuntimeError) as caught:
            self.executor.shutdown(timeout_sec=3.)
        self.assertIsInstance(caught.exception.__cause__, ValueError)
        self.assertTrue(self.executor.resources_stopped)

    def test_unretrieved_ros_future_fails_strict_runner(self):
        result = StrictRunnerTests().child("""
class Case(unittest.TestCase):
    def test_future(self):
        from rclpy.task import Future
        future=Future();future.set_exception(ValueError('expected isolated future'));del future
""")
        self.assertEqual(1, result.returncode, result.stderr)
        self.assertIn("ROS 종료 검증 실패", result.stderr)
