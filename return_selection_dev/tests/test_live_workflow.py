"""Whole tasks -> native DDS -> fake DB/CV/arm/existing RG2 messages only.

Every ROS name has a random /test_live_* prefix; all DBs/journals are /tmp.
No manufacturer node, Modbus connection, real camera or operating DB is used.
"""
from dataclasses import replace
from datetime import datetime, timezone
import importlib.util
import math
import os
import threading
import unittest
from unittest.mock import patch
from uuid import uuid4

from _support import DEV_ROOT
from main_executor_demo import load_scenario, make_request
from lockerbot_return_selection.fake_main_runtime import FakeMainRuntime
from lockerbot_return_selection.item_transfer import TransferPolicy, TransferStep
from lockerbot_return_selection.live_workflow import LiveWorkflowRuntime, LiveWorkflowSettings, load_live_workflow_settings
from lockerbot_return_selection.selection import Code, OperationStatus, SelectionError
from lockerbot_return_selection.item_transfer import ItemTransferExecutor


class LiveWorkflowGateTests(unittest.TestCase):
    def test_default_creates_no_ros_or_business_db(self):
        node = unittest.mock.Mock()
        runtime = LiveWorkflowRuntime(node)
        self.assertIsNone(runtime.transport)
        self.assertIsNone(runtime.item_executor)
        self.assertFalse(runtime.main.execution_enabled)
        self.assertEqual([], node.mock_calls)
        runtime.close()
        self.assertFalse(load_live_workflow_settings(DEV_ROOT / 'live_workflow.json').execution_enabled)

    def test_enable_requires_explicit_permission_and_integration_before_clients(self):
        node = unittest.mock.Mock()
        for options in ({}, {'allow_real_robot': True}):
            with self.assertRaises(SelectionError):
                LiveWorkflowRuntime(node, settings=LiveWorkflowSettings(True), journal=object(),
                    session_provider=lambda _: None, **options)
        self.assertEqual([], node.mock_calls)

    def test_malformed_runtime_configuration_is_rejected(self):
        for settings in (LiveWorkflowSettings(execution_enabled='false'),
                         LiveWorkflowSettings(service_timeout_seconds=float('nan')),
                         LiveWorkflowSettings(get_items_service='relative'),
                         LiveWorkflowSettings(service_timeout_seconds=True)):
            with self.assertRaises(ValueError):
                LiveWorkflowRuntime(settings=settings)

    def test_missing_teaching_and_out_of_workspace_block_before_ros_clients(self):
        from lockerbot_return_selection.teaching import load_teaching
        config = load_scenario(DEV_ROOT / 'main_executor_demo.json', 'go_out')
        with FakeMainRuntime(config) as world:
            node = unittest.mock.Mock()
            options = dict(settings=LiveWorkflowSettings(True), journal=world.journal,
                session_provider=lambda _: world.session, slot_provider=lambda *a, **k: (),
                blocker_provider=lambda *a: (), grasp_profile=lambda _: ('200', True),
                transform_pose=world.transform_pose, validate_path=world.validate_path,
                allow_real_robot=True, transfer_policy=TransferPolicy(True, .05, 5., .01),
                driver_settings=replace(world.settings, feedback_source='onrobot',
                                        open_width_mm=110., width_tolerance_mm=.5),
                connection_policy=world.connection_policy)
            partial = replace(world.teaching, entries=(replace(world.teaching.entries[0], position=None),
                                                       *world.teaching.entries[1:]))
            outside = replace(world.teaching, entries=(replace(world.teaching.entries[0], position=(5., 5., 5.)),
                                                       *world.teaching.entries[1:]))
            for teaching in (load_teaching(DEV_ROOT / 'robot_teaching.json'), partial, outside):
                with self.subTest(teaching=teaching.entries[0]), self.assertRaises(SelectionError):
                    LiveWorkflowRuntime(node, teaching=teaching, **options)
            self.assertEqual([], node.mock_calls)

    def test_record_only_item_executor_rejects_all_direct_motion_entries(self):
        executor = ItemTransferExecutor(None, TransferPolicy())
        self.assertEqual(Code.STATE_UNKNOWN, executor.execute_static(None).status.code)
        self.assertEqual(Code.STATE_UNKNOWN, executor.execute(None).status.code)


HAS_ROS = all(importlib.util.find_spec(name) is not None
              for name in ('rclpy', 'lockerbot_interfaces', 'dsr_msgs2', 'onrobot_rg_msgs'))


@unittest.skipUnless(HAS_ROS, 'ROS 인터페이스·드라이버 타입 미설치')
class LiveWorkflowDdsTests(unittest.TestCase):
    scenario = 'go_out'

    def setUp(self):
        import rclpy
        from rclpy.action import ActionServer
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from lockerbot_interfaces.action import DetectItems
        from lockerbot_interfaces.srv import GetItems, RecordItemResult
        from lockerbot_interfaces.msg import ItemState
        from onrobot_rg_msgs.msg import OnRobotRGInput
        from lockerbot_return_selection.ros_driver_transport import SERVICE_SUFFIXES, driver_service_types
        from lockerbot_return_selection.ros_adapter import (_set_status, _datetime_from_time,
                                                            mock_result_message)
        from lockerbot_return_selection.perception import DetectionQuery
        from lockerbot_return_selection.ros_executor_lifecycle import create_draining_executor

        config = load_scenario(DEV_ROOT / 'main_executor_demo.json', self.scenario)
        original = FakeMainRuntime._create_storage
        def current_storage(world):
            world.base_time = datetime.now(timezone.utc)
            original(world)
        with patch.object(FakeMainRuntime, '_create_storage', current_storage):
            self.world = FakeMainRuntime(config)
        self.addCleanup(self.world.close)
        self.world.now = lambda: datetime.now(timezone.utc)
        self.locations = {row['item_id']: row['location'] for row in self.world.storage.list_items('user-1')}
        self.world.physical_location = lambda item_id: self.locations[item_id]
        self.active_transfer = None
        self.revoked = False
        self.request_count = {'get': 0, 'record': 0, 'scan': 0}
        self.arm_calls = []
        self.context = Context()
        rclpy.init(context=self.context, domain_id=170 + os.getpid() % 40,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.addCleanup(self.context.shutdown)
        self.node = Node('live_task_manager_test', context=self.context)
        self.fake = Node('fake_live_services', context=self.context)
        self.addCleanup(self.fake.destroy_node)
        self.addCleanup(self.node.destroy_node)
        self.prefix = '/test_live_' + uuid4().hex
        self.settings = LiveWorkflowSettings(True, self.prefix + '/get', self.prefix + '/record',
                                             self.prefix + '/detect', 1.)
        self.driver_settings = replace(self.world.settings, namespace=self.prefix + '/dsr',
            gripper_service=self.prefix + '/gripper', status_topic=self.prefix + '/status',
            feedback_source='onrobot', open_width_mm=110., width_tolerance_mm=.5,
            poll_seconds=.005, service_timeout_seconds=.5)
        group = ReentrantCallbackGroup()
        self.group = group
        def get_items(request, response):
            self.request_count['get'] += 1
            for row in self.world.storage.list_items(request.user_id, stored_only=request.stored_only):
                item = ItemState()
                for field in row:
                    setattr(item, field, row[field] or '')
                response.items.append(item)
            _set_status(response.status, OperationStatus(Code.OK, 'fake DB 조회'))
            return response
        def record_result(request, response):
            self.request_count['record'] += 1
            message = request.result
            payload = {field: getattr(message, field) for field in (
                'event_id', 'user_id', 'item_id', 'action', 'outcome', 'target_location',
                'expected_updated_at', 'reason')}
            payload['occurred_at'] = _datetime_from_time(message.occurred_at)
            try:
                self.world.record_result(**payload)
                status = OperationStatus(Code.OK, 'fake DB 저장')
            except Exception as exc:
                status = OperationStatus(Code.STORAGE_ERROR, str(exc))
            _set_status(response.status, status)
            return response
        self.fake.create_service(GetItems, self.settings.get_items_service, get_items, callback_group=group)
        self.fake.create_service(RecordItemResult, self.settings.record_result_service, record_result, callback_group=group)
        def detect(handle):
            self.request_count['scan'] += 1
            goal = handle.request
            query = DetectionQuery(goal.session_id, goal.task_id, goal.location_id,
                                   tuple(goal.target_item_ids), goal.timeout.sec + goal.timeout.nanosec / 1e9)
            result = mock_result_message(self.world.scan(query).detections[0][1])
            handle.succeed()
            return result
        self.action = ActionServer(self.fake, DetectItems, self.settings.detect_items_action,
                                   execute_callback=detect, callback_group=group)
        self.addCleanup(self.action.destroy)
        # Fake controller updates physical world on release, before DB recording.
        # Recognition reads that world, not a fabricated successful placement reply.
        for key, service_type in driver_service_types(gripper=True).items():
            if 'digital_input' in key:
                continue
            name = (self.driver_settings.gripper_service if key == 'gripper_command' else
                    self.driver_settings.namespace + '/' + SERVICE_SUFFIXES[key])
            def call(request, response, key=key):
                fields = {field: getattr(request, field) for field in request.get_fields_and_field_types()}
                self.arm_calls.append((key, fields))
                was_gripped = self.world.transport.grip
                value = self.world.transport.call(key, fields, 1.)
                if key == 'gripper_command' and fields['command'] == '1100':
                    self.world.transport.grip = False
                    step = self.active_transfer
                    if was_gripped and step is not None:
                        actual = tuple(v / 1000 for v in self.world.transport.actual[:3])
                        if math.dist(actual, step.place_pose.position) < .001:
                            self.locations[step.item_id] = step.target_location
                            self.world.poses[step.item_id] = step.place_pose.position
                for field, value in vars(value).items():
                    setattr(response, field, value)
                return response
            self.fake.create_service(service_type, name, call, callback_group=group)
        self.publisher = self.fake.create_publisher(OnRobotRGInput, self.driver_settings.status_topic, 1)
        def status():
            message = OnRobotRGInput()
            message.ggwd = message.gwdf = 200 if self.world.transport.grip else 1100
            message.gsta = 2 if self.world.transport.grip else 0
            self.publisher.publish(message)
        self.timer = self.fake.create_timer(.005, status, callback_group=group)
        self.runtime = self.connect()
        self.addCleanup(lambda: self.runtime.close())
        self.executor = create_draining_executor(num_threads=6, context=self.context)
        self.executor.add_node(self.node)
        self.executor.add_node(self.fake)
        self.spin_errors = []
        def spin():
            try:
                self.executor.spin()
            except BaseException as exc:
                self.spin_errors.append(exc)
        self.thread = threading.Thread(target=spin)
        self.thread.start()
        self.addCleanup(self.stop)

    def stop(self):
        self.timer.cancel()
        self.assertTrue(self.executor.shutdown(timeout_sec=5.))
        self.thread.join(5.)
        self.assertFalse(self.thread.is_alive())
        self.assertEqual([], self.spin_errors)

    def connect(self, *, record_only=False):
        def session_provider(session_id):
            return None if self.revoked else self.world.session
        def path(step, commands):
            self.active_transfer = step if isinstance(step, TransferStep) else None
            return self.world.validate_path(step, commands)
        def slots(session, locations, **kwargs):
            return self.world.slots(locations, **kwargs)
        def blockers(query, batch):
            return self.world.scan(query).candidates
        runtime = LiveWorkflowRuntime(self.node, settings=self.settings, teaching=self.world.teaching,
            connection_policy=self.world.connection_policy, driver_settings=self.driver_settings,
            transfer_policy=TransferPolicy(True, .05, 5., .01), journal=self.world.journal,
            session_provider=session_provider, slot_provider=slots, blocker_provider=blockers,
            grasp_profile=lambda item: ('200', True), transform_pose=self.world.transform_pose,
            validate_path=path, allow_real_robot=not record_only, record_only=record_only)
        self.world.main = runtime.main
        return runtime

    def execute(self, scenario=None, task_id='live-task'):
        if scenario:
            self.world.config = load_scenario(DEV_ROOT / 'main_executor_demo.json', scenario)
        request = make_request(self.world.config, self.world.session.session_id, task_id)
        return self.runtime.execute_full_task(request, preferred_levels=self.world.config.get('preferred_levels', {}))

    def mutations(self):
        return [call for call in self.arm_calls if call[0] in ('move_line', 'gripper_command', 'move_stop')]

    def test_go_out_uses_shared_item_executor_and_existing_gripper_services(self):
        report = self.execute()
        self.assertTrue(report.status.success, report.issues)
        self.assertIs(self.runtime.main.item_executor, self.runtime.item_executor)
        self.assertEqual(('key-1',), report.completed_item_ids)
        self.assertEqual('tray:1', self.locations['key-1'])
        self.assertEqual('badge-slot:001', self.locations['card-1'])
        self.assertEqual(1, len(self.world.storage.item_history('key-1')))
        self.assertTrue(all(self.request_count.values()))
        commands = [fields['command'] for key, fields in self.arm_calls if key == 'gripper_command']
        self.assertIn('200', commands)
        self.assertIn('1100', commands)
        before = self.mutations()
        self.assertTrue(self.execute().replayed)
        self.assertEqual(before, self.mutations())

    def test_checkout_returns_card_from_holder_and_closes_only_belongings_drawer(self):
        report = self.execute('check_out')
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual({'key-1', 'card-1'}, set(report.completed_item_ids))
        self.assertFalse(report.open_drawer_locations)
        self.assertEqual(['drawer:main:level:1'], [a['location'] for a in report.actions if a['operation']=='OPEN_DRAWER'])

    def test_card_only_holder_return_uses_fake_ros_without_opening_drawers(self):
        report = self.execute('card_only')
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual(('card-1',), report.completed_item_ids)
        self.assertFalse(any(a['operation'] in ('OPEN_DRAWER','CLOSE_DRAWER') for a in report.actions))
        self.assertEqual('tray:1', self.locations['card-1'])
        self.assertTrue(self.arm_calls)
        self.assertEqual(1, len(self.world.storage.item_history('card-1')))

    def test_missing_access_card_never_reports_checkout_success(self):
        report = self.execute('missing_card')
        self.assertFalse(report.status.success)
        self.assertIn('card-1', report.unresolved_item_ids)
        self.assertEqual('badge-slot:001', self.locations['card-1'])

    def test_store_uses_pick_place_then_records_second_level(self):
        report = self.execute('store_level2')
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual('drawer:main:level:2', self.locations['ear-1'])
        row = next(r for r in self.world.storage.list_items('user-1') if r['item_id'] == 'ear-1')
        self.assertEqual('STORED', row['status'])

    def test_side_view_then_blocker_move_return_restore(self):
        origin = self.world.poses['balm-1']
        report = self.execute('occluded_return')
        self.assertTrue(report.status.success, report.issues)
        operations = [action['operation'] for action in report.actions]
        self.assertIn('TEMP_MOVE_ITEM', operations)
        self.assertIn('RESTORE_ITEM', operations)
        self.assertEqual(origin, self.world.poses['balm-1'])
        self.assertFalse(self.world.journal.pending_restorations())

    def test_partial_failure_does_not_repeat_successful_item(self):
        report = self.execute('partial_failure')
        self.assertFalse(report.status.success)
        self.assertIn('balm-1', report.completed_item_ids)
        self.assertNotIn('key-1', report.completed_item_ids)
        before = self.mutations()
        self.assertTrue(self.execute().replayed)
        self.assertEqual(before, self.mutations())
        self.assertEqual(1, len(self.world.storage.item_history('balm-1')))
        retry = self.execute('go_out', task_id='retry-failed-key')
        self.assertTrue(retry.status.success, retry.issues)
        self.assertEqual(('key-1',), retry.completed_item_ids)
        self.assertEqual(1, len(self.world.storage.item_history('balm-1')))
        self.assertEqual(1, len(self.world.storage.item_history('key-1')))

    def test_lost_db_ack_recovers_after_restart_without_motion_or_duplicate_record(self):
        report = self.execute('record_ack_lost')
        self.assertFalse(report.status.success)
        self.assertTrue(self.world.journal.pending_records())
        before = self.mutations()
        from lockerbot_return_selection.transfer_journal import TransferJournal
        self.runtime.close()
        self.world.journal.close()
        self.world.journal = TransferJournal(self.world.root / 'journal')
        self.runtime = self.connect(record_only=True)
        self.assertIsNone(self.runtime.item_executor.driver)
        self.assertIsNone(self.runtime.transport.action)
        status = self.runtime.retry_records(self.world.session.session_id)
        self.assertIn(status.code, (Code.OK, Code.STATE_UNKNOWN))  # open drawer still requires review
        self.assertFalse(self.world.journal.pending_records())
        self.runtime.retry_records(self.world.session.session_id)
        self.assertEqual(before, self.mutations())
        self.assertEqual(1, len(self.world.storage.item_history('key-1')))

    def test_revoked_authentication_blocks_before_any_service_call(self):
        self.revoked = True
        with self.assertRaises(SelectionError):
            self.execute()
        self.assertFalse(any(self.request_count.values()))
        self.assertFalse(self.mutations())

    def test_missing_empty_space_hook_blocks_before_clients(self):
        with patch.object(self.node, 'create_client', wraps=self.node.create_client) as create:
            with self.assertRaises(SelectionError):
                LiveWorkflowRuntime(self.node, settings=self.settings, journal=self.world.journal,
                    session_provider=lambda _: self.world.session, allow_real_robot=True)
            create.assert_not_called()
