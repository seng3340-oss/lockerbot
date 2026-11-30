"""Manual human evidence against isolated fake mechanics and /tmp SQLite only."""
from copy import deepcopy
from dataclasses import replace
from datetime import datetime, timezone
import importlib.util
import json
import math
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

from _support import DEV_ROOT
from main_executor_demo import load_scenario
from lockerbot_return_selection.fake_main_runtime import FakeMainRuntime
from lockerbot_return_selection.item_transfer import ItemTransferExecutor, TransferPolicy, TransferStep
from lockerbot_return_selection.manual_workflow import (
    ManualWorkflowRuntime, load_manual_config, make_manual_request, require_manual_ready,
)
from lockerbot_return_selection.selection import Code, SelectionError
from lockerbot_return_selection.transfer_journal import TransferJournal


def fixture_config(world, scenario='go_out'):
    config = load_manual_config(DEV_ROOT / 'manual_test.json')
    scene = load_scenario(DEV_ROOT / 'main_executor_demo.json', scenario)
    config.update(execution_enabled=True, operator_path_review_confirmed=True,
        user_id=world.session.user_id, session_id=world.session.session_id,
        base_frame='fixture_base', tcp_frame='fixture_tcp')
    config['task'].update(operation=scene['operation'],
        item_ids=scene.get('item_ids', scene.get('include_item_ids', [])),
        preferred_levels=scene.get('preferred_levels', {}))
    config['items'] = {item['id']: dict(name=item['name'], kind=item['kind'], status=item['status'],
        location_id=item['location'], position=list(item['position']), orientation=[1., 0., 0., 0.],
        taught=True, close_command='200', grasp_profile_confirmed=True) for item in world.config['items']}
    config['slots'] = {key: dict(location_id=location, position=position, orientation=[1., 0., 0., 0.], taught=True)
        for key, location, position in (
            ('tray1', 'tray:1', [.65, .55, .2]), ('tray2', 'tray:1', [.71, .55, .2]),
            ('drawer1', 'drawer:main:level:1', [.35, .1, .2]),
            ('drawer2', 'drawer:main:level:2', [.35, .35, .4]))}
    path = world.root / 'manual-config.json'
    path.write_text(json.dumps(config))
    return load_manual_config(path)


class ManualWorkflowTests(unittest.TestCase):
    def setUp(self):
        original = FakeMainRuntime._create_storage
        def create(world):
            world.base_time = datetime.now(timezone.utc)
            original(world)
        with patch.object(FakeMainRuntime, '_create_storage', create):
            self.world = FakeMainRuntime(load_scenario(DEV_ROOT / 'main_executor_demo.json', 'go_out'))
        self.addCleanup(self.world.close)
        self.config = fixture_config(self.world)
        self.locations = {row['item_id']: row['location'] for row in self.world.storage.list_items('user-1')}
        self.reject = set()
        self.audit = []
        self.active = None
        original_call = self.world.transport.call
        def call(key, fields, timeout):
            was_gripped = self.world.transport.grip
            result = original_call(key, fields, timeout)
            if key == 'gripper_command' and fields['command'] == 'o' and was_gripped and self.active:
                position = tuple(v / 1000 for v in self.world.transport.actual[:3])
                if math.dist(position, self.active.place_pose.position) < .001:
                    self.locations[self.active.item_id] = self.active.target_location
                    self.world.poses[self.active.item_id] = self.active.place_pose.position
            return result
        self.world.transport.call = call

    def confirm(self, kind, details):
        if kind in self.reject or details.get('item_id') in self.reject:
            return False
        if kind in ('ITEM_PRESENT', 'PLACEMENT_PRESENT'):
            item_id = details['item_id']
            return (self.locations[item_id] == details['location_id'] and
                    math.dist(self.world.poses[item_id], details['position']) < .001)
        if kind == 'SLOT_EMPTY':
            return not any(location == details['location_id'] and
                           math.dist(self.world.poses[item_id], details['position']) < .02
                           for item_id, location in self.locations.items())
        return kind == 'REVIEW_LINEAR_PATH'

    def runtime(self, config=None, *, record_only=False):
        def fake_connect(node, teaching, policy, settings, transfer, **hooks):
            self.assertTrue(hooks['allow_real_robot'])
            original = hooks['validate_path']
            def path(step, commands):
                self.active = step if isinstance(step, TransferStep) else None
                return original(step, commands)
            hooks['validate_path'] = path
            hooks.pop('allow_real_robot')
            self.world.driver.validate_path = path
            return ItemTransferExecutor(self.world.driver, transfer, **hooks)
        with patch('lockerbot_return_selection.manual_workflow.connect_item_executor', fake_connect):
            runtime = ManualWorkflowRuntime(Mock(), config=config or self.config, teaching=self.world.teaching,
                connection_policy=self.world.connection_policy, driver_settings=self.world.settings,
                transfer_policy=TransferPolicy(True, .05, 5., .01), storage=self.world.storage,
                session=self.world.session, journal=self.world.journal, confirm=self.confirm,
                audit=self.audit.append, allow_real_robot=True, record_only=record_only)
        # Memory transport has no ROS resources; use a harmless owned close callback.
        self.world.transport.close = lambda: None
        self.addCleanup(runtime.close)
        return runtime

    def test_default_disabled_and_offline_cli_from_other_directory_create_no_clients(self):
        node = Mock()
        runtime = ManualWorkflowRuntime(node, config=load_manual_config(DEV_ROOT / 'manual_test.json'))
        self.assertEqual(Code.STATE_UNKNOWN, runtime.execute().status.code)
        self.assertEqual([], node.mock_calls)
        command = [sys.executable, str(DEV_ROOT / 'manual_robot_test.py')]
        for arguments in ([], ['--execute']):
            result = subprocess.run(command + arguments, cwd='/tmp', capture_output=True, text=True, timeout=10)
            self.assertEqual(1, result.returncode)
            if not arguments:
                data = json.loads(result.stdout)
                self.assertFalse(data['ready'])
                self.assertEqual(0, data['service_clients_created'])

    def test_go_out_runs_existing_executor_then_human_destination_check_and_record(self):
        runtime = self.runtime()
        report = runtime.execute()
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual(('key-1',), report.completed_item_ids)
        self.assertIs(runtime.main.item_executor, runtime.item_executor)
        self.assertEqual('tray:1', self.locations['key-1'])
        self.assertEqual(1, len(self.world.storage.item_history('key-1')))
        self.assertEqual({'ITEM_PRESENT', 'SLOT_EMPTY', 'PLACEMENT_PRESENT', 'REVIEW_LINEAR_PATH'},
                         {entry['kind'] for entry in self.audit})
        before = self.world.transport.mutation_count()
        self.assertTrue(runtime.execute().replayed)
        self.assertEqual(before, self.world.transport.mutation_count())

    def test_checkout_requires_manually_confirmed_access_card(self):
        config = fixture_config(self.world, 'check_out')
        self.reject.add('card-1')
        report = self.runtime(config).execute()
        self.assertFalse(report.status.success)
        self.assertIn('card-1', report.unresolved_item_ids)
        self.assertFalse(self.world.storage.item_history('card-1'))

    def test_checkout_returns_both_items(self):
        report = self.runtime(fixture_config(self.world, 'check_out')).execute()
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual({'key-1', 'card-1'}, set(report.completed_item_ids))

    def test_store_confirms_tray_and_second_floor_slot(self):
        report = self.runtime(fixture_config(self.world, 'store_level2')).execute()
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual('drawer:main:level:2', self.locations['ear-1'])
        self.assertEqual('STORE', report.item_results[0].action)

    def test_operator_rejects_first_path_without_any_motion(self):
        self.reject.add('REVIEW_LINEAR_PATH')
        report = self.runtime().execute()
        self.assertFalse(report.status.success)
        self.assertEqual(0, self.world.transport.mutation_count())

    def test_missing_manual_enablement_never_constructs_driver(self):
        config = deepcopy(self.config)
        config['operator_path_review_confirmed'] = False
        with patch('lockerbot_return_selection.manual_workflow.connect_item_executor') as connect:
            with self.assertRaises(SelectionError):
                ManualWorkflowRuntime(Mock(), config=config, allow_real_robot=True)
            with self.assertRaises(SelectionError):
                ManualWorkflowRuntime(Mock(), config=self.config, allow_real_robot=False)
            connect.assert_not_called()

    def test_confirmation_audit_failure_blocks_before_first_motion(self):
        runtime = self.runtime()
        def failed_audit(entry):
            raise OSError('fake confirmation journal unavailable')
        runtime.evidence.audit = failed_audit
        self.assertFalse(runtime.execute().status.success)
        self.assertEqual(0, self.world.transport.mutation_count())

    def test_ambiguous_operator_reply_is_rejected(self):
        runtime = self.runtime()
        runtime.evidence.confirm = lambda *args: 'yes'
        self.assertFalse(runtime.execute().status.success)
        self.assertEqual(0, self.world.transport.mutation_count())

    def test_no_empty_slot_never_returns_item(self):
        self.reject.add('SLOT_EMPTY')
        report = self.runtime().execute()
        self.assertFalse(report.status.success)
        self.assertEqual('drawer:main:level:1', self.locations['key-1'])
        self.assertFalse(self.world.storage.item_history('key-1'))

    def test_no_destination_confirmation_is_unknown_and_never_replayed(self):
        self.reject.add('PLACEMENT_PRESENT')
        runtime = self.runtime()
        report = runtime.execute()
        self.assertFalse(report.status.success)
        self.assertNotEqual('SUCCESS', report.item_results[0].outcome)
        before = self.world.transport.mutation_count()
        runtime.execute()
        self.assertEqual(before, self.world.transport.mutation_count())

    def test_db_ack_loss_restart_record_only_recovery_does_not_move_or_duplicate(self):
        original = self.world.storage.record_item_result
        count = 0
        def lose_ack(**payload):
            nonlocal count
            count += 1
            result = original(**payload)
            if count == 1:
                raise OSError('fake committed result acknowledgement lost')
            return result
        self.world.storage.record_item_result = lose_ack
        runtime = self.runtime()
        self.assertFalse(runtime.execute().status.success)
        self.assertTrue(self.world.journal.pending_records())
        before = self.world.transport.mutation_count()
        runtime.close()
        self.world.journal.close()
        self.world.journal = TransferJournal(self.world.root / 'journal')
        recovery = self.runtime(record_only=True)
        self.assertIsNone(recovery.item_executor.driver)
        self.assertIn(recovery.retry_records().code, (Code.OK, Code.STATE_UNKNOWN))
        recovery.retry_records()
        self.assertFalse(self.world.journal.pending_records())
        self.assertEqual(before, self.world.transport.mutation_count())
        self.assertEqual(1, len(self.world.storage.item_history('key-1')))

    def test_missing_partial_outside_and_wrong_frame_poses_block_before_connect(self):
        variants = []
        for field, value in (('position', None), ('orientation', None), ('position', [5., 5., 5.])):
            config = deepcopy(self.config)
            config['items']['key-1'][field] = value
            variants.append(config)
        wrong = deepcopy(self.config)
        wrong['base_frame'] = 'wrong'
        variants.append(wrong)
        with patch('lockerbot_return_selection.manual_workflow.connect_item_executor') as connect:
            for config in variants:
                with self.subTest(config=config), self.assertRaises(SelectionError):
                    self.runtime(config)
            connect.assert_not_called()

    def test_bad_quaternion_nan_duplicate_keys_and_invalid_request_rejected(self):
        path = self.world.root / 'bad.json'
        for value in ([0., 0., 0., 0.], [0., 0., float('nan'), 1.]):
            config = deepcopy(self.config)
            config['items']['key-1']['orientation'] = value
            path.write_text(json.dumps(config))
            with self.assertRaises(ValueError):
                load_manual_config(path)
        path.write_text('{"execution_enabled":false,"execution_enabled":true}')
        with self.assertRaises(ValueError):
            load_manual_config(path)

    def test_evidence_time_is_after_actual_confirmation_and_has_no_blocker_guesses(self):
        from lockerbot_return_selection.perception import DetectionQuery
        runtime = self.runtime()
        before = datetime.now(timezone.utc)
        query = DetectionQuery(self.config['session_id'], 'manual', 'drawer:main:level:1', ('key-1',), 10.)
        scan = runtime.evidence.scan(query)
        self.assertFalse(scan.candidates)
        observation = scan.detections[0][1].items[0]
        self.assertGreaterEqual(observation.grasp_pose.observed_at, before)
        with self.assertRaises(SelectionError):
            runtime.transform_pose(replace(observation.grasp_pose, frame_id='camera'), 'fixture_base', 'fixture_tcp')


HAS_ROS = all(importlib.util.find_spec(name) is not None
              for name in ('rclpy', 'lockerbot_interfaces', 'dsr_msgs2', 'onrobot_rg_msgs'))


@unittest.skipUnless(HAS_ROS, '가짜 ROS 서비스용 타입 미설치')
class ManualWorkflowDdsTests(unittest.TestCase):
    def test_taught_item_whole_workflow_uses_real_ros_types_without_cv_request(self):
        from test_live_workflow import LiveWorkflowDdsTests
        fixture = LiveWorkflowDdsTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        fixture.runtime.close()
        config = fixture_config(fixture.world)
        audit = []
        def confirm(kind, details):
            if kind in ('ITEM_PRESENT', 'PLACEMENT_PRESENT'):
                item_id = details['item_id']
                return (fixture.locations[item_id] == details['location_id'] and
                        math.dist(fixture.world.poses[item_id], details['position']) < .001)
            if kind == 'SLOT_EMPTY':
                return not any(location == details['location_id'] and
                    math.dist(fixture.world.poses[item_id], details['position']) < .02
                    for item_id, location in fixture.locations.items())
            return kind == 'REVIEW_LINEAR_PATH'
        original = ManualWorkflowRuntime.validate_path
        def path(runtime, step, commands):
            fixture.active_transfer = step if isinstance(step, TransferStep) else None
            return original(runtime, step, commands)
        with patch.object(ManualWorkflowRuntime, 'validate_path', path):
            runtime = ManualWorkflowRuntime(fixture.node, config=config, teaching=fixture.world.teaching,
                connection_policy=fixture.world.connection_policy, driver_settings=fixture.driver_settings,
                transfer_policy=TransferPolicy(True, .05, 5., .01), storage=fixture.world.storage,
                session=fixture.world.session, journal=fixture.world.journal, confirm=confirm,
                audit=audit.append, allow_real_robot=True)
            fixture.runtime = runtime  # fixture cleanup drains callbacks before closing this runtime
            report = runtime.execute()
        self.assertTrue(report.status.success, report.issues)
        self.assertTrue(fixture.arm_calls)
        self.assertEqual(0, fixture.request_count['scan'])
        self.assertEqual(0, fixture.request_count['record'])  # explicitly owned local test DB
        self.assertEqual(1, len(fixture.world.storage.item_history('key-1')))
