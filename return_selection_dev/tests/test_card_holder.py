"""Upper card holder and drawer belongings must never share drawer routing."""
from dataclasses import replace
import json
import unittest

from _support import DEV_ROOT
from main_executor_demo import load_scenario, make_request
from lockerbot_return_selection.fake_main_runtime import FakeMainRuntime
from lockerbot_return_selection.locations import is_card_holder, drawer_details
from lockerbot_return_selection.selection import Code
from lockerbot_return_selection.teaching import load_teaching


class CardHolderWorkflowTests(unittest.TestCase):
    def world(self, scenario='card_only', change=None):
        config = load_scenario(DEV_ROOT / 'main_executor_demo.json', scenario)
        if change:
            change(config)
        world = FakeMainRuntime(config)
        self.addCleanup(world.close)
        return world

    def execute(self, world, task='holder-test', **request_changes):
        request = make_request(world.config, world.session.session_id, task)
        return world.main.execute_full_task(replace(request, **request_changes), world.session)

    def assert_no_drawers(self, report):
        self.assertFalse(any(a['operation'] in ('OPEN_DRAWER', 'CLOSE_DRAWER') for a in report.actions))

    def test_card_only_uses_holder_and_never_opens_either_drawer(self):
        world = self.world()
        report = self.execute(world)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual(('card-1',), report.completed_item_ids)
        self.assert_no_drawers(report)
        scans = [a['location'] for a in report.actions if a['operation'] == 'SCAN']
        self.assertIn('badge-slot:001', scans)
        self.assertFalse(any(a.get('named_pose','').endswith(('view_45','view_60')) for a in report.actions))
        self.assertEqual(1, len(world.storage.item_history('card-1')))
        before = world.transport.mutation_count()
        world.reopen()
        self.assertTrue(self.execute(world).replayed)
        self.assertEqual(before, world.transport.mutation_count())

    def test_checkout_combines_card_holder_and_only_belongings_drawer(self):
        world = self.world('check_out')
        report = self.execute(world)
        self.assertTrue(report.status.success, report.issues)
        self.assertEqual({'key-1','card-1'}, set(report.completed_item_ids))
        opened = [a['location'] for a in report.actions if a['operation']=='OPEN_DRAWER']
        self.assertEqual(['drawer:main:level:1'], opened)

    def test_card_only_missing_is_failure_without_drawer_search(self):
        world = self.world(change=lambda c: c.update(faults={'missing_item_ids':['card-1']}))
        report = self.execute(world)
        self.assertFalse(report.status.success)
        self.assertEqual(('card-1',), report.unresolved_item_ids)
        self.assert_no_drawers(report)
        self.assertFalse(world.storage.item_history('card-1'))

    def test_legacy_card_in_second_drawer_is_rejected_before_first_motion(self):
        def change(config):
            next(i for i in config['items'] if i['id']=='card-1')['location']='drawer:main:level:2'
        world = self.world('check_out', change)
        report = self.execute(world)
        self.assertEqual(Code.INVALID_REQUEST, report.status.code)
        self.assertEqual(0, world.transport.mutation_count())

    def test_unconfigured_card_holder_blocks_before_opening_belongings_drawer(self):
        world = self.world('check_out')
        world.driver.teaching = replace(world.teaching, station_locations=('tray:1','buffer:1'))
        report = self.execute(world)
        self.assertFalse(report.status.success)
        self.assertEqual(0, world.transport.mutation_count())

    def test_outing_keeps_card_unless_explicitly_requested(self):
        world = self.world('go_out')
        report = self.execute(world)
        self.assertEqual(('key-1',), report.completed_item_ids)
        self.assertFalse(any(a.get('location')=='badge-slot:001' for a in report.actions))
        # Independent starting state tests the explicit card request.
        another = self.world('go_out')
        requested = self.execute(another, return_access_card=True)
        self.assertTrue(requested.status.success, requested.issues)
        self.assertEqual({'key-1','card-1'}, set(requested.completed_item_ids))

    def test_card_record_ack_loss_recovers_without_move_or_duplicate_record(self):
        world = self.world(change=lambda c: c.update(faults={'db_after_save_item_ids':['card-1']}))
        self.assertFalse(self.execute(world).status.success)
        self.assertTrue(world.journal.pending_records())
        before = world.transport.mutation_count()
        world.reopen()
        self.assertIn(world.main.retry_records().code,(Code.OK,Code.STATE_UNKNOWN))
        world.main.retry_records()
        self.assertEqual(before,world.transport.mutation_count())
        self.assertEqual(1,len(world.storage.item_history('card-1')))

    def test_holder_pose_must_be_taught_and_bad_location_is_not_a_drawer(self):
        world = self.world()
        data=json.loads(world.teaching.path.read_text())
        data['stations']['badge-slot:001']['approach']=None
        world.teaching.path.write_text(json.dumps(data))
        world.driver.teaching=load_teaching(world.teaching.path)
        report=self.execute(world)
        self.assertFalse(report.status.success)
        self.assertEqual(0,world.transport.mutation_count())
        self.assertTrue(is_card_holder('badge-slot:001'))
        self.assertFalse(is_card_holder('drawer:main:level:2'))
        self.assertIsNone(drawer_details('badge-slot:001')['drawer_level'])


class CardTransferBoundaryTests(unittest.TestCase):
    def setUp(self):
        from test_item_transfer import ItemTransferTests
        self.fixture=ItemTransferTests();self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)

    def test_low_level_card_from_drawer_is_blocked_without_commands(self):
        f=self.fixture
        f.context=replace(f.context,item=replace(f.context.item,kind='ACCESS_CARD'))
        self.assertEqual(Code.INVALID_REQUEST,f.run_step().status.code)
        self.assertEqual([],f.transport.calls)

    def test_card_cannot_be_temporarily_moved_as_drawer_occluder(self):
        f=self.fixture
        f.context=replace(f.context,item=replace(f.context.item,kind='ACCESS_CARD'))
        f.step=replace(f.step,operation='TEMP_MOVE_ITEM',result_event_id='',target_location='buffer:1')
        f.context=replace(f.context,slot=replace(f.context.slot,location_id='buffer:1'))
        self.assertFalse(f.run_step().status.success)
        self.assertEqual([],f.transport.calls)
