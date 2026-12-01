import unittest
from dataclasses import replace
from pathlib import Path
from lockerbot_return_selection.exception_manager import Action, Context, ExceptionManager, load_policy


class TestExceptionManager(unittest.TestCase):
    def setUp(self):
        self.now = 10
        self.policy = load_policy(Path(__file__).resolve().parents[1] / 'config/exception_policy.yaml')
        self.m = ExceptionManager(self.policy, clock=lambda: self.now)
        self.c = Context('task','lip','pick',100,physical_state_known=True,
                         stopped_confirmed=True,safe_to_retry_motion=True,
                         safe_to_skip=True,optional_item=True)

    def test_count(self):
        self.assertEqual(len(self.policy['policies']),61)

    def test_cv_limit(self):
        for n in (1,2):
            d=self.m.handle_exception('CV-02',self.c)
            self.assertEqual((d.action,d.retry_count),(Action.RETRY,n))
        self.assertEqual(self.m.handle_exception('CV-02',self.c).action,Action.SKIP)

    def test_grip_limit(self):
        for _ in range(2): self.assertEqual(self.m.handle_exception('GR-01',self.c).action,Action.RETRY)
        self.assertEqual(self.m.handle_exception('GR-01',self.c).action,Action.SKIP)

    def test_unknown_state(self):
        d=self.m.handle_exception('GR-01',replace(self.c,physical_state_known=False))
        self.assertEqual(d.action,Action.BLOCK)
        self.assertTrue(d.lock_required)
        self.assertEqual(self.m.handle_exception('GR-01',self.c).action,Action.LOCK)

    def test_unsafe_motion(self):
        d=self.m.handle_exception('GR-02',replace(self.c,safe_to_retry_motion=False,safe_to_skip=False))
        self.assertEqual(d.action,Action.BLOCK)

    def test_loss(self):
        d=self.m.handle_exception('GR-06',replace(self.c,moving=True))
        self.assertEqual(d.action,Action.STOP)
        self.assertTrue(d.admin_required and d.stop_required and d.lock_required)

    def test_diagnosis(self):
        d=self.m.handle_exception('RB-06',self.c)
        self.assertEqual(d.action,Action.DIAGNOSE)
        self.assertTrue(d.stop_required and d.lock_required)
        self.assertEqual(self.m.handle_exception('RB-06',self.c).action,Action.LOCK)

    def test_empty(self):
        c=replace(self.c,stage='check_in_scan',empty_stage_confirmed=True)
        self.assertEqual(self.m.handle_exception('CV-01',c).action,Action.SKIP)
        self.assertEqual(self.m.handle_exception('CV-01',replace(c,stage='check_out')).action,Action.BLOCK)

    def test_transform_failure(self):
        for _ in range(2): self.assertEqual(self.m.handle_exception('CV-07',self.c).action,Action.RETRY)
        self.assertTrue(self.m.handle_exception('CV-07',self.c).lock_required)

    def test_db(self):
        for _ in range(3): self.assertEqual(self.m.handle_exception('SY-07',self.c).action,Action.RECORD_ONLY)
        self.assertTrue(self.m.handle_exception('SY-07',self.c).lock_required)

    def test_deadline(self):
        self.now=100
        self.assertNotEqual(self.m.handle_exception('GR-01',self.c).action,Action.RETRY)

    def test_stage_limit(self):
        for eid in ('CV-02','CV-03','CV-04'):
            for _ in range(2): self.assertEqual(self.m.handle_exception(eid,self.c).action,Action.RETRY)
        self.assertNotEqual(self.m.handle_exception('CV-05',self.c).action,Action.RETRY)

    def test_push_budget(self):
        self.assertTrue(self.m.reserve_push(self.c,'separate'))
        self.assertFalse(self.m.reserve_push(replace(self.c,stage='other'),'separate'))
        self.assertTrue(self.m.reserve_push(self.c,'lay_down'))
        self.assertTrue(self.m.reserve_push(self.c,'lay_down'))
        self.assertFalse(self.m.reserve_push(self.c,'lay_down'))

    def test_unknown_code(self):
        self.assertTrue(self.m.handle_exception('CONFIG_INVALID',self.c).lock_required)

    def test_card_not_skipped(self):
        for _ in range(2): self.assertEqual(self.m.handle_exception('CD-05',self.c).action,Action.RETRY)
        self.assertEqual(self.m.handle_exception('CD-05',self.c).action,Action.BLOCK)

    def test_moving_camera_failure(self):
        self.assertEqual(self.m.handle_exception('SY-03',replace(self.c,moving=True)).action,Action.STOP)

if __name__=='__main__': unittest.main()
