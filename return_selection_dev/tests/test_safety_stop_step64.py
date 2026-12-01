"""가상 통신부로 잠금, 정지 요청 및 상태 확인 계약을 시험한다."""
import threading
import unittest
from types import SimpleNamespace as NS
from lockerbot_return_selection.safety_stop import SafetyStop, StopSettings, StopState, MotionBlocked
from lockerbot_return_selection.exception_manager import Decision, Action


class FakeClock:
    t = 0.0
    def now(self): return self.t
    def sleep(self, sec): self.t += sec


class FakeTransport:
    def __init__(self, *, ack=True, motion=0, state=1):
        self.ack, self.motion, self.state = ack, motion, state
        self.calls = []
    def call(self, key, fields, timeout):
        self.calls.append((key, fields, timeout))
        if key == 'move_stop':
            if isinstance(self.ack, Exception): raise self.ack
            return NS(success=self.ack)
        if key == 'check_motion':
            if isinstance(self.motion, Exception): raise self.motion
            value = self.motion.pop(0) if isinstance(self.motion, list) and len(self.motion)>1 else (self.motion[0] if isinstance(self.motion,list) else self.motion)
            return NS(success=True, status=value)
        return NS(success=True, robot_state=self.state)


class TestSafetyStop(unittest.TestCase):
    def make(self, transport=None, **kw):
        self.clock = FakeClock()
        self.tr = transport or FakeTransport()
        return SafetyStop(self.tr, StopSettings(1, confirmation_timeout_sec=.35, poll_interval_sec=.1), clock=self.clock.now, sleep=self.clock.sleep, **kw)
    def test_normal_submit(self):
        s=self.make(); self.assertEqual(s.submit_command(lambda: 42),42)
    def test_stop_and_confirm(self):
        s=self.make(); r=s.trip('GR-06'); self.assertTrue(r.stop_ack and r.stop_confirmed and s.blocked); self.assertEqual(r.idle_samples,2)
    def test_ack_not_confirmation(self):
        s=self.make(FakeTransport(motion=2,state=2)); r=s.trip('RB-06'); self.assertTrue(r.stop_ack); self.assertFalse(r.stop_confirmed); self.assertTrue(s.blocked)
    def test_ack_failure_idle_distinct(self):
        s=self.make(FakeTransport(ack=False)); r=s.trip('RB-05'); self.assertFalse(r.stop_ack); self.assertTrue(r.stop_confirmed); self.assertTrue(r.admin_required)
    def test_transport_failure(self):
        s=self.make(FakeTransport(ack=OSError('offline'),motion=OSError('offline'))); r=s.trip('SY-01'); self.assertIsNone(r.stop_ack); self.assertEqual(r.state,StopState.UNCONFIRMED); self.assertTrue(r.errors)
    def test_latch_after_confirmation(self):
        s=self.make(); s.trip('GR-06'); self.assertRaises(MotionBlocked,s.submit_command,lambda:None)
    def test_duplicate_stop(self):
        s=self.make(); s.trip('GR-06'); s.trip('RB-06'); self.assertEqual(sum(k=='move_stop' for k,_,_ in self.tr.calls),1)
    def test_lock_then_stop(self):
        s=self.make(); r=s.trip('SY-09',request_stop=False); self.assertEqual(r.state,StopState.LOCKED); self.assertFalse(self.tr.calls); self.assertTrue(s.trip('SY-06').stop_confirmed)
    def test_protective_stop_not_ready(self):
        s=self.make(FakeTransport(state=5)); self.assertFalse(s.trip('RB-08').stop_confirmed)
    def test_consecutive_samples(self):
        s=self.make(FakeTransport(motion=[0,2,0,0])); self.assertTrue(s.trip('RB-05').stop_confirmed); self.assertEqual(sum(k=='check_motion' for k,_,_ in self.tr.calls),4)
    def test_diagnose_read_only(self):
        s=self.make(FakeTransport(motion=2)); s.trip('RB-05'); self.tr.motion=0; self.assertTrue(s.diagnose_once().stop_confirmed); n=len(self.tr.calls); s.diagnose_once(); self.assertEqual(n,len(self.tr.calls)); self.assertEqual(sum(k=='move_stop' for k,_,_ in self.tr.calls),1)
    def test_admin_and_record(self):
        notices=[]; logs=[]; s=self.make(notify_admin=lambda r: notices.append(r) or True,record=logs.append); r=s.trip('GR-06'); self.assertTrue(r.admin_delivered); self.assertEqual(len(notices),1); self.assertTrue(logs)
    def test_callback_failure(self):
        def fail(r): raise OSError('no channel')
        s=self.make(notify_admin=fail,record=fail); r=s.trip('GR-06'); self.assertFalse(r.admin_delivered); self.assertTrue(s.blocked); self.assertEqual(len(r.errors),2)
    def test_decision_integration(self):
        s=self.make(); s.apply_decision(Decision('GR-06',Action.STOP,'stop',0,0,True,'이탈',True,True)); self.assertTrue(s.blocked)
    def test_retry_not_stop(self):
        s=self.make(); self.assertIsNone(s.apply_decision(Decision('CV-02',Action.RETRY,'read',1,2,False,'재인식'))); self.assertFalse(s.blocked)
    def test_concurrent_trip(self):
        entered=threading.Event(); release=threading.Event()
        class Transport(FakeTransport):
            def call(self,key,fields,timeout):
                if key=='move_stop': entered.set(); release.wait(1)
                return super().call(key,fields,timeout)
        s=self.make(Transport()); t=threading.Thread(target=s.trip,args=('GR-06',)); t.start()
        try:
            self.assertTrue(entered.wait(1)); self.assertRaises(MotionBlocked,s.submit_command,lambda:None); self.assertEqual(s.trip('RB-06').state,StopState.CHECKING)
        finally: release.set(); t.join(1)
        self.assertFalse(t.is_alive()); self.assertEqual(sum(k=='move_stop' for k,_,_ in self.tr.calls),1)
    def test_settings(self):
        for mode in (None, True, 8): self.assertRaises(ValueError,StopSettings,mode)
        self.assertRaises(ValueError,StopSettings,1,consecutive_idle_samples=1)

if __name__=='__main__': unittest.main()
