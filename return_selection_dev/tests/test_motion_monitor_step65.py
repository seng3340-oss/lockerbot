"""실제 ROS/Modbus 장비 없이 기존 6-2~4와 연결하여 감시·정지를 시험한다."""
from pathlib import Path
from types import SimpleNamespace as NS
from dataclasses import replace
import unittest
import yaml

from lockerbot_return_selection.motion_monitor import MotionMonitor, load_motion_policy
from lockerbot_return_selection.safety_monitor import RG2Sample
from lockerbot_return_selection.exception_manager import ExceptionManager, Context, load_policy
from lockerbot_return_selection.safety_stop import SafetyStop, StopSettings, MotionBlocked

ROOT = Path(__file__).resolve().parents[1]

class Clock:
    def __init__(self): self.t = 1.
    def now(self): return self.t
    def sleep(self, seconds): self.t += seconds

class Transport:
    def __init__(self, clock):
        self.clock = clock
        self.state, self.motion, self.force = 2, 2, [0.]*6
        self.fail, self.delay, self.calls = None, None, []
    def call(self, key, fields, timeout):
        self.calls.append((key, fields, timeout))
        if key == self.delay: self.clock.sleep(timeout + 1)
        if key == self.fail: raise IOError('가상 연결 실패')
        if key == 'move_stop':
            self.state, self.motion = 1, 0
            return NS(success=True)
        if key == 'get_robot_state': return NS(success=True, robot_state=self.state)
        if key == 'check_motion': return NS(success=True, status=self.motion)
        if key == 'get_tool_force': return NS(success=True, tool_force=self.force)
        raise ValueError(key)

class TestMonitor(unittest.TestCase):
    def setUp(self):
        self.clock = Clock(); self.tr = Transport(self.clock)
        self.logs, self.notices = [], []
        self.manager = ExceptionManager(load_policy(ROOT/'config/exception_policy.yaml'), clock=self.clock.now)
        self.stop = SafetyStop(self.tr, StopSettings(1), clock=self.clock.now, sleep=self.clock.sleep,
                               notify_admin=lambda r: self.notices.append(r) or True)
        self.policy = load_motion_policy(ROOT/'config/motion_monitor_test.yaml')
        with open(ROOT/'config/safety_policy.yaml', encoding='utf-8') as f: self.grip_policy = yaml.safe_load(f)
        self.width, self.grip, self.busy, self.safe, self.age = 40, True, False, True, 0
        self.monitor = MotionMonitor(self.tr,self.policy,self.grip_policy,self.manager,self.stop,
                                     read_grip=self.read_grip, record=self.logs.append,clock=self.clock.now)
        self.ctx = Context('task','item','transport',deadline=20.)
    def read_grip(self, timeout):
        return RG2Sample(self.width,self.busy,self.grip,0,self.clock.now()-self.age),self.safe
    def poll(self, profile='normal_motion', **kw): return self.monitor.poll(self.ctx,profile,**kw)
    def stop_check(self, result, eid):
        self.assertFalse(result.ok); self.assertEqual(result.exception_id,eid)
        self.assertTrue(self.stop.blocked); self.assertTrue(result.stop_result.stop_confirmed)
        self.assertEqual(sum(k=='move_stop' for k,_,_ in self.tr.calls),1)
        self.assertRaises(MotionBlocked,self.stop.submit_command,lambda: None)
    def test_normal(self):
        self.tr.force=[3,4,0,0,0,1]; r=self.poll(); self.assertTrue(r.ok); self.assertEqual(r.observation.force_norm_n,5); self.assertEqual(r.observation.torque_norm_nm,1); self.assertFalse(self.stop.blocked)
    def test_idle_not_completion(self):
        self.tr.state,self.tr.motion=1,0; self.assertTrue(self.poll().ok); self.assertNotIn('move_stop',[k for k,_,_ in self.tr.calls])
    def test_force_boundary(self):
        self.tr.force=[6,8,0,0,0,0]; r=self.poll(); self.stop_check(r,'RB-06'); self.assertEqual(r.decision.retry_count,1); self.assertTrue(self.logs); self.assertTrue(self.notices)
    def test_torque_boundary(self):
        self.tr.force=[0,0,0,0,0,2]; self.stop_check(self.poll(),'RB-07')
    def test_push_profile(self):
        self.tr.force=[15,0,0,0,0,0]; self.assertTrue(self.poll('object_push').ok); self.tr.force[0]=20; self.stop_check(self.poll('object_push'),'OR-05')
    def test_card_resistance(self):
        self.tr.force[0]=11; self.stop_check(self.poll('card_handover'),'CD-07')
    def test_drawer_open(self):
        self.tr.force[0]=21; self.stop_check(self.poll('drawer_open'),'DR-02')
    def test_drawer_close(self):
        self.tr.force[0]=21; self.stop_check(self.poll('drawer_close'),'DR-03')
    def test_normal_grip(self): self.assertTrue(self.poll('object_transport',object_class='candy_can',holding=True).ok)
    def test_lost_grip(self):
        self.grip=False; self.stop_check(self.poll('object_transport',object_class='candy_can',holding=True),'GR-06')
    def test_slip(self):
        self.width=35; self.stop_check(self.poll('object_transport',object_class='candy_can',holding=True),'GR-06')
    def test_card_lost(self):
        self.width,self.grip=0,False; self.stop_check(self.poll('card_handover',object_class='card',holding=True),'CD-08')
    def test_stale_grip(self):
        self.age=2; self.stop_check(self.poll(object_class='candy_can',holding=True),'GR-10')
    def test_unknown_safety(self):
        self.safe=False; self.stop_check(self.poll(object_class='candy_can',holding=True),'GR-10')
    def test_missing_rg2(self):
        self.monitor.read_grip=None; self.stop_check(self.poll(object_class='candy_can',holding=True),'SY-02')
    def test_bad_force(self):
        self.tr.force=[float('nan')]*6; self.stop_check(self.poll(),'SY-01')
    def test_robot_comm_failure(self):
        self.tr.fail='get_tool_force'; self.stop_check(self.poll(),'SY-01')
    def test_protective_stop(self):
        self.tr.state=5; self.stop_check(self.poll(),'RB-08')
    def test_emergency_stop(self):
        self.tr.state=6; self.stop_check(self.poll(),'RB-09')
    def test_deadline(self):
        self.ctx=replace(self.ctx,deadline=self.clock.now()); self.stop_check(self.poll(),'RB-05')
    def test_slow_response(self):
        self.tr.delay='get_tool_force'; self.stop_check(self.poll(),'SY-01')
    def test_unknown_profile(self): self.stop_check(self.poll('unknown'),'SY-09')
    def test_existing_latch(self):
        self.stop.trip('GR-06'); count=len(self.tr.calls); self.assertFalse(self.poll().ok); self.assertEqual(len(self.tr.calls),count)
    def test_manager_failure(self):
        def fail(*args): raise RuntimeError('정책 오류')
        self.manager.handle_exception=fail; self.tr.force[0]=11; self.stop_check(self.poll(),'RB-06')
    def test_no_real_mode(self):
        self.policy['real_robot_enabled']=True
        with self.assertRaises(ValueError): MotionMonitor(self.tr,self.policy,self.grip_policy,self.manager,self.stop)

if __name__=='__main__': unittest.main()
