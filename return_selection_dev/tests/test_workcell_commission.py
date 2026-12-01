"""실제 장비 없이 설정 차단·원본 재생·IK 실패 시 명령 금지를 검증한다."""
import copy
import json
from types import SimpleNamespace
import unittest
import threading
import uuid
from unittest.mock import patch

from _support import DEV_ROOT
import test_session_trial as baseline
from test_session_trial import Driver, fixture
from lockerbot_return_selection.controller_checks import ControllerChecks, shift_tool_z
from lockerbot_return_selection.recorded_drawer_runtime import RecordedDrawer, recording, program
from lockerbot_return_selection.workcell_setup import apply_inputs, input_issues, readiness
from lockerbot_return_selection.session_trial import atomic_json
from terminal_runtime.guard_controller import guard


class KinematicDriver(Driver):
    def __init__(self):
        super().__init__(fixture())
        self.q = [30.,0.,25.,0.,90.,0.]
        self.reads = []
        self.frame = 'tcp'
        self.bad_ik = False
        self.jumped = False

    def _call(self,key,fields,deadline):
        self.reads.append(key)
        if key=='get_current_posj': return SimpleNamespace(pos=self.q)
        if key=='get_current_pose': return SimpleNamespace(pos=self.actual)
        if key=='get_flange_pose': return SimpleNamespace(pos=shift_tool_z(self.actual,-250))
        if key=='get_solution_space': return SimpleNamespace(sol_space=0)
        if key=='fkin':
            q=fields['pos']; p=[q[0]*10,q[1]*10,q[2]*10,0.,180.,0.]
            return SimpleNamespace(conv_posx=shift_tool_z(p,-250) if self.frame=='flange' else p)
        if key=='ikin':
            if self.bad_ik: raise RuntimeError('IK 실패')
            p=shift_tool_z(fields['pos'],250) if self.frame=='flange' else fields['pos']
            return SimpleNamespace(conv_posj=[p[0]/10+(40 if self.jumped else 0),p[1]/10,p[2]/10,0.,90.,0.])
        raise AssertionError(key)


class ChecksTests(unittest.TestCase):
    def test_fk_frame_is_measured_for_both_sdk_conventions(self):
        for frame in ('tcp','flange'):
            d=KinematicDriver(); d.frame=frame
            checker=ControllerChecks(d)
            checker.snapshot()
            self.assertEqual(frame,checker.frame)
            self.assertEqual([],d.calls)

    def test_ik_failure_and_discontinuous_branch_block(self):
        for key in ('bad_ik','jumped'):
            d=KinematicDriver();setattr(d,key,True)
            with self.assertRaises((ValueError,RuntimeError)): ControllerChecks(d).commands(())
            self.assertEqual([],d.calls)

    def test_wrong_actual_tcp_offset_is_rejected(self):
        d=KinematicDriver();old=d._call
        d._call=lambda key,fields,deadline: SimpleNamespace(pos=[0,0,0,0,0,0]) if key=='get_flange_pose' else old(key,fields,deadline)
        with self.assertRaises(ValueError): ControllerChecks(d).snapshot()

    def test_intermediate_ik_is_checked(self):
        d=KinematicDriver(); c=ControllerChecks(d); q,p=c.snapshot()
        end=p[:];end[0]+=100
        c.line(p,end,q)
        self.assertEqual(5,d.reads.count('ikin'))
        self.assertEqual([],d.calls)

    def test_original_stroke_change_is_rejected(self):
        d=KinematicDriver();c=ControllerChecks(d)
        with self.assertRaises(ValueError): c.recording([dict(kind='MOVE_LINE_RELATIVE_BASE',delta_mm_zyz_deg=[160,0,0,0,0,0])])

    def test_limits_and_singularity(self):
        for q in ([0,0,151,0,90,0],[0,0,0,0,0,0],[0,0,0,0,180,0]):
            with self.assertRaises(ValueError): ControllerChecks.joints(q)

    def test_native_service_requests_accept_runtime_fields(self):
        from dsr_msgs2 import srv
        fields={'Fkin':dict(pos=[0.]*6,ref=0),'Ikin':dict(pos=[0.]*6,sol_space=0,ref=0),
                'GetSolutionSpace':dict(pos=[0.]*6),
                'MoveJoint':dict(pos=[0.]*6,vel=10.,acc=20.,time=0.,radius=0.,mode=0,blend_type=0,sync_type=1)}
        for name,values in fields.items():
            request=getattr(srv,name).Request()
            for key,value in values.items(): setattr(request,key,value)


class SetupTests(unittest.TestCase):
    def test_sdk_guard_is_fail_closed_and_idempotent(self):
        source='\n'.join('auto '+name+' = [] {\n    LPROBOT_POSE '+var+' = Drfl->'+call+'(values);\n};'
                         for name,var,call in (('fkin_cb','task_pos','fkin'),('ikin_cb','joint_pos','ikin')))
        result=guard(source)
        self.assertEqual(2,result.count('== nullptr'))
        self.assertEqual(result,guard(result))

    def test_unknown_vendor_source_stops_build(self):
        with self.assertRaises(ValueError):guard('vendor callbacks changed')
    def test_input_does_not_enable_hardware(self):
        c=fixture();c.update(finger_axis_tool_deg=0.,car_key_tcp_above_bottom_mm=6.)
        result=apply_inputs(c,{})
        self.assertFalse(result['execution_enabled'])
        self.assertFalse(result['profile_confirmed'])
        self.assertTrue(c['execution_enabled'])

    def test_injected_enable_or_missing_values_are_rejected(self):
        for value in ({'execution_enabled':True},{'clearance_mm':float('nan')},{}):
            with self.assertRaises(ValueError): apply_inputs({},value)

    def test_missing_inputs_are_reported_together(self):
        self.assertGreaterEqual(len(input_issues({})),6)

    def test_readiness_never_claims_live_connection(self):
        c=fixture();c.update(finger_axis_tool_deg=0.,car_key_tcp_above_bottom_mm=6.)
        c['points']['drawer_view']=c['points']['drawer']
        cv=SimpleNamespace(readiness=lambda:'fixture')
        report=readiness(c,{'stage':'setup'},cv)
        self.assertTrue(report['파일준비완료'])
        self.assertFalse(report['장비연결확인'])


class DrawerProgramTests(unittest.TestCase):
    def test_two_levels_keep_all_internal_original_steps(self):
        original=recording()
        for level in (1,2):
            c=fixture();c['drawer_level']=level
            opened=program(c,True);closed=program(c,False)
            expected_open=original[1:12] if level==1 else original[24:35]
            expected_close=original[12:24] if level==1 else original[35:47]
            self.assertEqual(expected_open,[s for s in opened if type(s['number']) is int][1:])
            self.assertEqual(expected_close,[s for s in closed if type(s['number']) is int])
            self.assertEqual(155, next(s for s in opened if s['kind']=='MOVE_LINE_RELATIVE_BASE')['delta_mm_zyz_deg'][0])
            self.assertEqual(-155, next(s for s in closed if s['kind']=='MOVE_LINE_RELATIVE_BASE')['delta_mm_zyz_deg'][0])


class DrawerExecutionTests(unittest.TestCase):
    trial = baseline.SessionTests.trial
    confirm = baseline.SessionTests.confirm
    sleep = baseline.SessionTests.sleep
    def setUp(self):
        baseline.SessionTests.setUp(self)
        self.config['mode']='cv'
        self.config['points']['drawer_view']=self.config['points'].pop('drawer')
        self.config['points'].pop('tray')
        self.config['joint_speed_deg_s']=10
        self.config['joint_acceleration_deg_s2']=20
        self.driver=Driver(self.config)
        self.driver.q=[0.,0.,0.,0.,90.,0.]
        self.driver.outputs={1:0,2:0}
        self.driver.clock=lambda:self.now
        self.driver._remaining=lambda end: max(.01,end-self.now)
        self.driver.controller_checks=SimpleNamespace(recording=lambda steps:{'fixture':True})
        base_call=self.driver._call
        def call(key,fields,deadline):
            if key=='get_current_posj':return SimpleNamespace(pos=self.driver.q)
            if key=='get_robot_state':return SimpleNamespace(robot_state=1)
            if key=='check_motion':return SimpleNamespace(status=0)
            if key=='get_ctrl_box_digital_output':return SimpleNamespace(value=self.driver.outputs[fields['index']])
            return base_call(key,fields,deadline)
        self.driver._call=call
        def action(key,fields,deadline):
            from dsr_msgs2 import srv
            native=getattr(srv,{'move_joint':'MoveJoint','move_line':'MoveLine',
                                'set_ctrl_box_digital_output':'SetCtrlBoxDigitalOutput'}[key]).Request()
            for name,value in fields.items():setattr(native,name,value)
            self.driver.calls.append((key,copy.deepcopy(fields)))
            if key=='move_joint': self.driver.q=fields['pos'][:]
            if key=='move_line':
                self.driver.actual=([a+b for a,b in zip(self.driver.actual,fields['pos'])] if fields['mode']==1 else fields['pos'][:])
            if key=='set_ctrl_box_digital_output':
                self.driver.outputs[fields['index']]=fields['value']
                if fields['value']:self.driver.holding=fields['index']==1
            return SimpleNamespace(success=True)
        self.driver._action=action

    def test_original_open_close_preserves_do_wait_and_stroke(self):
        trial=self.trial()
        runner=RecordedDrawer(trial)
        runner.execute(True);runner.execute(False)
        self.assertEqual('closed',trial.state['drawer_state'])
        self.assertEqual(8.,sum(self.sleeps))
        moves=[f for k,f in self.driver.calls if k=='move_line' and f['mode']==1]
        self.assertEqual([155.,-155.],[f['pos'][0] for f in moves])
        outputs=[(f['index'],f['value']) for k,f in self.driver.calls if k=='set_ctrl_box_digital_output']
        self.assertEqual([(1,1),(1,0),(2,1),(2,0)]*2,outputs)

    def test_failed_ik_preflight_sends_no_actuator_requests(self):
        def fail(steps):raise RuntimeError('IK 실패')
        self.driver.controller_checks.recording=fail
        with self.assertRaises(RuntimeError):RecordedDrawer(self.trial()).execute(True)
        self.assertEqual([],self.driver.calls)

    def test_unknown_drawer_cannot_be_replayed(self):
        trial=self.trial();trial.state['drawer_state']='unknown'
        with self.assertRaises(ValueError):RecordedDrawer(trial).execute(True)
        self.assertEqual([],self.driver.calls)


    def test_lost_on_response_only_clears_that_same_output(self):
        real_action=self.driver._action
        def lost(key,fields,deadline):
            if key=='set_ctrl_box_digital_output' and fields['value']==1:
                raise TimeoutError('ON 응답 유실')
            return real_action(key,fields,deadline)
        self.driver._action=lost
        trial=self.trial()
        with self.assertRaises(TimeoutError):RecordedDrawer(trial).execute(True)
        self.assertEqual('unknown',trial.state['drawer_state'])
        self.assertEqual(('set_ctrl_box_digital_output',{'index':1,'value':0},1.),self.driver.stops[-1])

    def test_handle_grip_failure_blocks_pull(self):
        self.driver._grip=lambda deadline:(False,False)
        trial=self.trial()
        with self.assertRaises(ValueError):RecordedDrawer(trial).execute(True)
        self.assertFalse(any(k=='move_line' and f['mode']==1 for k,f in self.driver.calls))


class KinematicDdsTests(unittest.TestCase):
    def test_production_clients_only_call_fake_read_services(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from dsr_msgs2 import srv
        from session_robot_test import robot
        context=Context()
        rclpy.init(context=context,signal_handler_options=SignalHandlerOptions.NO)
        node=Node('fake_kinematics_'+uuid.uuid4().hex[:8],context=context)
        executor=MultiThreadedExecutor(num_threads=2,context=context)
        executor.add_node(node)
        config=fixture();config['namespace']='/fixture_'+uuid.uuid4().hex[:8]
        requested=[]
        definitions=[('GetCurrentTcp','tcp/get_current_tcp'),('GetRobotState','system/get_robot_state'),
                     ('CheckMotion','motion/check_motion'),('GetCurrentPose','system/get_current_pose'),
                     ('GetCurrentToolFlangePosx','aux_control/get_current_tool_flange_posx'),
                     ('GetCurrentPosj','aux_control/get_current_posj'),('Fkin','motion/fkin'),
                     ('Ikin','motion/ikin'),('GetSolutionSpace','aux_control/get_solution_space')]
        def callback(name):
            def handle(req,res):
                requested.append(name);res.success=True
                if name=='GetCurrentTcp':res.info='grip'
                elif name=='GetRobotState':res.robot_state=1
                elif name=='CheckMotion':res.status=0
                elif name=='GetCurrentPose':res.pos=[300.,0.,250.,0.,180.,0.]
                elif name=='GetCurrentToolFlangePosx':res.pos=[300.,0.,500.,0.,180.,0.]
                elif name=='GetCurrentPosj':res.pos=[30.,0.,25.,0.,90.,0.]
                elif name=='Fkin':res.conv_posx=[req.pos[0]*10,req.pos[1]*10,req.pos[2]*10,0.,180.,0.]
                elif name=='Ikin':res.conv_posj=[req.pos[0]/10,req.pos[1]/10,req.pos[2]/10,0.,90.,0.]
                elif name=='GetSolutionSpace':res.sol_space=0
                return res
            return handle
        services=[node.create_service(getattr(srv,name),config['namespace']+'/'+path,callback(name))
                  for name,path in definitions]
        thread=threading.Thread(target=executor.spin)
        thread.start()
        try:
            with robot(config) as driver:
                driver.controller_checks.snapshot()
            self.assertIn('Ikin',requested)
            self.assertTrue(set(requested)<=set(name for name,_ in definitions))
        finally:
            executor.shutdown();thread.join()
            for service in services:node.destroy_service(service)
            node.destroy_node();context.shutdown()
