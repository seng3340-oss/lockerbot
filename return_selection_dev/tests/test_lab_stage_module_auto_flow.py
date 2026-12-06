"""초기 합성 RGB-D→자동 후보→인계→수납 콜백 연결. 실제 장비/모델/DB는 없다."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(Path(__file__).resolve().parent)]
from lab_model_layout import cabinet_positions,REFERENCE_UPPER_GRIP
from lab_stage_observation.types import Policy,Stop
from lab_stage_observation.demo import make_demo
from lab_stage_observation.factory import active_session_factory
from lab_stage_observation.handoff import ActiveObservationProvider
from lab_tray_flow import store_tray
from test_lab_stage_handoff import SyntheticBackend


class AutomaticModuleFlowTests(unittest.TestCase):
    def test_auto_views_reach_original_storage_without_manual_angles_or_extra_capture(self):
        policy=Policy(retain_overview_history=True)
        teaching=cabinet_positions(REFERENCE_UPPER_GRIP)
        base,_,replay,_=make_demo(teaching,policy)
        teaching={**teaching,'tray_scan':{'tcp':replay.views['baseline'][0].flange_pose,'joints':[0.]*6}}
        config={'runtime':{'validation_mode':'native'},'candidate_generation':{'mode':'from_baseline_rgbd'},
                'policy':{'retain_overview_history':True},'candidates':[],
                'adaptive':{'max_aim_shift_mm':None,'max_rotation_deg':None}}
        backends=[];sessions=[]
        prepare=Mock(side_effect=lambda candidate,current,ctx:replace(candidate,target_joints=(1.,)*6))
        def backend_factory(context,p):
            backend=SyntheticBackend(context['teaching'],p,base);backends.append(backend);return backend
        factory=active_session_factory(config,backend_factory=backend_factory,intrinsics=base.intrinsics,
                    flange_tcp=np.eye(4),calibration_source='synthetic identity',prepare_candidate=prepare)
        def create(context):
            session=factory(context)
            prepare.assert_not_called()  # 첫 촬영 이전 후보 전체 IK/이동이 없어야 한다.
            sessions.append(session);return session
        provider=ActiveObservationProvider(create,allow_offline_handoff=True)
        executor=Mock();executor.in_hand=False;executor.last_failures=()
        normal=Mock()
        def store(observation,record):
            normal(observation)
            for item in observation.scan_detections:
                record(item.label,'BELONGING','synthetic drawer slot')
        with redirect_stdout(io.StringIO()):
            result=store_tray(Mock(),Mock(),np.eye(4),teaching,Mock(),executor,store,lambda *a:10.,-10.,
                              observation_provider=provider)
        self.assertTrue(result.complete)
        self.assertEqual(result.stored,('candy_can',))
        self.assertEqual(provider.last_result.status,Stop.FULFILLED)
        self.assertGreaterEqual(backends[0].capture_calls,3)
        self.assertEqual(backends[0].capture_calls,provider.last_result.visits)
        self.assertEqual(prepare.call_count,provider.last_result.visits-1)
        self.assertEqual(len(sessions[0].candidates),8)
        metadata=sessions[0].candidate_provider.last_metadata
        self.assertFalse(metadata['physical_path_validated'])
        self.assertGreater(metadata['measured_standoff_mm'],0.)
        normal.assert_called_once()
        executor.motion.taught.assert_not_called()


if __name__=='__main__':unittest.main()
