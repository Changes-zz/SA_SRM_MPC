from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, Mock
import numpy as np
import pytest
from sa_srm_mpc_ros.core import Request, State
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
from sa_srm_mpc_ros.worker import stage4_solve
from sa_srm_mpc_ros.node import SafeMPC

OUT=Path(__file__).resolve().parents[1]
@pytest.mark.parametrize('profile',['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu'])
def test_live_solve_through_trace(profile):
 engine=ShadowEngine(OUT/'configs'/profile/'integration_config.yaml')
 state=State(1.,10.,0.,0.,0.,0.)
 obs={'id':'a','frame':'world','stamp':1.,'valid_until':1.3,'valid':True,'acceleration_std':.4,'forecast_dt':.1,'mean':[3.,2.,0.,0.],'covariance':(np.eye(4)*.001).tolist()}
 req=Request(1,0,0,state,(2.,0.),(0.,0.),10.,speed_limit=.28,obstacles=(obs,),expected_acceleration_std=.4,stamp_basis='lidar_scan')
 with patch('sa_srm_mpc_ros.worker._preload_stage4',return_value=engine): result=stage4_solve(req,OUT)
 trace=Mock(); fake=SimpleNamespace(hud_publisher=None,supervisor=SimpleNamespace(reason='test',plan_end=lambda _:1.3),trace=trace)
 SafeMPC._emit_result_trace(fake,result,1.,10.1,True)
 frame=trace.emit.call_args.kwargs
 assert np.shape(frame['sigma'])==(1,20) and np.shape(frame['theta'])==(1,20)
 assert frame['decision_variables']==40 and frame['solver_accepted']
 assert frame['dynamic_slack_cost']>=0 and frame['static_slack_cost']>=0
