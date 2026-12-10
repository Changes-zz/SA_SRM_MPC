from unittest.mock import patch
from types import SimpleNamespace
from sa_srm_mpc_ros.core import State, Supervisor
from sa_srm_mpc_ros.worker import stage4_solve

def test_validated_timeout_candidate_keeps_controller_deadlines():
    state=State(1.,10.,0.,0.,0.,0.)
    sup=Supervisor(state_age=.2,solve_budget=.1,expiry_margin=0.)
    sup.observe_clock(1.,10.);sup.set_state(state)
    from dataclasses import replace
    req=replace(sup.request(1.,10.,(1.,0.)), speed_limit=.4, stamp_basis='lidar_scan',prediction_deadline=1.3)
    output={'accepted':True,'solver_success':False,'fallback_reason':'budget_candidate','controls':[[0.,0.]]*3,'states':[[0.,0.,0.,0.]]*4,'status':9,'message':'budget candidate; SLSQP did not converge','risk_cost':0.,'theta':[],'raw_violation':0.,'first_step_slack':0.,'iterations':0,'warm_started':True}
    engine=SimpleNamespace(config={'simulation':{'sampling_seed':1}},solve=lambda _:output)
    with patch('sa_srm_mpc_ros.worker._preload_stage4',return_value=engine):
        result=stage4_solve(req,'/tmp')
    assert result.success and result.accepted and result.fallback_reason=='budget_candidate'
    assert not sup.accept(result,1.21,10.21)
    escape_out={**output,'status':8,'fallback_reason':'escape_candidate','message':'escape candidate; line search'}
    engine2=SimpleNamespace(config={'simulation':{'sampling_seed':1}},solve=lambda _:escape_out)
    with patch('sa_srm_mpc_ros.worker._preload_stage4',return_value=engine2):
        esc=stage4_solve(req,'/tmp')
    assert esc.success and esc.accepted and esc.fallback_reason=='escape_candidate'
