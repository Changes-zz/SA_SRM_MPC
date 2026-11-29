"""Prediction freshness budgets preserve the supervisor's 100 ms lease gate."""
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch
import pytest
from sa_srm_mpc_ros.core import prediction_solve_budget, Request, State
from sa_srm_mpc_ros.worker import stage4_solve


@pytest.mark.parametrize('age', [.055, .075, .115, .135, .16])
def test_budget_finishes_before_mandatory_lease_deadline(age):
    now=10.;deadline=now+.3-age
    budget=prediction_solve_budget(.15,deadline,now)
    assert budget is not None and budget <= .085
    assert now+budget+.02+.1 <= deadline+1e-12


def test_exhausted_prediction_waits_instead_of_lowering_acceptance_gate():
    assert prediction_solve_budget(.15,10.12,10.) is None
    assert prediction_solve_budget(.015,10.3,10.) == .015
    with pytest.raises(ValueError): prediction_solve_budget(.15,float('nan'),10.)


def test_worker_deducts_queue_time_only_from_lidar_solve_budget():
    state=State(1.,10.,0.,0.,0.,0.)
    request=Request(1,0,0,state,(1.,0.),(0.,0.),10.,solve_budget=.08,stamp_basis='lidar_scan')
    received=[]
    output=dict(accepted=True,solver_success=True,fallback_reason='',controls=[[0.,0.]]*3,
                states=[[0.,0.,0.,0.]]*4,status=0,message='',risk_cost=0.,theta=[],
                raw_violation=0.,first_step_slack=0.,iterations=0,warm_started=False)
    def solve(value):received.append(value['solve_budget']);return output
    engine=SimpleNamespace(config={'simulation':{'sampling_seed':1}},solve=solve)
    with patch('sa_srm_mpc_ros.worker._preload_stage4',return_value=engine), \
            patch('sa_srm_mpc_ros.worker.time.monotonic',side_effect=[10.02,10.03,10.04]):
        stage4_solve(request,'/tmp')
    assert received[-1] == pytest.approx(.05)
    with patch('sa_srm_mpc_ros.worker._preload_stage4',return_value=engine), \
            patch('sa_srm_mpc_ros.worker.time.monotonic',side_effect=[10.02,10.04]):
        stage4_solve(replace(request,stamp_basis='gazebo_world_update'),'/tmp')
    assert received[-1] == .08
