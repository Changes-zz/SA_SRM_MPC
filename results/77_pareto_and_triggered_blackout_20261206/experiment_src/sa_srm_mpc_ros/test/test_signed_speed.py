import math

import numpy as np
import pytest

from settings import Config
from mpc.analytic_solver import AnalyticMPCSolver
from mpc.constraints import constraint_violation, velocity_constraint
from sa_srm_mpc_ros.core import Result, State, StateAdapter, Supervisor


@pytest.mark.parametrize('v0', [-.0001, -.01, -.05, -.099, -.1])
def test_signed_initial_state_future_speed_and_acceleration_remain_bounded(v0):
    cfg=Config.load()
    state=np.array([0.,0.,.5,v0])
    result=AnalyticMPCSolver(cfg).solve(state, (1.,0.), (0.,0.), allow_negative_initial=True)
    assert result.accepted and result.solver_success
    assert result.predicted_states[0,3] == v0
    assert np.min(result.predicted_states[1:,3]) >= -cfg.solver['constraint_tolerance']
    assert np.max(result.predicted_states[1:,3]) <= cfg.limits['speed'][1]+1e-8
    assert np.max(np.abs(result.controls[:,0])) <= 1.+1e-10
    assert result.constraint_violation <= cfg.solver['constraint_tolerance']
    assert constraint_violation(result.predicted_states,result.controls,cfg) >= abs(v0)-1e-12
    assert velocity_constraint(state,cfg).A.shape == (cfg.model['horizon'],2*cfg.model['horizon'])


def test_negative_initial_is_opt_in_and_infeasible_initial_rejected():
    solver=AnalyticMPCSolver(Config.load())
    with pytest.raises(ValueError,match='initial speed outside'):
        solver.solve([0,0,0,-.01],[1,0],[0,0])
    with pytest.raises(ValueError,match='cannot reach'):
        solver.solve([0,0,0,-.1001],[1,0],[0,0],allow_negative_initial=True)


@pytest.mark.parametrize('yaw,vx,vy,expected', [
    (0., -.02, .3, -.02), (math.pi/2, .4, -.03, -.03),
    (math.pi, .025, 0., -.025), (-math.pi/2, .0, .04, -.04),
])
def test_world_velocity_projects_with_signed_value_and_original_stamp(yaw,vx,vy,expected):
    a=StateAdapter()
    state=a.update(1.,10.,'world','base_link',2.,3.,0.,0.,math.sin(yaw/2),math.cos(yaw/2),vx,vy)
    assert state.stamp==1. and state.received==10. and state.v==pytest.approx(expected)


def test_world_velocity_invalid_and_reordered_inputs_fail():
    a=StateAdapter()
    with pytest.raises(ValueError,match='world velocity'):
        a.update(1.,10.,'world','base_link',0.,0.,0.,0.,0.,1.,float('nan'),0.)
    a.update(1.,10.,'world','base_link',0.,0.,0.,0.,0.,1.,0.,0.)
    with pytest.raises(ValueError,match='time interval'):
        a.update(1.,10.01,'world','base_link',0.,0.,0.,0.,0.,1.,0.,0.)


def test_infeasible_negative_state_stops_active_plan_without_destroying_measurement():
    sup=Supervisor(expiry_margin=0.,command_step=.05)
    assert sup.observe_clock(1.,10.)
    sup.set_state(State(1.,10.,0.,0.,0.,.2))
    req=sup.request(1.,10.,(1.,0.))
    assert sup.accept(Result(req,True,True,.1,.2,.01),1.,10.01)
    assert sup.tick(1.01,10.02)[0]>0
    sup.set_state(State(1.02,10.02,0.,0.,0.,-.1001))
    assert sup.watchdog(1.02,10.03)
    assert sup.reason=='negative speed infeasible in one step'
    assert sup.state.v==pytest.approx(-.1001)
    assert sup.request(1.02,10.03,(1.,0.)) is None
    assert sup.tick(1.03,10.04)==(0.,0.)
    sup.set_state(State(1.04,10.04,0.,0.,0.,-.05))
    assert sup.request(1.04,10.05,(1.,0.)).state.v==pytest.approx(-.05)


def test_result_for_prior_state_cannot_rearm_infeasible_current_state():
    sup=Supervisor(expiry_margin=0.)
    sup.observe_clock(1.,10.)
    sup.set_state(State(1.,10.,0.,0.,0.,.1))
    req=sup.request(1.,10.,(1.,0.))
    sup.set_state(State(1.02,10.02,0.,0.,0.,-.101))
    assert not sup.accept(Result(req,True,True,.1,1.,.01),1.02,10.03)
    assert 'negative_speed_infeasible' in sup.reason
    assert sup.plan is None


def test_negative_measurement_remains_signed_while_command_accumulator_is_nonnegative():
    sup = Supervisor(expiry_margin=0., command_step=.05)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., -.04))
    request = sup.request(1., 10., (1., 0.))
    assert request.state.v == -.04
    assert sup.accept(Result(request, True, True, .5, .2, .01), 1., 10.01)
    assert sup.tick(1.02, 10.02)[0] == pytest.approx(.025)
