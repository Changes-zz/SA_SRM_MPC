"""Immutable Euler-step escape and guarded near-goal initialisation."""
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from integration.settings import load_config
from integration.solver import (IntegratedSolver, StaticSolveBudgetExceeded,
                                dynamic_escape_floors, terminal_alignment_seed)
from mpc.constraints import constraint_violation
from mpc.robot_dynamics import rollout


@pytest.mark.parametrize('gap', [.0201, .1, .141, .159, .218, .2229])
def test_escape_covers_entire_nominal_intrusion_and_recovers_full_reserve(gap):
    floors, escaping = dynamic_escape_floors([gap], [.223], .02, 20)
    assert escaping[0] and floors[0, 0] <= gap
    assert np.all(floors >= .02) and np.all(np.diff(floors[0]) >= 0)
    assert floors[0, -1] > .1
    complete, _ = dynamic_escape_floors([gap], [.223], .02, 40)
    assert complete[0, -1] == pytest.approx(.223)


def test_escape_never_relaxes_below_hard_floor_or_unaffected_obstacle():
    floors, escaping = dynamic_escape_floors([.019, .223, .3, .18], [.223]*4, .02, 20)
    np.testing.assert_array_equal(escaping, [False, False, False, True])
    np.testing.assert_allclose(floors[:3], .223)
    assert floors[3, 0] == .1


def test_escape_preserves_existing_physical_reserve_up_to_configured_d_min():
    floors, _ = dynamic_escape_floors([.04, .18], [.26, .26], .02, 20, d_min=.1)
    np.testing.assert_allclose(floors[:, 0], [.04, .1])
    assert np.all(floors[:, -1] > floors[:, 0])


def test_escape_allows_initial_closing_travel_before_accelerating_laterally():
    floors, _ = dynamic_escape_floors([.065, .104], [.265, .259], .02, 20,
                                      closing_speeds=[.15, .011])
    assert floors[0, 0] == .02
    assert floors[1, 0] == pytest.approx(.0985)


def test_recorded_escape_does_not_require_unreachable_two_second_nominal_reserve():
    # Perception-only input from pilot_deadline_budget plan 370. Even allowing
    # arbitrary headings, full nominal clearance at k=20 is unreachable.
    cfg=load_config();cfg['base'].limits['speed'][1]=.28;n=20
    state=np.array([.378371,3.435141,6.567679,.244988])
    first=np.array([-.303202,3.292007,.243733,-.017660]);radius=.354400
    means=np.tile(first,(n,1));means[:,:2] += np.arange(n)[:,None]*.1*first[2:]
    nominal=.1+.3*(.28+np.linalg.norm(first[2:]))
    reach=.1*(state[3]+.28*(n-1))
    upper_bound=np.linalg.norm(state[:2]-means[-1,:2])+reach-.3-radius
    assert upper_bound < nominal
    pred=dict(mean_states=means,cov_states=np.tile(np.eye(4)[None]*.001,(n,1,1)))
    with patch('integration.solver.minimize',side_effect=StaticSolveBudgetExceeded('before callback')):
        result=IntegratedSolver(cfg).solve(state,[0.,4.],[0.,0.],[pred],np.random.default_rng(1),
            static_escape=True,obstacle_radii=[radius])
    assert result.accepted and result.violation <= cfg['solver']['constraint_tolerance']
    assert result.controls[0,0] > 0.


def test_previously_impossible_immutable_step_can_use_guarded_escape_candidate():
    cfg = load_config();cfg['base'].limits['speed'][1] = .28
    n = cfg['model']['horizon'];means = np.tile([.68, 0., -.13, 0.], (n, 1))
    means[:, 0] -= np.arange(n)*.013
    pred = dict(mean_states=means, cov_states=np.tile(np.eye(4)[None]*.0001, (n, 1, 1)))
    with patch('integration.solver.minimize', side_effect=StaticSolveBudgetExceeded('before callback')):
        result = IntegratedSolver(cfg).solve([0., 0., np.pi, 0.], [-2., 0.], [0., 0.], [pred],
            np.random.default_rng(1), static_escape=True)
    assert result.accepted and result.fallback_reason == 'budget_candidate'
    assert result.violation <= cfg['solver']['constraint_tolerance']
    gaps = np.linalg.norm(result.states[1:, :2]-means[:, :2], axis=1)-.5
    assert gaps[0] == pytest.approx(.18)
    floors, _ = dynamic_escape_floors([.18], [.223], .02, n)
    assert np.min(gaps) >= .02 and np.all(gaps >= floors[0]-1e-10)


def test_alignment_seed_brakes_before_rotating_then_approaches_at_low_speed():
    cfg = load_config();base=cfg['base'];base.limits['speed'][1]=.28
    state=np.array([0., 0., np.pi/2, .2]);goal=np.array([.2, 0.])
    u=terminal_alignment_seed(state,goal,base);path=rollout(state,u,.1)
    assert u[0, 0] == -1. and u[0, 1] == 0.
    turning=np.flatnonzero(np.abs(u[:,1]) > 1e-8)
    assert len(turning) and np.all(np.abs(path[turning,3]) < 1e-8)
    assert np.max(path[turning[-1]+1:,3]) <= .15+1e-12
    assert constraint_violation(path,u,base) < 1e-10


def test_near_goal_stopped_warm_plan_is_replaced_and_reaches_in_closed_loop():
    cfg=load_config();cfg['base'].limits['speed'][1]=.28
    solver=IntegratedSolver(cfg);n=cfg['model']['horizon']
    solver.seed_solver._last_controls=np.zeros((n,2))
    state=np.array([0.,0.,np.pi/2,0.]);goal=np.array([.105,0.]);previous=[0.,0.]
    used=False
    for _ in range(40):
        result=solver.solve(state,goal,previous,[],np.random.default_rng(2),static_escape=True)
        assert result.accepted
        used |= result.components['terminal_seed_used']
        state=result.states[1];previous=result.controls[0]
        if np.linalg.norm(state[:2]-goal) <= .1 and abs(state[3]) <= .05: break
    assert used and np.linalg.norm(state[:2]-goal) <= .1 and abs(state[3]) <= .05


def test_near_goal_moving_arc_seed_loses_to_feasible_brake_alignment_seed():
    cfg=load_config();cfg['base'].limits['speed'][1]=.28
    solver=IntegratedSolver(cfg);n=cfg['model']['horizon']
    solver.seed_solver._last_controls=np.tile([0.,1.5],(n,1))
    def use_seed(fun,x0,**kwargs):
        return SimpleNamespace(x=x0.copy(),fun=fun(x0),success=True,status=0,message='fixture',nit=0)
    with patch('integration.solver.minimize',side_effect=use_seed):
        result=solver.solve([-.05,0.,0.,.28],[0.,0.],[0.,1.5],[],np.random.default_rng(3),static_escape=True)
    assert result.accepted and result.components['terminal_seed_used']
    assert result.controls[0,0] == -1.


def test_full_static_guard_can_reject_terminal_seed_even_for_stalled_warm_plan():
    cfg=load_config();cfg['base'].limits['speed'][1]=.28
    solver=IntegratedSolver(cfg);n=cfg['model']['horizon']
    solver.seed_solver._last_controls=np.zeros((n,2))
    result=solver.solve([0.,0.,np.pi/2,0.],[.105,0.],[0.,0.],[],np.random.default_rng(2),
                        static_obstacles=[[.59,0.,.2]],static_escape=True)
    assert not result.components['terminal_seed_used']
