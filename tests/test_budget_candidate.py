import numpy as np
from unittest.mock import patch
from integration.settings import load_config
from integration.solver import IntegratedSolver, StaticSolveBudgetExceeded

def timeout_after_seed(fun, x0, **kwargs):
    fun(x0)
    raise StaticSolveBudgetExceeded('injected timeout')

def test_timeout_uses_feasible_candidate_after_full_guards():
    cfg=load_config(); cfg['solver']['static_solve_budget']=None
    with patch('integration.solver.minimize', side_effect=timeout_after_seed):
        result=IntegratedSolver(cfg).solve([0.,0.,0.,0.],[2.,0.],[0.,0.],[],np.random.default_rng(1),static_obstacles=((3.,3.,.2),),static_escape=True)
    assert result.accepted and not result.solver_success and result.status==9
    assert result.fallback_reason=='budget_candidate'

def test_timeout_rejects_candidate_inside_hard_floor():
    cfg=load_config(); cfg['solver']['static_solve_budget']=None
    with patch('integration.solver.minimize', side_effect=timeout_after_seed):
        result=IntegratedSolver(cfg).solve([0.,0.,np.pi,0.],[-2.,0.],[0.,0.],[],np.random.default_rng(1),static_obstacles=((.515,0.,.2),),static_escape=True)
    assert not result.accepted
