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


def test_infeasible_seed_does_not_block_more_expensive_feasible_timeout_candidate():
    # Simulate the optimizer repairing an infeasible, deceptively cheap seed.
    # Only the seed's objective/geometry are altered; the captured candidate
    # and all independent physical/continuous guards use the real evaluation.
    from integration.evaluation import CycleProblem
    original = CycleProblem.evaluate
    optimizing = False
    def evaluate(problem, x):
        value = dict(original(problem, x))
        if not optimizing:
            value['objective'] = -1e9
            value['constraint'] = np.full_like(value['constraint'], -.01)
        return value
    def timeout(fun, x0, **kwargs):
        nonlocal optimizing
        optimizing = True
        fun(x0)
        raise StaticSolveBudgetExceeded('after feasible repair')
    cfg = load_config(); cfg['solver']['static_solve_budget'] = None
    with patch.object(CycleProblem, 'evaluate', evaluate), patch('integration.solver.minimize', side_effect=timeout):
        result = IntegratedSolver(cfg).solve([0.,0.,0.,0.], [2.,0.], [0.,0.], [],
            np.random.default_rng(1), static_obstacles=((3.,3.,.2),), static_escape=True)
    assert result.accepted and result.fallback_reason == 'budget_candidate'
    assert result.raw_violation <= cfg['solver']['constraint_tolerance']


def test_feasible_seed_still_blocks_more_expensive_timeout_candidate():
    from integration.evaluation import CycleProblem
    original = CycleProblem.evaluate
    optimizing = False
    def evaluate(problem, x):
        value = dict(original(problem, x))
        if not optimizing: value['objective'] = -1e9
        return value
    def timeout(fun, x0, **kwargs):
        nonlocal optimizing
        optimizing = True
        fun(x0)
        raise StaticSolveBudgetExceeded('worse than feasible seed')
    cfg = load_config(); cfg['solver']['static_solve_budget'] = None
    with patch.object(CycleProblem, 'evaluate', evaluate), patch('integration.solver.minimize', side_effect=timeout):
        result = IntegratedSolver(cfg).solve([0.,0.,0.,0.], [2.,0.], [0.,0.], [],
            np.random.default_rng(1), static_obstacles=((3.,3.,.2),), static_escape=True)
    assert not result.accepted and result.fallback_reason == 'static_solve_budget'


def test_success_with_excess_residual_is_refined_without_relaxing_guard():
    from types import SimpleNamespace
    calls = []
    initial = None
    def optimize(fun, x0, **kwargs):
        nonlocal initial
        calls.append(kwargs['options'])
        if initial is None:
            initial = x0.copy()
            x = x0.copy(); x[-1] = -.0002
        else:
            x = initial.copy()
        return SimpleNamespace(x=x,fun=fun(x),success=True,status=0,message='fixture',nit=1)
    cfg=load_config();cfg['solver']['static_solve_budget']=None
    with patch('integration.solver.minimize',side_effect=optimize):
        result=IntegratedSolver(cfg).solve([0.,0.,0.,0.],[2.,0.],[0.,0.],[],np.random.default_rng(1),
            static_obstacles=((3.,3.,.2),),static_escape=True)
    assert len(calls)==2 and calls[1]['ftol'] < calls[0]['ftol']
    assert result.accepted and result.raw_violation <= cfg['solver']['constraint_tolerance']
