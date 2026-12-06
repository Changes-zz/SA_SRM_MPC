from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import Mock, patch
import json
import numpy as np
import pytest
from integration.solver import objective_scaling
P = Path(__file__).resolve().parents[1]

def test_scaling_equivalence_and_defaults():
 v={'objective':70000.,'gradient':np.array([70000.,20.])}
 assert objective_scaling(v,{},.0003)==(1.,.0003)
 assert objective_scaling(v,{'objective_scale_mode':'fixed'},.0003)==(1000.,3e-7)
 scale,tol=objective_scaling(v,{'objective_scale_mode':'auto'},.0003)
 assert scale==pytest.approx(np.linalg.norm(v['gradient'])/100.) and tol==pytest.approx(.0003/scale)
 for bad in ['bad']:
  with pytest.raises(ValueError):objective_scaling(v,{'objective_scale_mode':bad},.0003)


@pytest.mark.parametrize('status,accept_status8,elapsed,expected_calls', [
    (0, False, 0., 1),
    (8, True, 0., 1),
    (8, False, .071, 1),
    (8, False, .035, 2),
    (9, False, 0., 1),
])
def test_status8_retry_trigger_and_scale(status, accept_status8, elapsed, expected_calls):
    from integration import solver
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine

    engine = ShadowEngine(P / 'integration_config.yaml')
    options = engine.config['solver']
    options.pop('objective_scale_value', None)
    options['accept_status8'] = accept_status8
    clock = [0.]
    calls = []

    def minimize(fun, x0, *, jac, options, **kwargs):
        calls.append((x0.copy(), options['ftol'], fun(x0), jac(x0).copy()))
        clock[0] = elapsed
        current_status = status if len(calls) == 1 else 0
        return N(x=x0.copy(), fun=calls[-1][2], status=current_status,
                 success=current_status == 0, message='test', nit=1)

    with patch.object(solver, 'minimize', minimize), patch.object(solver, 'perf_counter', lambda: clock[0]):
        result = engine.solver.solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [], np.random.default_rng(1),
                                     static_escape=True)
    assert len(calls) == expected_calls
    assert result.message.startswith(solver.STATUS8_RETRY_MESSAGE) == (expected_calls == 2)
    if expected_calls == 2:
        first, retry = calls
        np.testing.assert_array_equal(first[0], retry[0])
        assert first[1] == retry[1]
        scale = max(1., min(1e6, max(abs(first[2]), np.linalg.norm(first[3])) / 100.))
        assert retry[2] == pytest.approx(first[2] / scale)
        np.testing.assert_allclose(retry[3], first[3] / scale)
        assert result.accepted and result.status == 0 and result.violation <= 1e-6
        assert result.components["objective"] == pytest.approx(first[2])


def test_status8_retry_budget_uses_guarded_incumbent():
    from integration import solver
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine

    engine = ShadowEngine(P / 'integration_config.yaml')
    clock = [0.]
    calls = []

    def minimize(fun, x0, **kwargs):
        calls.append(x0.copy())
        if len(calls) == 2:
            clock[0] = .077
        objective = fun(x0)
        clock[0] = .035
        return N(x=x0.copy(), fun=objective, status=8, success=False, message='test', nit=1)

    with patch.object(solver, 'minimize', minimize), patch.object(solver, 'perf_counter', lambda: clock[0]):
        result = engine.solver.solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [], np.random.default_rng(1),
                                     static_escape=True, online_budget=.0765)
    assert len(calls) == 2
    assert result.accepted and result.status == 9 and not result.solver_success
    assert result.fallback_reason == 'budget_candidate'
    assert result.message.startswith(solver.STATUS8_RETRY_MESSAGE)
    assert result.violation <= 1e-6



@pytest.mark.parametrize('mode,key', [('fixed', 'objective_scale_value'), ('auto', 'objective_scale_target'), ('status8_retry', 'objective_scale_value'), ('status8_retry', 'objective_scale_target')])
@pytest.mark.parametrize('bad', [0, -1, float('nan'), float('inf')])
def test_invalid_scale_values(mode, key, bad):
    with pytest.raises(ValueError):
        objective_scaling({'objective': 100., 'gradient': np.ones(2)},
                          {'objective_scale_mode': mode, key: bad}, 1e-4, retry=True)
