import json, os, subprocess, sys
from pathlib import Path
from unittest.mock import patch
import numpy as np
import pytest
from scipy.optimize import minimize as real_minimize

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
sys.path[:0] = [str(OUT/'experiment_src'), str(ROOT)]
from integration.settings import load_config
from integration.solver import IntegratedSolver, StaticSolveBudgetExceeded

def case(enabled=True, budget=None):
    c = load_config(OUT/'configs/T2.0_u010/integration_config.yaml')
    c['base'].limits['speed'][1] = .28
    c['solver']['dual_homotopy_seed'] = enabled
    m = np.tile([1.5, -.3, 0., .2], (20,1))
    m[:,:2] += np.arange(1,21)[:,None]*.1*m[:,2:]
    pred = {'mean_states':m, 'cov_states':np.tile(np.eye(4)[None]*.0001,(20,1,1))}
    return IntegratedSolver(c).solve([0,0,0,0],[3,0],[0,0],[pred],np.random.default_rng(5),
                                     online_budget=budget,static_escape=True)

def test_disabled_matches_frozen_experiment():
    script = '''import json,numpy as np\nfrom integration.settings import load_config\nfrom integration.solver import IntegratedSolver\nc=load_config(PATH); c["base"].limits["speed"][1]=.28\nm=np.tile([1.5,-.3,0.,.2],(20,1)); m[:,:2]+=np.arange(1,21)[:,None]*.1*m[:,2:]\np={"mean_states":m,"cov_states":np.tile(np.eye(4)[None]*.0001,(20,1,1))}\nr=IntegratedSolver(c).solve([0,0,0,0],[3,0],[0,0],[p],np.random.default_rng(5))\nprint(json.dumps([r.controls.tolist(),r.states.tolist(),r.slack.tolist(),r.accepted,r.status,r.components["objective"]]))'''.replace('PATH',repr(str(OUT/'configs/T2.0_u010/integration_config.yaml')))
    values=[]
    for src in (ROOT/'results/73_horizon_comparison_v2_20261206/experiment_src', ROOT/'results/73_horizon_comparison_v2_20261206/experiment_src', OUT/'experiment_src'):
        env=dict(os.environ, PYTHONPATH=os.pathsep.join((str(src),str(ROOT))), OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',NUMEXPR_NUM_THREADS='1',PYTHONHASHSEED='0',MALLOC_ARENA_MAX='1',PYTHONDONTWRITEBYTECODE='1')
        values.append(json.loads(subprocess.check_output([sys.executable,'-c',script],cwd='/tmp',env=env,text=True)))
    def difference(a,b):
        aa=np.concatenate([np.asarray(a[i],dtype=float).ravel() for i in (0,1,2,5)])
        bb=np.concatenate([np.asarray(b[i],dtype=float).ravel() for i in (0,1,2,5)])
        assert a[3:5] == b[3:5]
        return float(np.max(np.abs(aa-bb)))
    # 20 pinned-thread frozen-binary comparisons measured a 1.67e-11 maximum; see numerical_reproducibility_repeated.json.
    noise=difference(values[0],values[1]); delta=difference(values[0],values[2])
    (OUT/'numerical_reproducibility.json').write_text(json.dumps({'thread_settings':{k:'1' for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')},'same_binary_max_abs':noise,'disabled_vs_exp73_max_abs':delta,'tolerance':1e-10},indent=2)+'\n')
    assert noise <= 1e-10 and delta <= 1e-10

def test_disabled_delegates_and_seed_evaluation_is_exact():
    from integration import solver as mod
    from integration.evaluation import CycleProblem
    c=load_config(OUT/'configs/T2.0_u010/integration_config.yaml')
    samples=[]; calls=[]
    original=mod._FrozenIntegratedSolver.solve
    evaluate=CycleProblem.evaluate
    def track_eval(self,x):
        v=evaluate(self,x)
        if not samples[-1]: samples[-1].append((np.array(x,copy=True),float(v['objective']),np.array(v['gradient'],copy=True)))
        return v
    def spy(self,*args,**kw):
        calls.append(True)
        return original(self,*args,**kw)
    from types import SimpleNamespace
    def no_opt(fun,x0,**kwargs):
        return SimpleNamespace(x=x0.copy(),fun=fun(x0),success=True,status=0,message='fixture',nit=0)
    with patch.object(mod,'minimize',side_effect=no_opt), patch.object(CycleProblem,'evaluate',track_eval):
        samples.append([])
        with patch.object(mod._FrozenIntegratedSolver,'solve',spy):
            mod.IntegratedSolver(c).solve([0.,0.,0.,0.],[3.,0.],[0.,0.],[],np.random.default_rng(7))
        samples.append([])
        original(mod.IntegratedSolver(c),[0.,0.,0.,0.],[3.,0.],[0.,0.],[],np.random.default_rng(7))
    assert calls == [True]
    for a,b in zip(samples[0][0],samples[1][0]): np.testing.assert_array_equal(a,b)

def test_budget_guard_and_secondary_timeout_preserve_primary():
    with patch('integration.dual_homotopy_solver.perf_counter',return_value=0.):
        baseline = case(budget=.024)
    assert not baseline.homotopy['secondary_ran']
    calls=[]
    primary=[]
    def timeout_second(fun,x0,**kwargs):
        calls.append(1)
        if len(calls)==2: raise StaticSolveBudgetExceeded('injected secondary timeout')
        r = real_minimize(fun,x0,**kwargs); primary.append(r.x.copy()); return r
    with patch('integration.dual_homotopy_solver.perf_counter',return_value=0.), patch('integration.dual_homotopy_solver.minimize',side_effect=timeout_second):
        result=case()
    assert result.homotopy['secondary_ran'] and not result.homotopy['secondary_won']
    np.testing.assert_allclose(result.controls, primary[0][:40].reshape(20,2), atol=1e-12, rtol=0)
    assert result.accepted == baseline.accepted

def test_secondary_rejects_invalid_and_nonimproving_candidates():
    from types import SimpleNamespace
    for alter in ('same','invalid'):
        calls=[]
        def fake(fun,x0,**kwargs):
            calls.append(1)
            if len(calls)==1:
                primary=real_minimize(fun,x0,**kwargs); calls.append(primary); return primary
            primary=calls[1]
            x=primary.x.copy()
            if alter=='invalid': x[0]=1e6
            return SimpleNamespace(x=x, fun=primary.fun, success=True,status=0,message='injected',nit=0)
        with patch('integration.dual_homotopy_solver.perf_counter',return_value=0.), patch('integration.dual_homotopy_solver.minimize',side_effect=fake):
            r=case()
        assert r.homotopy['secondary_ran'] and not r.homotopy['secondary_won']

def test_secondary_can_rescue_unusable_primary():
    calls=[]
    def fail_primary(fun,x0,**kwargs):
        r=real_minimize(fun,x0,**kwargs); calls.append(r)
        if len(calls)==1:
            r.success=False; r.status=4; r.message='injected unusable primary'
        return r
    with patch('integration.dual_homotopy_solver.perf_counter',return_value=0.), patch('integration.dual_homotopy_solver.minimize',side_effect=fail_primary):
        r=case()
    assert r.homotopy['triggered'] and r.homotopy['primary_obj'] is not None
    assert r.homotopy['secondary_ran'] and r.homotopy['secondary_won'] and r.accepted
