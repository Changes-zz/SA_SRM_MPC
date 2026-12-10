"""Offline adapters for the frozen online worker. Never starts a ROS node."""
import sys
sys.dont_write_bytecode = True
import os
for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
import csv
import hashlib
import inspect
import json
from collections import defaultdict
from pathlib import Path
from unittest.mock import patch
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
B = OUT.parent / '67_statistical_eval_framework_20261204'
A = OUT.parent / '69_ablation_probe_20261205'
sys.path[:0] = [str(OUT/'experiment_src'), str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine, align_prediction
from integration import solver
from integration.evaluation import CycleProblem

NOMINAL = [s+'_nominal' for s in ('crossing_seed03','dual_seed02','dual_seed06','mixed_seed08')]
TRIALS = NOMINAL + ['dual_seed06_nominal_adaptive'] + [
    f'dual_seed{s}_impaired_{v}' for s in ('02','06') for v in ('adaptive','no_srm')]
MIX = 'mixed_seed08_impaired_adaptive'


def directory(name):
    return (B if name in NOMINAL else A)/'trials'/name


def read_rows(path):
    with path.open() as f:
        for line, data in enumerate(f, 1):
            item = json.loads(data)
            item['line'] = line
            yield item


def load_trace(name):
    requests, results, ticks = {}, {}, defaultdict(list)
    for item in read_rows(directory(name)/'controller.jsonl'):
        ident = item.get('plan_id')
        if item['event'] == 'request':
            requests[ident] = item
        elif item['event'] == 'result':
            results[ident] = item
        elif item['event'] in ('tick','plan_handoff'):
            ticks[ident].append(item)
    return requests, results, ticks


def dump(name, data):
    def encode(v):
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
        raise TypeError(type(v))
    (OUT/name).write_text(json.dumps(data, default=encode, allow_nan=False, separators=(',', ':'))+'\n')


def write_csv(name, rows):
    with (OUT/name).open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def config_path(name):
    mode = directory(name)
    cfg = json.loads((mode/'posthoc_metrics.json').read_text())['config_name']
    return mode.parents[1]/'configs'/cfg/'integration_config.yaml'


def controls(row):
    path = np.asarray(row['predicted'])
    u = np.diff(path[:, [3,2]], axis=0)/.1
    prefix = np.asarray(row['controls'])
    if len(prefix):
        np.testing.assert_allclose(u[:len(prefix)], prefix, atol=2e-12, rtol=0)
        u[:len(prefix)] = prefix
    return u


def prior(results, i):
    if not results[i].get('warm_started'):
        return None
    for j in reversed([j for j in results if j<i]):
        r = results[j]
        if r.get('solver_accepted') and len(r.get('predicted', []))==21:
            return j
        if r.get('fallback_reason') not in ('static_solve_budget','dynamic_solve_budget'):
            break
    raise ValueError(f'no identifiable warm history at {i}')


def request_data(q):
    return dict(state=q['state'], stamp=q['state_stamp'], goal=q['goal'], previous=q['previous'],
                speed_limit=q['speed_limit'], static_obstacles=q['static_obstacles'],
                obstacles=q['obstacles'], expected_acceleration_std=.4, seed=20261032+q['plan_id'],
                stamp_basis='lidar_scan', fixed_frame='world')


def capture(name, q, results, run=None, mode='original', cold=False, history=None, match_budget=False):
    """Intercept the actual solve at minimize, after seeds, floors and guards exist."""
    engine = ShadowEngine(config_path(name))
    if mode != 'original':
        risk = engine.config['risk']
        risk.pop('fixed_theta', None)
        risk['weight'] = 0. if mode=='no_srm' else 2.
        if mode in ('theta0','theta5'):
            risk['fixed_theta'] = float(mode[-1])
    j = None if cold else prior(results, q['plan_id'])
    if j is not None:
        engine.solver.seed_solver._last_controls = (history[j] if history is not None and j in history else controls(results[j])).copy()
    cap = {}
    class Captured(BaseException):
        pass
    def intercept(fun, x0, **kwargs):
        locals_ = inspect.currentframe().f_back.f_locals
        for k in ('problem','guarded_candidate','brake_states','future_only','dyn_escaping_any',
                  'candidates','best','base','static_upper','dynamic_upper','warm','scale','scaled_ftol','seed_value','solve_ftol'):
            cap[k] = locals_[k]
        cap.update(x0=x0.copy(), kwargs=kwargs, prior=j, fun=fun)
        if run is None:
            raise Captured()
        return run(cap)
    logged = results[q['plan_id']]
    def recorded_budget():
        # Recover *history* only. The trace logs a returned path, not the online
        # deadline. Stop on a matching guarded incumbent for recorded budget exits.
        frame = inspect.currentframe().f_back
        if frame.f_code.co_name != 'evaluate_for_solver':
            return 0.
        scope = frame.f_locals
        best = scope['best']
        if best is not None:
            p = scope['problem']
            u = solver.project_controls(best[0].reshape(-1,2),p.state[3],p.config['base'])
            path = solver.rollout(p.state,u,.1)
            if np.max(abs(path-logged['predicted'])) < 1e-13:
                return 1.
        return 0.
    clock = recorded_budget if match_budget and logged['fallback_reason']=='budget_candidate' else lambda:0.
    with patch.object(solver, 'minimize', intercept), patch.object(solver, 'perf_counter', clock):
        try:
            cap['result'] = engine.solve(request_data(q))
        except Captured:
            pass
    if not cold and cap['warm'] != bool(results[q['plan_id']]['warm_started']):
        raise ValueError('warm flag mismatch')
    return cap


def costs(p, v):
    return dict(goal=v['goal_cost'], control=v['control_cost'], risk=p.config['risk']['weight']*v['risk_cost'],
                slack=v['slack_cost'], total=v['objective'])


def online_reference(p, r):
    value = p.evaluate(controls(r).ravel())
    actual = costs(p, value)
    return dict(logged=r['costs'], replayed=actual, max_cost_error=max(abs(actual[k]-r['costs'][k]) for k in actual),
                max_theta_error=float(np.max(abs(p.context.theta-r['theta']))) if p.no else None)


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def history_to(name,requests,results,end):
    """Prefer re-solved full controls when their 21 states AND logged prefix agree.
    At ambiguous steps invert logged states. Never feed an unchecked replay forward.
    """
    from scipy.optimize import minimize
    history, source = {}, {}
    for i,r in results.items():
        if i>end or not r.get('solver_accepted') or len(r.get('predicted',[]))!=21:
            continue
        def run(c):
            return minimize(c['fun'],c['x0'],**c['kwargs'])
        c=capture(name,requests[i],results,run,history=history,match_budget=True)
        result=c['result']
        u=np.array(result['controls'])
        if (result['accepted'] and np.array_equal(result['states'],r['predicted']) and
                np.array_equal(u[:len(r['controls'])],r['controls'])):
            history[i]=u
            source[i]='re-solved; identical 21 states and published prefix'
        else:
            history[i]=controls(r)
            source[i]='inverse rollout and published prefix'
    return history,source
