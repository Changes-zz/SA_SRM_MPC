"""Stage A replay, perimeter geometry and protected-file verification."""
import json
from pathlib import Path
import sys
from time import perf_counter
from unittest.mock import patch

sys.dont_write_bytecode = True
P = Path(__file__).resolve().parent

import replay as R
import numpy as np
from scipy.optimize import minimize

from offline_geometry import run as geometry
from prepare_71 import protected_check, inventory, save, freeze


def verify_integrity():
    snapshot = json.loads((P / 'input_snapshot.json').read_text())
    assert inventory() == snapshot, 'Input files or tracked status changed'
    assert protected_check() == 230
    save(P / 'integrity_check.json', dict(protected_entries=230,
         input_snapshot_files=len(snapshot['files']), unchanged=True))


def replay_frame(frame, requests, results, history, solver_options, *, floor_retry_ftol=False):
    calls = []
    saved = np.array(frame['diagnostics'][0]['points']['x0']['x'])
    original_init = R.ShadowEngine.__init__

    def init(engine, path):
        original_init(engine, path)
        engine.config['solver'].update(solver_options)

    def solve(c):
        offset = float(np.max(abs(c['x0'] - saved)))
        assert offset < 1e-12, (frame['trial'], frame['plan_id'], offset)
        kwargs = c['kwargs']
        used_ftol = c['scaled_ftol']
        if calls and floor_retry_ftol:
            used_ftol = max(1e-5, c['solve_ftol'] / min(c['scale'], 10.))
            kwargs = dict(kwargs, options=dict(kwargs['options'], ftol=used_ftol))
        start = perf_counter()
        raw = minimize(c['fun'], c['x0'], **kwargs)
        wall = (perf_counter() - start) * 1000
        problem = c['problem']
        value = problem.evaluate(raw.x)
        raw_guard = c['guarded_candidate'](raw.x, value)
        guards = {}
        if not raw_guard:
            cfg = problem.config
            guards['static_segment_violation'] = R.solver.static_escape_violation(
                value['states'], problem.static_obstacles, cfg['loss']['robot_radius'],
                cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap'])
            if problem.no:
                gap = (np.linalg.norm(value['states'][1, :2] - problem.context.mean_states[:, 0, :2], axis=-1)
                       - cfg['loss']['robot_radius'] - problem.obstacle_radii)
                guards.update(first_dynamic_gap_min=float(np.min(gap)),
                              first_slack_max=float(np.max(value['slack'][:, 0])))
        calls.append(dict(status=int(raw.status), success=bool(raw.success),
                          raw_decision=raw.x.tolist(), raw_guard=bool(raw_guard), guard_details=guards,
                          raw_violation=R.solver.IntegratedSolver._violation(value, c['base'], c['future_only']),
                          raw_objective=float(value['objective']), scale=c['scale'],
                          scaled_ftol=used_ftol, ftol_original=c['solve_ftol'],
                          seed_offset=offset, wall_minimize_ms=wall, iterations=int(raw.nit),
                          sample_hash=R.digest(problem.context.samples)))
        return raw

    start = perf_counter()
    with patch.object(R.ShadowEngine, '__init__', init):
        captured = R.capture(frame['trial'], requests[frame['plan_id']], results, solve,
                             mode='adaptive', history=history)
    wall = (perf_counter() - start) * 1000
    result = captured['result']
    decision = captured['problem'].pack(np.asarray(result['controls']), np.empty(0), np.empty(0))
    returned = captured['problem'].evaluate(decision)
    retry_count = int(result['message'].startswith(R.solver.STATUS8_RETRY_MESSAGE))
    assert retry_count == len(calls) - 1
    return dict(**calls[-1], passes=calls, retry_count=retry_count, wall_total_ms=wall,
                returned_status=result['status'], accepted=result['accepted'],
                fallback_reason=result['fallback_reason'],
                returned_guard=bool(captured['guarded_candidate'](decision, returned)),
                returned_objective=result['costs']['total'], returned_violation=result['violation'])


def scaling():
    source = P.parent / '70_deep_onset_and_gradient_audit_20261205/status8_audit.json'
    frames = json.loads(source.read_text())['frames']
    assert len(frames) == 21
    histories, traces, records = {}, {}, []
    variants = {
        'none': {'objective_scale_mode': 'none'},
        'fixed': {'objective_scale_mode': 'status8_retry', 'objective_scale_value': 1000.},
        'auto': {'objective_scale_mode': 'status8_retry'},
    }
    for frame in frames:
        name = frame['trial']
        if name not in traces:
            requests, results, _ = R.load_trace(name)
            traces[name] = requests, results
            end = max(f['plan_id'] for f in frames if f['trial'] == name) - 1
            histories[name] = R.history_to(name, requests, results, end)[0]
        if frame['sample_role'] == 'post-trap comparison':
            role = 'recovery'
        elif frame['online_status'] == 0:
            role = 'clean'
        else:
            role = 'feasible_onset' if frame['feasibility']['logged_path_passes_guard'] else 'infeasible'
        runs = {mode: replay_frame(frame, *traces[name], histories[name], opts) for mode, opts in variants.items()}
        records.append(dict(trial=name, plan_id=frame['plan_id'], online_status=frame['online_status'],
                            role=role, runs=runs))
        print(name, frame['plan_id'], role,
              [(mode, run['returned_status'], run['accepted'], run['raw_guard'],
                round(sum(p['wall_minimize_ms'] for p in run['passes']), 1)) for mode, run in runs.items()],
              flush=True)
    R.dump('status8_before_after.json', dict(matrix_count=21, repetitions=1,
           clock='Deterministic solver clock; wall times measured separately', frames=records))

    onset, clean, bad, recovery = ([r['runs'] for r in records if r['role'] == role]
                                   for role in ('feasible_onset', 'clean', 'infeasible', 'recovery'))
    assert (len(onset), len(clean), len(bad), len(recovery)) == (8, 10, 2, 1)
    summary = {}
    for mode in ('fixed', 'auto'):
        values = dict(
            onset_status8=sum(r[mode]['returned_status'] == 8 for r in onset),
            onset_retry=sum(r[mode]['retry_count'] == 1 and r[mode]['passes'][0]['status'] == 8 for r in onset),
            onset_accepted=sum(r[mode]['accepted'] and r[mode]['returned_guard'] and
                               r[mode]['returned_violation'] <= 1e-6 for r in onset),
            clean_status0=sum(r[mode]['returned_status'] == 0 for r in clean),
            clean_accepted=sum(r[mode]['accepted'] for r in clean),
            clean_objective_identical=sum(abs(r[mode]['returned_objective'] - r['none']['returned_objective']) <= 1e-8
                                          for r in clean),
            clean_zero_retry=sum(r[mode]['retry_count'] == 0 for r in clean),
            infeasible_rejected=sum(not r[mode]['accepted'] for r in bad),
        )
        values['passed'] = values == dict(onset_status8=0, onset_retry=8, onset_accepted=8, clean_status0=10,
                                         clean_accepted=10, clean_objective_identical=10, clean_zero_retry=10,
                                         infeasible_rejected=2)
        values['onset_raw_guard'] = sum(r[mode]['raw_guard'] for r in onset)
        summary[mode] = values
    R.dump('scaling_gate_summary.json', summary)
    return summary


def main():
    verify_integrity()
    scaling_summary = scaling()
    geometry_summary = geometry()
    verify_integrity()
    freeze()
    from formula_integrity import run as formula_check
    formula = formula_check()
    import yaml
    options = yaml.safe_load((P / 'configs/71_fixed/integration_config.yaml').read_text())['solver']
    selected = 'fixed' if 'objective_scale_value' in options else 'auto'
    passed = (options['objective_scale_mode'] == 'status8_retry' and scaling_summary[selected]['passed']
              and geometry_summary['passed'] and formula['passed'])
    result = dict(matrix_count=21, scaling_candidates=scaling_summary, selected_scaling=selected,
                  geometry_passed=geometry_summary['passed'], formulas_passed=formula['passed'], audit_passed=passed)
    save(P / 'offline_audit_summary.json', result)
    print(json.dumps(result, indent=2))
    return 0 if passed else 1


def compare_retry_ftol():
    """Replay only feasible cases where the two tolerance rules differ."""
    evidence = json.loads((P / 'status8_before_after.json').read_text())
    source = P.parent / '70_deep_onset_and_gradient_audit_20261205/status8_audit.json'
    frames = {(f['trial'], f['plan_id']): f for f in json.loads(source.read_text())['frames']}
    comparison = []
    equivalent = 0
    for row in evidence['frames']:
        if row['role'] != 'feasible_onset':
            continue
        run = row['runs']['auto']
        floored = max(1e-5, run['ftol_original'] / min(run['scale'], 10.))
        if floored == run['scaled_ftol']:
            equivalent += 1
            continue
        name, ident = row['trial'], row['plan_id']
        requests, results, _ = R.load_trace(name)
        history = R.history_to(name, requests, results, ident - 1)[0]
        options = {'objective_scale_mode': 'status8_retry'}
        original = replay_frame(frames[name, ident], requests, results, history, options)
        alternative = replay_frame(frames[name, ident], requests, results, history, options, floor_retry_ftol=True)
        comparison.append(dict(trial=name, plan_id=ident, solve_ftol=original, floored_ftol=alternative))
    evidence['retry_ftol_comparison'] = dict(identical_tolerances=equivalent, different_tolerances=comparison)
    R.dump('status8_before_after.json', evidence)
    for row in comparison:
        print(row['trial'], row['plan_id'], [(r['scaled_ftol'], r['iterations'], r['accepted'],
              round(r['wall_minimize_ms'], 2)) for r in (row['solve_ftol'], row['floored_ftol'])])


if __name__ == '__main__':
    if sys.argv[1:] == ['--compare-retry-ftol']:
        compare_retry_ftol()
        raise SystemExit(0)
    raise SystemExit(main())
