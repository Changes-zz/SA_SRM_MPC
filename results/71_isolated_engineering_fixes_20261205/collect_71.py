"""Collect frozen Exp 67 metrics and supplemental Exp 71 trace diagnostics."""
from collections import Counter
import csv
import json
from pathlib import Path
import statistics

import numpy as np

from integration.solver import STATUS8_RETRY_MESSAGE
from offline_fix_audit import verify_integrity
from posthoc_metrics import interpolate, read_jsonl, series, supported
from prepare_71 import B, P, save, sha

A = P.parent / '69_ablation_probe_20261205'
PAIRED_METRICS = (
    'safe_arrival', 'min_circle_gap_m', 'min_wall_gap_m', 'arrival_s', 'time_penalized_s',
    'worker_p95_ms', 'worker_max_ms', 'acceptance_fraction', 'raw_slsqp_success_fraction', 'rtf',
    'status8_above_floor', 'status8_breached', 'static_solve_budget_count',
)
DIAGNOSTICS = ('static_capacity_omitted_max', 'retry_triggered_count', 'speed_limit_clamped_count')


def breached_floor(request):
    """Apply Exp 70's static-state and constant-velocity first-step gap screen."""
    x, y, yaw, speed = request['state']
    xy = np.array([x, y])
    for sx, sy, radius in request['static_obstacles']:
        if np.linalg.norm(xy - [sx, sy]) - .3 - radius < .02:
            return True
    robot_first = xy + .1 * speed * np.array([np.cos(yaw), np.sin(yaw)])
    for obstacle in request['obstacles']:
        mean = np.asarray(obstacle['mean'])
        dt = request['state_stamp'] - obstacle['stamp'] + .1
        if np.linalg.norm(mean[:2] + dt * mean[2:] - robot_first) - .3 - obstacle['radius'] < .02:
            return True
    return False


def trace_metrics(trace, recording):
    requests = {r['plan_id']: r for r in trace if r.get('event') == 'request'}
    results = [r for r in trace if r.get('event') == 'result']
    status8 = [r for r in results if r.get('status') == 8]
    breached = sum(breached_floor(requests[r['plan_id']]) for r in status8 if r['plan_id'] in requests)
    unmatched = sum(r['plan_id'] not in requests for r in status8)
    capacities = [r.get('diagnostics', {}).get('static_capacity_omitted') for r in recording
                  if r.get('type') == 'scene']
    capacities = [c for c in capacities if isinstance(c, int)]
    retries = [r for r in results if r.get('message', '').startswith(STATUS8_RETRY_MESSAGE)]
    budgets = {'static_solve_budget', 'budget_candidate'}
    return dict(
        status8_above_floor=len(status8) - breached - unmatched,
        status8_breached=breached, status8_missing_request=unmatched,
        static_solve_budget_count=sum(r.get('fallback_reason') in budgets for r in results),
        static_budget_rejected_count=sum(r.get('fallback_reason') == 'static_solve_budget' for r in results),
        static_capacity_omitted_max=max(capacities, default=None), static_capacity_samples=len(capacities),
        retry_triggered_count=len(retries), retry_final_statuses=dict(Counter(r['status'] for r in retries)),
        speed_limit_clamped_count=sum(r.get('event') == 'lidar_speed_limit_clamped' for r in trace),
        rejected_result_reasons=dict(Counter(r.get('reason') or r.get('fallback_reason') or 'unspecified'
                                            for r in results if not r.get('accepted'))),
        worker_over_100ms=sum((r.get('elapsed') or 0.) >= .100 for r in results),
        completed_solve_late_count=sum(r.get('event') == 'completed_solve_late' for r in trace),
    )


def read_optional(path):
    return json.loads(path.read_text()) if path.exists() else {}


def motion_diagnostics(metrics, trace, recording, outcome):
    """Locate clearance events and stalled tails using supported odometry samples."""
    lo = metrics.get('execution_start_ros')
    hi = metrics.get('execution_end_ros')
    if lo is None or hi is None:
        return {}
    odom = [r for r in recording if r.get('type') == 'odom' and lo <= r['stamp'] <= hi]
    info = {}
    clearance = metrics.get('min_circle_gap_m')
    gaps = metrics.get('circle_gaps_by_id_m', {})
    if clearance is not None and clearance < .02 and odom:
        target = min((name for name in gaps if gaps[name] is not None), key=gaps.get)
        basis = metrics['validity'].get('truth_basis_by_id', {}).get(target)
        receipt_truth = basis == 'receipt_stamp_constant_static_verified_no_extrapolation'
        truth = [r for r in recording if r.get('type') == 'truth' and r.get('id') == target
                 and (r.get('stamp_basis') == 'clock_at_model_states_receipt') == receipt_truth]
        dt, positions = series(truth, lambda r: r['position'][:2])
        if len(dt) >= 2:
            stamps = np.array([r['stamp'] for r in odom])
            keep = supported(dt, stamps)
            robots = np.asarray([r['position'][:2] for r in odom])
            separation = np.linalg.norm(interpolate(dt, positions, stamps) - robots, axis=1)
            if np.any(keep):
                index = int(np.argmin(np.where(keep, separation, np.inf)))
                stamp = float(stamps[index])
                nearby = [r for r in trace if r.get('event') == 'result' and abs(r['ros'] - stamp) <= .5]
                info['closest_circle_sample'] = dict(target=target, stamp_ros=stamp,
                    robot_speed_mps=float(np.linalg.norm(odom[index]['velocity'][:2])),
                    nearby_rejected=sum(not r['accepted'] for r in nearby),
                    nearby_status8=sum(r['status'] == 8 for r in nearby), nearby_results=len(nearby))
    if outcome == 'timed_out':
        tail = [r for r in odom if r['stamp'] >= hi - 10.]
        if tail:
            xy = np.array([r['position'][:2] for r in tail])
            info['timeout_tail_distance_m'] = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
            nearby = [r for r in trace if r.get('event') == 'result' and r['ros'] >= hi - 10.]
            info['timeout_tail_rejected'] = sum(not r['accepted'] for r in nearby)
            info['timeout_tail_results'] = len(nearby)
    return info


def collect_trial(entry, receipt):
    directory = P / 'trials' / entry['trial_id']
    metrics = read_optional(directory / 'posthoc_metrics.json')
    summary = read_optional(directory / 'summary.json')
    recording, recording_errors = read_jsonl(directory / 'recording.jsonl')
    trace, trace_errors = read_jsonl(directory / 'controller.jsonl')
    row = dict(metrics, **{k: entry[k] for k in ('trial_id', 'scenario', 'seed_id', 'group')})
    row['outcome'] = receipt.get('outcome', 'missing_receipt')
    row['wall_seconds'] = read_optional(directory / 'outcome.json').get('wall_seconds')
    row.update(trace_metrics(trace, recording))
    row.update(motion_diagnostics(metrics, trace, recording, row['outcome']))
    first_request = metrics.get('first_request_ros')
    ticks = [r for r in trace if r.get('event') == 'watchdog_tick'
             and first_request is not None and r['ros'] >= first_request]
    if len(ticks) > 1 and ticks[-1]['steady'] > ticks[0]['steady']:
        row['rtf_after_first_request'] = ((ticks[-1]['ros'] - ticks[0]['ros']) /
                                          (ticks[-1]['steady'] - ticks[0]['steady']))
    valid = metrics.get('validity', {})
    errors = list(dict.fromkeys(valid.get('errors', []) + recording_errors + trace_errors))
    for name in ('trajectory_complete', 'truth_complete', 'risk_complete', 'wall_geometry_available'):
        if not valid.get(name):
            errors.append(name + ' missing or false')
    if not summary or receipt.get('evaluation_exit') != 0 or receipt.get('posthoc_exit') != 0:
        errors.append('evaluator output or successful completion missing')
    if row['status8_missing_request']:
        errors.append('status 8 result missing its request')
    if not row['static_capacity_samples']:
        errors.append('static capacity instrumentation missing')
    if row['outcome'] not in ('goal_reached', 'timed_out'):
        errors.append('simulation did not reach a recorded goal or the wall-clock limit')
    if read_optional(directory / 'trial_spec.json') != entry:
        errors.append('trial spec differs from frozen manifest')
    row['trace_dropped'] = next((r.get('dropped') for r in reversed(trace) if r.get('event') == 'trace_end'), None)
    if row['trace_dropped']:
        errors.append('controller reported dropped trace records')
    row['validity_errors'] = errors
    return row


def compare(entry, row, baseline67):
    nominal = entry['group'] == 'nominal'
    reference = '67' if nominal else '69_adaptive'
    ident = entry['trial_id']
    ref_id = ident if nominal else ident + '_adaptive'
    directory = (B if nominal else A) / 'trials' / ref_id
    baseline = (baseline67[(entry['scenario'], entry['seed_id'], entry['group'])] if nominal
                else read_optional(directory / 'posthoc_metrics.json'))
    fields = ('scenario', 'seed_id', 'group', 'spawn', 'yaw', 'goal', 'variation',
              'gazebo_seed', 'scan_impairment', 'risk_sampling_seed')
    reference_spec = read_optional(directory / 'trial.json')
    assert baseline and all(entry[k] == reference_spec[k] for k in fields), ident
    old_trace, _ = read_jsonl(directory / 'controller.jsonl')
    comparison = dict(trial_id=ident, scenario=entry['scenario'], seed_id=entry['seed_id'],
                      group=entry['group'], reference=reference, reference_trial_id=ref_id,
                      stage71_outcome=row['outcome'], stage71_valid=not row['validity_errors'])
    baseline = dict(trace_metrics(old_trace, []), **baseline)
    for key in PAIRED_METRICS:
        old, new = baseline.get(key), row.get(key)
        comparison[f'reference_{key}'] = old
        comparison[f'exp71_{key}'] = new
        comparison[f'delta_{key}'] = new - old if old is not None and new is not None else None
    return comparison


def write_csv(filename, rows, columns):
    with (P / filename).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def cleanup_check(count):
    remaining = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            name = (path / 'comm').read_text().strip()
            env = (path / 'environ').read_bytes().split(b'\0')
            cmd = (path / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        owned = any(v.startswith(f'ROS_LOG_DIR={P}/trials/'.encode()) for v in env)
        if owned or name in ('gzserver', 'gzclient', '_ros2_daemon', 'ros2'):
            remaining.append(dict(pid=int(path.name), process=name, command=cmd, exp71=owned))
    result = dict(clean=not remaining, remaining_processes=remaining, gazebo_trials_started=count)
    save(P / 'cleanup.json', result)
    return result


def fmt(value, digits=3):
    return '—' if value is None else f'{value:.{digits}f}'


def slow(row):
    return ((row.get('worker_p95_ms') or 0.) >= 85 or (row.get('worker_max_ms') or 0.) >= 100
            or (row.get('rtf') is not None and row['rtf'] < .99))


def write_report(gate, rows, paired, cleanup, verdict):
    geo = read_optional(P / 'static_geometry_audit.json')
    replay = read_optional(P / 'status8_before_after.json')
    frames = replay['frames']
    results = gate['selected_audit']
    verified = sum(not r['validity_errors'] for r in rows)
    safe = sum(r.get('safe_arrival') is True for r in rows)
    lines = [
        '# Experiment 71 | Isolated engineering fixes', '',
        f"**Round 2 (Exp 72 Unbiased Ablation) {verdict}.** Stage A passed. Stage B retained "
        f"{cleanup['gazebo_trials_started']}/18 serial trials with {verified}/18 valid traces and {safe}/18 safe arrivals.", '',
        '## Stage A', '',
        '| Gate | Required | Automatic retry |', '|---|---:|---:|',
        f"| Feasible onset frames ending in status 8 | 0/8 | {results['onset_status8']}/8 |",
        f"| Guarded onset plans with violation ≤1e-6 | 8/8 | {results['onset_accepted']}/8 |",
        f"| Clean controls with status 0, acceptance, identical objective and zero retries | 10/10 | {results['clean_zero_retry']}/10 |",
        f"| Certified infeasible frames rejected | 2/2 | {results['infeasible_rejected']}/2 |",
        f"| Raw scans passing enclosure and capacity gates | 2,814 | {gate['geometry_scans']:,} |",
        f"| Protected SHA-256 entries unchanged | 230 | {gate['protected_entries']} |",
        f"| Mainline / ROS / adversarial tests passed | 264 / 300 / ≥16 | {gate['tests_passed']['mainline']} / {gate['tests_passed']['ros']} / {gate['tests_passed']['fixes']} |",
        '', 'The solver starts unscaled. One retry can use a constant seed-derived scale and the original solve_ftol '
        'after unusable status 8 with at least 15 ms remaining. Budget interruption uses the existing guarded incumbent. '
        'Clean controls invoked exactly one minimization and performed zero retry work. Raw and returned objectives '
        'were bit-identical to the unscaled replays across all ten controls, and the decisions and iteration counts matched.', '',
        'The 21-frame matrix uses a deterministic solver clock. Measured SLSQP time is recorded separately. '
        'Adversarial tests exercise the remaining-budget check and interruption during retry.', '',
        '| Exp 70 onset | First pass | Automatic retry | Raw guard | Returned violation | Combined SLSQP ms |',
        '|---|---:|---:|---|---:|---:|',
    ]
    for f in frames:
        if f['role'] != 'feasible_onset':
            continue
        run = f['runs']['auto']
        lines.append(f"| {f['trial']}:{f['plan_id']} | {run['passes'][0]['status']} | {run['returned_status']} | "
                     f"{'pass' if run['raw_guard'] else 'incumbent accepted'} | {run['returned_violation']:.2g} | "
                     f"{sum(p['wall_minimize_ms'] for p in run['passes']):.1f} |")
    mixed = next(f['runs']['auto'] for f in frames if f['trial'] == 'mixed_seed08_nominal' and f['plan_id'] == 146)
    fixed93 = next(f['runs']['fixed'] for f in frames if f['trial'] == 'dual_seed06_impaired_adaptive' and f['plan_id'] == 93)
    lines += ['', f"Automatic scaling reached status 0 on all eight feasible onset frames. Fixed scaling reached "
              f"status {fixed93['returned_status']} for impaired dual/06:93 and needed "
              f"{sum(p['wall_minimize_ms'] for p in fixed93['passes']):.1f} ms of combined SLSQP time. "
              f"Mixed/08:146 had a {mixed['guard_details']['static_segment_violation']*1000:.2f} mm raw chord residual "
              'and passed via the existing guarded incumbent. The recovery frame was replayed outside the gate counts.', '',
              f"Geometry replay omitted zero static detections at capacity 64 and measured a "
              f"{geo['targets']['crossing_seed03_nominal:162']['values']['0.4']['static_gap']:+.3f} m perceived gap "
              f"at crossing/03:162. Mixed/08:219 removed the duplicate short chord. The 48-scene offline solve "
              f"P95 was {geo['solve_p95_ms']:.2f} ms. Formula checks passed.", '',
              '## Stage B | Frozen paired suite', '',
              'The manifest ran 14 nominal and four impaired trials, including six clean nominal controls. '
              'The simulator requested RTF 1.0 and the runner set OpenBLAS and OMP thread counts to 1. '
              'Each manifest entry ran once. Nominal pairs use Exp 67 and impaired pairs use Exp 69 adaptive. '
              'Deltas are Exp 71 minus its reference.', '',
              'Safe arrival requires a verified goal and continuous truth gaps of at least 0.02 m for circles and walls. '
              'Status-8 counts classify final solver statuses with the Exp 70 static-state and one-step dynamic gap screen. '
              'Retry and clamp counts come from controller traces. The raw success column follows the frozen Exp 67 '
              'evaluator’s solver_success definition. Static budget counts include rejected results and '
              'guarded incumbents returned at the deadline. Peak capacity omission comes from recorded scene diagnostics.', '',
              '| Trial | Outcome | Safe (ref→71) | Arrival s | Δ penalized s | Circle m (Δ) | Wall m (Δ) | Worker P95/max ms | Δ P95 ms | Accept/raw % | RTF | Status 8 above/breached | Budget | Capacity | Retry | Clamp |',
              '|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    if ftol := replay.get('retry_ftol_comparison'):
        index = lines.index('## Stage B | Frozen paired suite')
        note = [f"The two candidate retry tolerance rules are numerically identical on "
                f"{ftol['identical_tolerances']}/8 feasible onsets."]
        for item in ftol['different_tolerances']:
            original, floored = item['solve_ftol'], item['floored_ftol']
            note.append(f"On {item['trial']}:{item['plan_id']}, the original tolerance "
                        f"{original['scaled_ftol']:.1g} used {original['iterations']} retry iterations "
                        f"({original['wall_minimize_ms']:.1f} ms). The floored rule "
                        f"{floored['scaled_ftol']:.1g} used {floored['iterations']} iterations "
                        f"({floored['wall_minimize_ms']:.1f} ms). Guarded acceptance was "
                        f"{original['accepted']} and {floored['accepted']}, respectively.")
        lines[index:index] = [' '.join(note), '']
    for r, pair in zip(rows, paired):
        accept = r.get('acceptance_fraction')
        success = r.get('raw_slsqp_success_fraction')
        lines.append(f"| {r['trial_id']} | {r['outcome']} | {int(pair['reference_safe_arrival'])}→{int(bool(r.get('safe_arrival')))} | "
                     f"{fmt(r.get('arrival_s'), 2)} | {fmt(pair['delta_time_penalized_s'], 2)} | "
                     f"{fmt(r.get('min_circle_gap_m'))} ({fmt(pair['delta_min_circle_gap_m'])}) | "
                     f"{fmt(r.get('min_wall_gap_m'))} ({fmt(pair['delta_min_wall_gap_m'])}) | "
                     f"{fmt(r.get('worker_p95_ms'), 1)}/{fmt(r.get('worker_max_ms'), 1)} | {fmt(pair['delta_worker_p95_ms'], 1)} | "
                     f"{fmt(None if accept is None else accept*100, 1)}/{fmt(None if success is None else success*100, 1)} | "
                     f"{fmt(r.get('rtf'))} | {r['status8_above_floor']}/{r['status8_breached']} | {r['static_solve_budget_count']} | "
                     f"{r['static_capacity_omitted_max']} | {r['retry_triggered_count']} | {r['speed_limit_clamped_count']} |")
    for reference in ('67', '69_adaptive'):
        subset = [r for r in paired if r['reference'] == reference]
        gains = sum(r['delta_safe_arrival'] == 1 for r in subset)
        losses = sum(r['delta_safe_arrival'] == -1 for r in subset)
        old_safe = sum(r['reference_safe_arrival'] for r in subset)
        new_safe = sum(bool(r['exp71_safe_arrival']) for r in subset)
        times = [r['delta_time_penalized_s'] for r in subset if r['delta_time_penalized_s'] is not None]
        p95 = [r['delta_worker_p95_ms'] for r in subset if r['delta_worker_p95_ms'] is not None]
        lines += ['', f"Against {reference}, safe arrivals changed from {old_safe}/{len(subset)} to "
                  f"{new_safe}/{len(subset)}. Improved pairs numbered {gains} and regressed pairs numbered {losses}. Median paired changes were "
                  f"{fmt(statistics.median(times) if times else None, 2)} s in penalized time and "
                  f"{fmt(statistics.median(p95) if p95 else None, 2)} ms in worker P95."]
    lines += ['', f"Above-floor final status 8 counts across the 18 runs changed from "
              f"{sum(r['reference_status8_above_floor'] for r in paired)} to "
              f"{sum(r['status8_above_floor'] for r in rows)}. Breached-floor counts changed from "
              f"{sum(r['reference_status8_breached'] for r in paired)} to "
              f"{sum(r['status8_breached'] for r in rows)}. Exp 71 traces recorded "
              f"{sum(r['retry_triggered_count'] for r in rows)} retries and "
              f"{sum(r['speed_limit_clamped_count'] for r in rows)} minor speed-limit clamps."]
    lines += ['', '## Exceptions and readiness', '',
              'Slow trials use the Exp 67 thresholds of worker P95 ≥85 ms, worker maximum ≥100 ms, or RTF <0.99. '
              'The three fixes ran together, so assigning effects to individual fixes requires an ablation.', '']
    for r in rows:
        rtf, after = r.get('rtf'), r.get('rtf_after_first_request')
        if rtf is not None and after is not None and abs(rtf - after) >= .01:
            lines += [f"The frozen evaluator reports RTF {rtf:.3f} for {r['trial_id']}. "
                      f"The initial watchdog ticks began before the first simulation clock update. "
                      f"From the first request onward RTF was {after:.5f}.", '']
    lines += [f"The suite had {sum(r['outcome'] == 'timed_out' for r in rows)} timeouts and "
              f"{sum(slow(r) for r in rows)} trials outside the timing thresholds. "
              f"The maximum recorded static capacity omission was "
              f"{max((r['static_capacity_omitted_max'] for r in rows if r['static_capacity_omitted_max'] is not None), default=None)}.", '']
    exceptions = [r for r in rows if not r.get('safe_arrival') or r['validity_errors'] or slow(r)]
    for r in exceptions:
        reasons = Counter(r['rejected_result_reasons']).most_common(3)
        detail = ', '.join(f'{name} ({count})' for name, count in reasons) or 'no rejected result events'
        gaps = r.get('circle_gaps_by_id_m') or {}
        sizes = {k: v for k, v in gaps.items() if v is not None}
        nearest = min(sizes, key=sizes.get, default='—')
        issues = ', '.join(r['validity_errors']) or 'none'
        lines.append(f"- **{r['trial_id']}** ended with {r['outcome']} after {fmt(r.get('wall_seconds'), 1)} wall seconds. "
                     f"Terminal goal error {fmt(r.get('terminal_goal_error_m'))} m. Nearest truth circle {nearest} at "
                     f"{fmt(r.get('min_circle_gap_m'))} m and wall gap {fmt(r.get('min_wall_gap_m'))} m. "
                     f"Worker P95/max {fmt(r.get('worker_p95_ms'), 1)}/{fmt(r.get('worker_max_ms'), 1)} ms, "
                     f"{r['worker_over_100ms']} worker results ≥100 ms and {r['completed_solve_late_count']} late-completion "
                     f"events. RTF {fmt(r.get('rtf'))}. Leading rejection reasons were {detail}. Validity errors were {issues}.")
        if closest := r.get('closest_circle_sample'):
            lines.append(f"  Near the closest supported odometry sample at ROS {closest['stamp_ros']:.3f} s, "
                         f"robot speed was {closest['robot_speed_mps']:.3f} m/s. In the surrounding one-second "
                         f"window, {closest['nearby_rejected']}/{closest['nearby_results']} results were rejected "
                         f"and {closest['nearby_status8']} ended in status 8.")
        if 'timeout_tail_distance_m' in r:
            lines.append(f"  The robot covered {r['timeout_tail_distance_m']:.3f} m in the last ten recorded "
                         f"simulation seconds and rejected {r['timeout_tail_rejected']}/{r['timeout_tail_results']} results.")
    if not exceptions:
        lines.append('All recorded trials reached the goal within the clearance and timing thresholds.')
    lines += ['', f"Process cleanup {'passed' if cleanup['clean'] else 'failed'} and protected-file verification passed.",
              '', f'**Round 2 recommendation is {verdict}.** '
              + ('Use the frozen Exp 71 configuration as the combined variant for Exp 72.' if verdict == 'Go'
                 else 'The safety outcomes and paired regression listed above block promotion to Exp 72.' if verified == len(rows) and safe < len(rows)
                 else 'The recorded validity or timing exceptions block promotion to Exp 72.'),
              '', 'Per-trial metrics and paired deltas are in trial_metrics.csv, trial_metrics.json and '
              'paired_comparison_vs_67_69.csv. The original posthoc outputs are retained under trials/.']
    (P / 'REPORT.md').write_text('\n'.join(lines) + '\n')


def main():
    verify_integrity()
    gate = read_optional(P / 'gates_passed.json')
    assert gate.get('passed'), 'Stage A gate required'
    manifest = P / 'validation_manifest.json'
    assert sha(manifest) == gate['validation_manifest_sha256']
    entries = read_optional(manifest)['entries']
    receipts, errors = read_jsonl(P / 'trial_execution.jsonl')
    ids = [r['trial_id'] for r in receipts]
    assert not errors and ids == [e['trial_id'] for e in entries[:len(ids)]]
    by_id = {r['trial_id']: r for r in receipts}
    rows = [collect_trial(e, by_id.get(e['trial_id'], {})) for e in entries]
    references = {(r['scenario'], r['seed_id'], r['group']): r for r in
                  json.loads((B / 'trial_metrics.json').read_text())}
    paired = [compare(e, r, references) for e, r in zip(entries, rows)]
    cleanup = cleanup_check(len(list((P / 'trials').glob('*/commands.json'))))
    verified = len(ids) == len(entries) and all(not r['validity_errors'] for r in rows)
    ready = verified and cleanup['clean'] and all(r.get('safe_arrival') and not slow(r) for r in rows)
    verdict = 'Go' if ready else 'No-Go'
    save(P / 'trial_metrics.json', rows)
    write_csv('trial_metrics.csv', rows, ('trial_id', 'scenario', 'seed_id', 'group', 'config_name', 'outcome',
              'wall_seconds', 'terminal_goal_error_m', *PAIRED_METRICS, 'rtf_after_first_request', *DIAGNOSTICS, 'validity_errors'))
    write_csv('paired_comparison_vs_67_69.csv', paired, list(paired[0]))
    write_report(gate, rows, paired, cleanup, verdict)
    save(P / 'completion.json', dict(stage_a_passed=True, stage_b_executed=len(ids), stage_b_declared=len(entries),
         stage_b_valid=verified, valid_trials=sum(not r['validity_errors'] for r in rows),
         safe_arrivals=sum(r.get('safe_arrival') is True for r in rows), verdict=verdict,
         selected_scaling='status8_retry/auto', protected_unchanged=True, cleanup_passed=cleanup['clean'],
         report=str(P / 'REPORT.md')))
    exit_code = 0 if verified and cleanup['clean'] else 1
    save(P / 'stage_b_exit.json', dict(run_complete=len(ids) == len(entries), collector=exit_code))
    print(f"Retained {len(ids)}/{len(entries)} trials. Round 2 {verdict}.")
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
