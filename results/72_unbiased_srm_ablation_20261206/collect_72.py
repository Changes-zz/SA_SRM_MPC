"""Collect all prescribed rows, run the frozen statistics and locate exact CPA events."""
import argparse
import csv
import itertools
import subprocess
import sys

from check_config_72 import runtime_env, verify_gate
from prepare_72 import EXP67, EXP71, OUT, POLICY, SCENARIOS, SRC, VARIANTS, load, save, sha

sys.path[:0] = [str(EXP67), str(EXP71), str(SRC)]
import numpy as np
from collect_71 import trace_metrics
from posthoc_metrics import interpolate, read_jsonl, series, supported
import stats_analyze as stats

SHOW_METRICS = ('posthoc_risk_peak', 'posthoc_risk_integral', 'arrival_s', 'time_penalized_s',
                'path_length_m', 'worker_p95_ms', 'acceptance_fraction')
DIAGNOSTICS = ('status8_above_floor', 'status8_breached', 'static_solve_budget_count',
               'retry_triggered_count', 'speed_limit_clamped_count', 'static_capacity_omitted_max')
KEY = ('scenario', 'group', 'seed_id')
METRICS = (*stats.METRICS, *DIAGNOSTICS)


def exact_cpa(recording, row):
    """Attach the argmin time using Exp 67's piecewise-linear support and clearance."""
    lo, hi = row['execution_start_ros'], row['execution_end_ros']
    rt, rp = series((r for r in recording if r.get('type') == 'odom'), lambda r: r['position'][:2])
    closest = {}
    for target in row['validity']['expected_obstacle_ids']:
        basis = row['validity']['truth_basis_by_id'][target]
        receipt_truth = basis == 'receipt_stamp_constant_static_verified_no_extrapolation'
        truth = (r for r in recording if r.get('type') == 'truth' and r.get('frame') == 'world'
                 and r.get('id') == target
                 and (r.get('stamp_basis') == 'clock_at_model_states_receipt') == receipt_truth)
        ot, op = series(truth, lambda r: r['position'][:2])
        low, high = max(lo, rt[0], ot[0]), min(hi, rt[-1], ot[-1])
        grid = np.unique(np.r_[low, high, rt[(rt > low) & (rt < high)], ot[(ot > low) & (ot < high)]])
        relative = interpolate(rt, rp, grid) - interpolate(ot, op, grid)
        step = np.diff(relative, axis=0)
        squared = np.sum(step * step, axis=1)
        fraction = np.clip(np.divide(-np.sum(relative[:-1] * step, axis=1), squared,
                                     out=np.zeros_like(squared), where=squared > 0), 0., 1.)
        midpoint = (grid[:-1] + grid[1:]) * .5
        ok = supported(rt, grid) & supported(ot, grid)
        intervals = ok[:-1] & ok[1:] & supported(rt, midpoint) & supported(ot, midpoint)
        distances = np.linalg.norm(relative[:-1] + fraction[:, None] * step, axis=1)
        idx = int(np.argmin(np.where(intervals, distances, np.inf)))
        gap = float(distances[idx] - .5)
        assert intervals[idx] and np.isclose(gap, row['circle_gaps_by_id_m'][target], rtol=0, atol=1e-12)
        time = float(grid[idx] + fraction[idx] * (grid[idx + 1] - grid[idx]))
        closest[target] = dict(target=target, stamp_ros_s=time, since_first_request_s=time - row['first_request_ros'],
                               gap_m=gap)
    return closest


def optional(path):
    return load(path) if path.is_file() else {}


def collect_trial(entry, receipt, manifest_hash):
    dest = OUT / 'trials' / entry['trial_id']
    row = optional(dest / 'posthoc_metrics.json')
    recording, rec_errors = read_jsonl(dest / 'recording.jsonl')
    trace, trace_errors = read_jsonl(dest / 'controller.jsonl')
    validity = row.get('validity', {})
    errors = list(dict.fromkeys(validity.get('errors', []) + rec_errors + trace_errors))
    outcome = receipt.get('outcome', 'missing_receipt')
    for field in ('trajectory_complete', 'truth_complete', 'risk_complete', 'wall_geometry_available'):
        if not validity.get(field):
            errors.append(f'{field} missing or false')
    if receipt.get('evaluation_exit') != 0 or receipt.get('posthoc_exit') != 0 or not optional(dest / 'summary.json'):
        errors.append('required evaluator output or successful receipt missing')
    if not trace or not recording or not row.get('result_count'):
        errors.append('empty motion trace or no solver results')
    if outcome not in ('goal_reached', 'timed_out'):
        errors.append(f'execution outcome {outcome}')
    spec = optional(dest / 'trial_spec.json')
    trial = optional(dest / 'trial.json')
    identity = {k: entry[k] for k in KEY} | {'config_name': entry['variant']}
    if (spec != entry or any(trial.get(k) != v for k, v in identity.items())
            or any(row.get(k) != v for k, v in identity.items())
            or optional(dest / 'commands.json').get('manifest_sha256') != manifest_hash):
        errors.append('trial metadata or manifest identity mismatch')
    config = OUT / 'configs' / entry['variant']
    for name in ('config.yaml', 'integration_config.yaml', 'prediction_config.yaml', 'lidar_config.yaml'):
        copied = dest / (name if name == 'lidar_config.yaml' else 'mpc_' + name)
        if not copied.is_file() or sha(copied) != sha(config / name):
            errors.append(f'config copy mismatch for {name}')
    log = dest / 'simulation.log'
    source = f'Experiment controller source: {SRC / "sa_srm_mpc_ros/node.py"}'
    if not log.is_file() or source not in log.read_text(errors='replace'):
        errors.append('runtime controller source log missing')

    diagnostic = trace_metrics(trace, recording)
    if diagnostic['status8_missing_request']:
        errors.append('status 8 result missing its request')
    if not diagnostic['static_capacity_samples']:
        errors.append('static capacity instrumentation missing')
    row.update(identity, **diagnostic, trial_id=entry['trial_id'], outcome=outcome,
               wall_seconds=receipt.get('wall_seconds'), validity_errors=errors)
    first_request = row.get('first_request_ros')
    ticks = [r for r in trace if r.get('event') == 'watchdog_tick' and first_request is not None
             and r['ros'] >= first_request]
    if len(ticks) >= 2 and ticks[-1]['steady'] > ticks[0]['steady']:
        row['rtf_after_first_request'] = ((ticks[-1]['ros'] - ticks[0]['ros']) /
                                          (ticks[-1]['steady'] - ticks[0]['steady']))
    if not errors:
        row['cpa_by_target'] = exact_cpa(recording, row)
        row['cpa'] = min(row['cpa_by_target'].values(), key=lambda event: (event['gap_m'], event['target']))
    if 'safe_arrival' not in row:
        row.update(safe_arrival=False, time_penalized_s=90., raw_slsqp_success_basis='unspecified')
    return row


def write_csv(path, fields, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def cells(rows):
    grouped = {}
    for row in rows:
        key = tuple(row[k] for k in KEY)
        grouped.setdefault(key, {})[row['config_name']] = row
    assert len(grouped) == 12 and all(set(cell) == set(VARIANTS) for cell in grouped.values())
    return grouped


def pair_rows(grouped):
    for key, cell in grouped.items():
        base = cell['adaptive']
        for variant in VARIANTS[1:]:
            other = cell[variant]
            fields = dict(zip(KEY, key), comparison=variant, baseline='adaptive',
                          adaptive_safe_arrival=base['safe_arrival'], comparison_safe_arrival=other['safe_arrival'])
            delta = {f'delta_{m}': other[m] - base[m] if stats.finite(base.get(m))
                     and stats.finite(other.get(m)) else None for m in METRICS}
            yield fields | dict(delta_safe_arrival=int(other['safe_arrival']) - int(base['safe_arrival'])) | delta


def spotlights(grouped):
    candidates = []
    for (scenario, group, seed), cell in grouped.items():
        runs = list(cell.values())
        safe = sum(r['safe_arrival'] for r in runs)
        if safe < 3 or any(r['validity_errors'] or 'cpa' not in r for r in runs):
            continue
        gap_spread = max(r['min_circle_gap_m'] for r in runs) - min(r['min_circle_gap_m'] for r in runs)
        risk_spread = max(r['posthoc_risk_peak'] for r in runs) - min(r['posthoc_risk_peak'] for r in runs)
        candidates.append(dict(scenario=scenario, group=group, seed_id=seed, safe_count=safe,
                               gap_spread_m=gap_spread, peak_risk_spread=risk_spread,
                               variants={v: {k: r[k] for k in ('trial_id', 'safe_arrival', 'cpa', 'cpa_by_target',
                                                                'posthoc_risk_peak', 'path_length_m')}
                                         for v, r in cell.items()}))
    return sorted(candidates, key=lambda c: (-c['gap_spread_m'], -c['peak_risk_spread'],
                                             c['scenario'], c['seed_id']))[:3]


def comparisons(rows, summary):
    pooled = [dict(stats.paired_analysis(rows, 'adaptive', v), scenario='pooled',
                   group=rows[0]['group']) for v in VARIANTS[1:]]
    return pooled, pooled + summary['paired_comparisons']


def flat_stats(pairs):
    for pair in pairs:
        for name, item in pair['metrics'].items():
            yield dict(scenario=pair['scenario'], group=pair['group'], comparison=pair['comparison'],
                       metric=name, **item)


def fmt(value, digits=3):
    return '—' if value is None else f'{value:.{digits}f}'


def ci(values):
    return f'[{fmt(values[0])}, {fmt(values[1])}]'


def summary_lines(rows):
    lines = [
        '| Scope | Variant | Safe / n [Wilson 95% CI] | Circle gap m median [Q1, Q3] / worst | Risk peak | Risk integral | Arrival s | Penalized s | Path m | Worker P95 ms | Accepted % | Status 8 above / breached |',
        '|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|',
    ]
    for scene, variant in itertools.product(('overall', *SCENARIOS), VARIANTS):
        subset = [r for r in rows if r['config_name'] == variant and (scene == 'overall' or r['scenario'] == scene)]
        n = len(subset)
        safe = sum(r['safe_arrival'] for r in subset)
        gap = stats.describe([r.get('min_circle_gap_m') for r in subset], 'max')
        medians = [stats.describe([r.get(m) for r in subset])['median'] for m in SHOW_METRICS]
        medians[-1] = None if medians[-1] is None else 100 * medians[-1]
        above, breached = (sum(r[m] for r in subset) for m in DIAGNOSTICS[:2])
        lines.append('| ' + ' | '.join([scene, variant, f'{safe}/{n} {ci(stats.wilson_interval(safe, n))}',
                     f"{fmt(gap['median'])} {ci([gap['q25'], gap['q75']])} / {fmt(gap['worst'])}",
                     *map(fmt, medians), f'{above} / {breached}']) + ' |')
    return lines


def pair_lines(pooled):
    lines = ['| Variant | Metric | n | Median Δ | Mean Δ | Bootstrap 95% CI for mean Δ | Wilcoxon p | Holm p | W/T/L |',
             '|---|---|---:|---:|---:|---|---:|---:|---:|']
    for pair in pooled:
        for metric in ('min_circle_gap_m', *SHOW_METRICS):
            item = pair['metrics'][metric]
            wtl = '/'.join(str(item[k]) for k in ('wins', 'ties', 'losses'))
            lines.append(f"| {pair['comparison']} | {metric} | {item['paired_count']} | {fmt(item['median'])} | "
                         f"{fmt(item['mean'])} | {ci(item['mean_bootstrap_95_ci'])} | "
                         f"{fmt(item['wilcoxon_two_sided_p'], 5)} | {fmt(item['wilcoxon_holm_adjusted_p'], 5)} | {wtl} |")
    return lines


def write_report(group, rows, gate, cleanup, completed, pooled, spotlight):
    valid = sum(not r['validity_errors'] for r in rows)
    names = ', '.join(f"{v} {sum(r['safe_arrival'] for r in rows if r['config_name'] == v)}/12" for v in VARIANTS)
    timeouts = sum(r['outcome'] == 'timed_out' for r in rows)
    provenance = gate['integrity']
    corrected = [(p['comparison'], m, a['wilcoxon_holm_adjusted_p']) for p in pooled
                 for m, a in p['metrics'].items()
                 if a['wilcoxon_holm_adjusted_p'] is not None and a['wilcoxon_holm_adjusted_p'] < .05]
    significance = ('No pooled continuous metric reached Holm-adjusted p < 0.05.' if not corrected else
                    'Pooled Holm-adjusted p < 0.05 for ' + ', '.join(
                        f'{v} / {m} (p={p:.5f})' for v, m, p in corrected) + '.')
    lines = [
        f'# Exp 72 {group.title()} Block', '', f'Safe arrivals were {names}. There were {timeouts} timeouts. '
        f'{significance}', '', '## Preflight and integrity verification', '',
        f"{provenance['protected_entries']} protected mainline SHA-256 entries and "
        f"{provenance['exp71_source_entries']} Exp 71 source entries passed. The Exp 71 freeze contains "
        f"{provenance['exp71_frozen_entries']} source, config and launch entries in total. "
        'The frozen Exp 67 inputs also passed. All four smoke tests used bit-identical MC samples. '
        'The adaptive schedule increased with the forecast horizon, the static schedules held at 0 and 5, '
        'and the zero-weight solver retained the same dynamic chance margins at the test decision.', '',
        f"{completed}/48 attempts have durable receipts, {valid}/48 pass trace and truth verification, and "
        f"{len(cleanup.get('remaining_owned_children', [])) if cleanup else 'unknown'} experiment-owned processes "
        'remained at final cleanup. The runner used a 90 s wall limit, RTF target of 1.0 and one OpenBLAS and OMP thread.',
        '', 'All 12 declared cells ran in seed and scenario order, with adaptive, theta0, theta5 and no_srm run '
        'consecutively in every cell. The fixed treatment order leaves potential run-position effects. '
        'The frozen worker derives its MC seed from the shared config sampling seed plus plan ID. '
        'The Exp 67 risk seed field is preserved as manifest metadata.', '',
        '## Overall and per-scenario results', '',
        'Values other than Wilson intervals, gap summaries and status counts are trial medians. Circle-gap brackets '
        'give Q1 and Q3. Arrival time uses verified physical arrivals. Penalized time assigns 90 s to unsafe, failed '
        'or invalid arrivals under the frozen evaluator. Status 8 counts sum final statuses under the Exp 71 floor screen.', '',
        *summary_lines(rows), '', '## Paired comparisons against adaptive', '',
        'Deltas are comparison minus adaptive. The pooled analysis uses the frozen paired function on the 12 '
        'scenario/seed keys. The frozen CLI also runs a separate four-seed analysis in each scenario. '
        'Each comparison and scope has its own Holm family across all frozen continuous metrics. '
        'Bootstrap intervals use 10,000 resamples of matched deltas. Arrival has only pairs with two finite arrival times. '
        'Per-scenario tests have four pairs at most. When ties trigger SciPy’s normal approximation, '
        'the frozen evaluator can warn about small samples.', '',
        *pair_lines(pooled), '', '| Variant | Improved safety pairs | Regressed safety pairs | Both safe | Both unsafe |',
        '|---|---:|---:|---:|---:|',
    ]
    for pair in pooled:
        t = pair['safe_success_transitions']
        lines.append(f"| {pair['comparison']} | {t['False->True']} | {t['True->False']} | {t['True->True']} | {t['False->False']} |")
    lines += ['', 'The paired CSV contains the full pooled and per-scenario metric tests. The statistical summaries '
              'retain the frozen family definitions and excluded keys.', '', '## Bifurcation spotlight', '',
              POLICY['spotlight'], '',
              '| Scenario / seed | Variant | Safe | CPA target | CPA ROS s | CPA since request s | Gap m | Peak risk | Path m |',
              '|---|---|---|---|---:|---:|---:|---:|---:|']
    for cell in spotlight:
        for v, r in cell['variants'].items():
            c = r['cpa']
            lines.append(f"| {cell['scenario']} / {cell['seed_id']} | {v} | {r['safe_arrival']} | {c['target']} | "
                         f"{fmt(c['stamp_ros_s'], 9)} | {fmt(c['since_first_request_s'], 9)} | {fmt(c['gap_m'])} | "
                         f"{fmt(r['posthoc_risk_peak'])} | {fmt(r['path_length_m'])} |")
    lines += ['', 'CPA is the continuous piecewise-linear minimum used by Exp 67. The spotlight JSON preserves '
              'full-precision ROS timestamps for each observed target, including targets other than the closest.', '',
              '## Unsafe arrivals, timeouts and timing regressions', '',
              'Timing flags use worker P95 ≥80 ms, maximum ≥100 ms or evaluator RTF <0.99. '
              'The raw traces and frozen metric records are retained per trial.', '']
    worker_p95 = [r['worker_p95_ms'] for r in rows if stats.finite(r.get('worker_p95_ms'))]
    worker_max = [r['worker_max_ms'] for r in rows if stats.finite(r.get('worker_max_ms'))]
    lines += [f'{sum(p < 80 for p in worker_p95)}/{len(rows)} trials had worker P95 below 80 ms. '
              f'The highest trial P95 was {fmt(max(worker_p95, default=None))} ms and the highest worker '
              f'maximum was {fmt(max(worker_max, default=None))} ms.', '']
    for r in rows:
        timing = any(stats.finite(r.get(m)) and check(r[m]) for m, check in (
            ('worker_p95_ms', lambda v: v >= 80), ('worker_max_ms', lambda v: v >= 100), ('rtf', lambda v: v < .99)))
        if not r['safe_arrival'] or timing or r['validity_errors'] or r['outcome'] != 'goal_reached':
            reasons = ', '.join(r['validity_errors']) or 'none'
            lines.append(f"- **{r['trial_id']}** {r['outcome']}, safe_arrival={r['safe_arrival']}, "
                         f"circle/wall gap {fmt(r.get('min_circle_gap_m'))}/{fmt(r.get('min_wall_gap_m'))} m, "
                         f"arrival {fmt(r.get('arrival_s'))} s, terminal goal error {fmt(r.get('terminal_goal_error_m'))} m, "
                         f"worker P95/max {fmt(r.get('worker_p95_ms'))}/{fmt(r.get('worker_max_ms'))} ms, "
                         f"RTF {fmt(r.get('rtf'))}. Validity errors were {reasons}.")
    startup_rtf = [r for r in rows if stats.finite(r.get('rtf')) and stats.finite(r.get('rtf_after_first_request'))
                   and abs(r['rtf'] - r['rtf_after_first_request']) >= .01]
    if startup_rtf:
        changes = ', '.join(f"{r['trial_id']} ({fmt(r['rtf'])} → {fmt(r['rtf_after_first_request'], 5)})"
                            for r in startup_rtf)
        lines += ['', 'The frozen RTF field spans the full watchdog trace. Restricting the same calculation to '
                  f'ticks at or after the first solver request changed RTF by at least 0.01 for {changes}.']
    (OUT / f'REPORT_{group.upper()}.md').write_text('\n'.join(lines) + '\n')


def collect_all():
    groups = ('nominal', 'impaired')
    rows = []
    for group in groups:
        block = load(OUT / f'canonical_rows_{group}.json')
        entries = load(OUT / f'ablation_manifest_{group}.json')['entries']
        actual = [(r['trial_id'], *(r[k] for k in KEY), r['config_name']) for r in block]
        expected = [(e['trial_id'], *(e[k] for k in KEY), e['variant']) for e in entries]
        if actual != expected:
            raise ValueError(f'{group} rows do not match the frozen manifest order')
        cells(block)
        rows.extend(block)
    keys = {(r['config_name'], *(r[k] for k in KEY)) for r in rows}
    if len(rows) != 96 or len(keys) != 96:
        raise ValueError('Combined design requires 96 distinct rows')
    canonical = OUT / 'canonical_rows_all.json'
    save(canonical, rows)
    out = OUT / 'stats_all'
    subprocess.run([sys.executable, str(EXP67 / 'stats_analyze.py'), '--rows', str(canonical),
                    '--output-dir', str(out), '--baseline', 'adaptive'], env=runtime_env(), check=True)
    summary = load(out / 'statistical_summary.json')
    # The frozen CLI stratifies by group and scenario. Use its paired function
    # for the additional pooled scopes, retaining group in every matched key.
    pooled = []
    for scope in ('pooled', *SCENARIOS):
        subset = [r for r in rows if scope == 'pooled' or r['scenario'] == scope]
        pooled.extend(dict(stats.paired_analysis(subset, 'adaptive', variant), scenario=scope, group='all')
                      for variant in VARIANTS[1:])
    assert all(len(p['paired_keys']) == (24 if p['scenario'] == 'pooled' else 8) for p in pooled)
    save(out / 'pooled_paired_comparisons.json', [p for p in pooled if p['scenario'] == 'pooled'])
    save(out / 'pooled_and_scenario_paired_comparisons.json', pooled)
    paired_stats = list(flat_stats(pooled + summary['paired_comparisons']))
    write_csv(out / 'paired_statistical_summary.csv', list(paired_stats[0]), paired_stats)
    print(f"{sum(not r['validity_errors'] for r in rows)}/96 valid trials, 24 matched cells.")
    return int(any(r['validity_errors'] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--group', choices=('nominal', 'impaired', 'all'), default='nominal')
    group = parser.parse_args().group
    gate = verify_gate()
    if group == 'all':
        return collect_all()
    manifest = OUT / f'ablation_manifest_{group}.json'
    entries = load(manifest)['entries']
    manifest_hash = sha(manifest)
    receipts, errors = read_jsonl(OUT / f'trial_execution_{group}.jsonl')
    assert not errors and [r['trial_id'] for r in receipts] == [e['trial_id'] for e in entries]
    cleanup = load(OUT / f'cleanup_{group}.json')
    rows = [collect_trial(e, r, manifest_hash) for e, r in zip(entries, receipts)]
    grouped = cells(rows)
    canonical = OUT / f'canonical_rows_{group}.json'
    save(canonical, rows)
    write_csv(OUT / f'trial_metrics_{group}.csv',
              ('trial_id', *KEY, 'config_name', 'outcome', 'safe_arrival', 'wall_seconds', *METRICS,
               'rtf_after_first_request', 'raw_slsqp_success_basis', 'validity_errors'), rows)
    deltas = list(pair_rows(grouped))
    write_csv(OUT / f'paired_deltas_{group}.csv', list(deltas[0]), deltas)
    out = OUT / f'stats_{group}'
    subprocess.run([sys.executable, str(EXP67 / 'stats_analyze.py'), '--rows', str(canonical),
                    '--output-dir', str(out), '--baseline', 'adaptive'], env=runtime_env(), check=True)
    summary = load(out / 'statistical_summary.json')
    pooled, all_pairs = comparisons(rows, summary)
    save(out / 'pooled_paired_comparisons.json', pooled)
    paired_stats = list(flat_stats(all_pairs))
    write_csv(out / 'paired_statistical_summary.csv',
              list(dict.fromkeys(key for row in paired_stats for key in row)), paired_stats)
    spotlight = spotlights(grouped)
    save(OUT / f'bifurcation_spotlights_{group}.json', spotlight)
    write_report(group, rows, gate, cleanup, len(receipts), pooled, spotlight)
    valid = sum(not r['validity_errors'] for r in rows)
    print(f'{valid}/48 valid trials, {len(deltas)} paired cell deltas, {len(spotlight)} spotlight cells.')
    return int(valid != 48 or not cleanup['clean'] or len(spotlight) != 3)


if __name__ == '__main__':
    raise SystemExit(main())
