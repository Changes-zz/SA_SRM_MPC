#!/usr/bin/env python3
"""Trial-level statistical summaries; paired keys, no fabricated comparisons.

CLI: stats_analyze.py ROOT [--output-dir DIR] [--baseline 58_baseline]
     stats_analyze.py --rows metrics_rows.json [--output-dir DIR]
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.stats import norm, wilcoxon

# direction: smaller/larger is better. Means are descriptive, not all superiority
# criteria: raw speed is intentionally not assigned a win direction.
METRICS = {
    'arrival_s': 'min', 'time_penalized_s': 'min', 'min_circle_gap_m': 'max',
    'min_wall_gap_m': 'max', 'danger_duration_s': 'min', 'path_length_m': 'min',
    'mean_speed_mps': None, 'low_speed_duration_s': 'min',
    'acceleration_rms_mps2': 'min', 'angular_velocity_rms_radps': 'min',
    'acceleration_jitter_rms_mps3': 'min', 'angular_acceleration_rms_radps2': 'min',
    'posthoc_risk_mean': 'min', 'posthoc_risk_peak': 'min', 'posthoc_risk_integral': 'min',
    'rtf': 'max', 'worker_p50_ms': 'min', 'worker_p95_ms': 'min', 'worker_max_ms': 'min',
    'acceptance_fraction': 'max', 'raw_slsqp_success_fraction': 'max',
    'budget_candidate_fraction': 'min', 'terminal_goal_error_m': 'min',
}


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value)


def wilson_interval(successes, n, confidence=.95):
    if n == 0:
        return [None, None]
    z = norm.ppf(.5 + confidence / 2)
    p = successes / n
    den = 1 + z * z / n
    middle = (p + z * z / (2 * n)) / den
    half = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [float(max(0., middle - half)), float(min(1., middle + half))]


def bootstrap_mean_ci(values, key='', replicates=10000):
    values = np.asarray(values, float)
    if len(values) == 0:
        return [None, None]
    seed = int.from_bytes(hashlib.sha256(key.encode()).digest()[:8], 'little')
    rng = np.random.default_rng(seed)
    # Resample complete trials (not control frames); reproducible across runs.
    means = values[rng.integers(0, len(values), (replicates, len(values)))].mean(axis=1)
    return [float(x) for x in np.percentile(means, [2.5, 97.5])]


def describe(values, direction=None, key=''):
    vals = np.asarray([v for v in values if finite(v)], float)
    if not len(vals):
        return dict(n=0, mean=None, std=None, median=None, q25=None, q75=None,
                    iqr=None, mean_bootstrap_95_ci=[None, None], worst=None, direction=direction)
    q25, q75 = np.percentile(vals, [25, 75])
    return dict(n=len(vals), mean=float(vals.mean()), std=float(vals.std(ddof=1)) if len(vals) > 1 else None,
                median=float(np.median(vals)), q25=float(q25), q75=float(q75), iqr=float(q75 - q25),
                mean_bootstrap_95_ci=bootstrap_mean_ci(vals, key),
                worst=float(vals.max() if direction == 'min' else vals.min()) if direction else None,
                minimum=float(vals.min()), maximum=float(vals.max()), direction=direction)


def holm(p_values):
    """Holm step-down adjusted p-values for the supplied, explicit family."""
    result = [None] * len(p_values)
    ordered = sorted((p, i) for i, p in enumerate(p_values) if finite(p))
    previous = 0.
    for rank, (p, idx) in enumerate(ordered):
        previous = max(previous, min(1., (len(ordered) - rank) * p))
        result[idx] = float(previous)
    return result


def paired_analysis(rows, baseline, comparison):
    # Full run identifiers, never positional zip; duplicate keys are an error.
    def index(config):
        values = {}
        for row in rows:
            if row.get('config_name') != config:
                continue
            key = tuple(row.get(k) for k in ('scenario', 'group', 'seed_id'))
            if None in key:
                raise ValueError(f'Incomplete paired key: {key}')
            if key in values:
                raise ValueError(f'Duplicate paired key for {config}: {key}')
            values[key] = row
        return values
    a, b = index(baseline), index(comparison)
    keys = sorted(set(a) & set(b), key=str)
    report = dict(baseline=baseline, comparison=comparison, status='available' if keys else 'not_available',
                  paired_keys=[list(k) for k in keys], missing_in_comparison=[list(k) for k in sorted(set(a) - set(b), key=str)],
                  missing_in_baseline=[list(k) for k in sorted(set(b) - set(a), key=str)], metrics={})
    for metric, direction in METRICS.items():
        eligible = [k for k in keys if finite(a[k].get(metric)) and finite(b[k].get(metric))]
        deltas = np.array([b[k][metric] - a[k][metric] for k in eligible])
        item = describe(deltas.tolist(), None, str((baseline, comparison, metric, keys)))
        item.update(paired_count=len(eligible), excluded_nonfinite_keys=[list(k) for k in keys if k not in eligible],
                    delta_definition='comparison - baseline', direction=direction,
                    conditional_on_both_arrived=(metric == 'arrival_s'))
        item['wilcoxon_two_sided_p'] = (1. if np.all(np.abs(deltas) <= 1e-12) else float(wilcoxon(deltas, alternative='two-sided', zero_method='wilcox').pvalue)) if len(deltas) else None
        ties = int(np.sum(np.abs(deltas) <= 1e-9))
        if direction:
            wins = int(np.sum(deltas < -1e-9 if direction == 'min' else deltas > 1e-9))
            item.update(wins=wins, ties=ties, losses=len(deltas) - wins - ties)
        else:
            item.update(wins=None, ties=ties, losses=None)
        report['metrics'][metric] = item
    adjusted = holm([r['wilcoxon_two_sided_p'] for r in report['metrics'].values()])
    for row, value in zip(report['metrics'].values(), adjusted):
        row['wilcoxon_holm_adjusted_p'] = value
    report['holm_family'] = 'all reported continuous metrics in this comparison and scenario/group stratum'
    report['safe_success_transitions'] = {f'{aa}->{bb}': sum(bool(a[k].get('safe_arrival')) == aa and bool(b[k].get('safe_arrival')) == bb for k in keys) for aa in (False, True) for bb in (False, True)}
    return report


def analyze(rows, baseline='58_baseline'):
    groups = sorted({(r.get('config_name'), r.get('group'), r.get('scenario')) for r in rows}, key=str)
    singles = []
    for config, group, scene in groups:
        subset = [r for r in rows if (r.get('config_name'), r.get('group'), r.get('scenario')) == (config, group, scene)]
        successes = sum(r.get('safe_arrival') is True for r in subset)
        singles.append(dict(config_name=config, group=group, scenario=scene, n=len(subset), safe_successes=successes,
             safe_success_rate=successes / len(subset), safe_success_wilson_95_ci=wilson_interval(successes, len(subset)),
             failures_or_invalid=len(subset) - successes,
             raw_slsqp_success_bases=sorted({r.get('raw_slsqp_success_basis', 'unspecified') for r in subset}),
             metrics={m: dict(describe([r.get(m) for r in subset], d, str((config, group, scene, m))),
                         missing_count=sum(not finite(r.get(m)) for r in subset),
                         successful_arrival_conditioned=(m == 'arrival_s')) for m, d in METRICS.items()}))
    configs = sorted({r.get('config_name') for r in rows}, key=str)
    comparisons = []
    for config in configs:
        if config == baseline:
            continue
        for group, scene in sorted({(r.get('group'), r.get('scenario')) for r in rows}, key=str):
            subset = [r for r in rows if r.get('group') == group and r.get('scenario') == scene]
            comparisons.append(dict(paired_analysis(subset, baseline, config), group=group, scenario=scene))
    return dict(schema_version=1, trials=len(rows), single_configuration=singles,
                paired_comparisons=comparisons, paired_status='available' if any(x['status'] == 'available' for x in comparisons) else 'not_available',
                notes=['All trial rows, including failures/timeouts/invalid data, remain in trial_metrics.csv/json.',
                       'arrival_s is conditional on physical arrival; missing/failed arrival is null and excluded counts are explicit.',
                       'time_penalized_s uses a fixed declared timeout for unsafe/failed/invalid trials; this is not survival analysis.',
                       'Bootstrap resamples whole trials with deterministic SHA256 seeds, 10000 replicates, percentile 95% CI.',
                       'std uses ddof=1; one observation has undefined std (null).',
                       'Tests are exploratory across scenes/metrics; Holm adjusts each paired comparison stratum metric family.',
                       'Ten seeds do not guarantee significance; stochastic timing effects remain.',
                       'Raw SLSQP success can be an explicit flag or status-zero proxy; source is retained per trial and stratum.',
                       'No old unpaired 58 runs are imported as a paired baseline.'])


def plot_statistics(rows, report, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    groups = report['single_configuration']
    if not groups:
        return
    fig, ax = plt.subplots(figsize=(max(8, len(groups) * 1.2), 4.5))
    labels = [f"{r['config_name']}\n{r['group']} / {r['scenario']}" for r in groups]
    rates = np.array([r['safe_success_rate'] for r in groups])
    cis = np.array([r['safe_success_wilson_95_ci'] for r in groups])
    ax.errorbar(np.arange(len(groups)), rates, yerr=np.maximum(0., np.array([rates - cis[:, 0], cis[:, 1] - rates])), fmt='o', capsize=5)
    ax.set_xticks(np.arange(len(groups)), labels, fontsize=8)
    ax.set(ylim=(-.02, 1.04), ylabel='Safe arrival rate (Wilson 95% CI)')
    ax.grid(axis='y', alpha=.2)
    fig.tight_layout(); fig.savefig(out / 'safe_arrival_wilson.png', dpi=180); plt.close(fig)
    selected = ['time_penalized_s', 'min_circle_gap_m', 'min_wall_gap_m', 'worker_p95_ms', 'posthoc_risk_integral', 'raw_slsqp_success_fraction']
    fig, axes = plt.subplots(2, 3, figsize=(15, 9))
    for ax, metric in zip(axes.flat, selected):
        vals = [[r[metric] for r in rows if (r.get('config_name'), r.get('group'), r.get('scenario')) == (g['config_name'], g['group'], g['scenario']) and finite(r.get(metric))] for g in groups]
        for i, vv in enumerate(vals):
            if vv:
                ax.boxplot([vv], positions=[i], widths=.5, showfliers=False)
                offset = np.linspace(-.12, .12, len(vv))
                ax.scatter(i + offset, vv, s=14, alpha=.7)
        ax.set_xticks(np.arange(len(groups)), labels, rotation=50, ha='right', fontsize=6)
        ax.set_title(metric); ax.grid(axis='y', alpha=.2)
    fig.suptitle('Trial-level distributions; all observed runs retained')
    fig.tight_layout(); fig.savefig(out / 'baseline_metrics_box_scatter.png', dpi=180); plt.close(fig)
    # Draw only genuine matched keys; no line joins unmatched or null points.
    for idx, comparison in enumerate(report['paired_comparisons']):
        if comparison['status'] != 'available':
            continue
        fig, axes = plt.subplots(1, 3, figsize=(12, 4))
        a = {tuple(r.get(k) for k in ('scenario', 'group', 'seed_id')): r for r in rows if r.get('config_name') == comparison['baseline']}
        b = {tuple(r.get(k) for k in ('scenario', 'group', 'seed_id')): r for r in rows if r.get('config_name') == comparison['comparison']}
        for ax, metric in zip(axes, selected[:3]):
            for key in comparison['paired_keys']:
                key = tuple(key)
                if finite(a[key].get(metric)) and finite(b[key].get(metric)):
                    ax.plot([0, 1], [a[key][metric], b[key][metric]], '-o', alpha=.5, markersize=3)
            ax.set_xticks([0, 1], [comparison['baseline'], comparison['comparison']], fontsize=7)
            ax.set_title(metric)
        fig.suptitle(f"Paired seeds: {comparison['group']} / {comparison['scenario']}")
        fig.tight_layout(); fig.savefig(out / f'paired_connect_{idx:02d}.png', dpi=180); plt.close(fig)


def write_outputs(rows, out, baseline='58_baseline'):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    report = analyze(rows, baseline)
    (out / 'trial_metrics.json').write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
    columns = ['config_name', 'group', 'scenario', 'seed_id', 'safe_arrival', 'successful_arrival', 'raw_slsqp_success_basis', 'raw_slsqp_sample_count', 'result_count', *METRICS]
    with (out / 'trial_metrics.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore')
        writer.writeheader(); writer.writerows(rows)
    (out / 'statistical_summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    flat = []
    for g in report['single_configuration']:
        for metric, values in g['metrics'].items():
            flat.append({k: g[k] for k in ('config_name', 'group', 'scenario', 'n', 'safe_successes', 'safe_success_rate')} | dict(metric=metric, **values))
    if flat:
        columns = list(flat[0])
        with (out / 'statistical_summary.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=columns); writer.writeheader(); writer.writerows(flat)
    plot_statistics(rows, report, out)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root', nargs='?', type=Path)
    p.add_argument('--rows', type=Path)
    p.add_argument('--output-dir', type=Path)
    p.add_argument('--baseline', default='58_baseline')
    a = p.parse_args()
    if a.rows:
        rows = json.loads(a.rows.read_text())
    elif a.root:
        rows = [json.loads(path.read_text()) for path in sorted(a.root.rglob('posthoc_metrics.json'))]
    else:
        p.error('ROOT or --rows required')
    if not isinstance(rows, list):
        p.error('--rows must contain a list')
    result = write_outputs(rows, a.output_dir or a.root or a.rows.parent, a.baseline)
    print(json.dumps({'trials': result['trials'], 'strata': len(result['single_configuration']), 'paired_status': result['paired_status']}))


if __name__ == '__main__':
    main()
