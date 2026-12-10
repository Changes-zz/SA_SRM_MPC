"""Build the unified report from the retained Exp 72 trials and figure evidence."""
import sys

sys.dont_write_bytecode = True

from collect_72 import ci, fmt, summary_lines, verify_gate
from prepare_72 import GROUPS, OUT, VARIANTS, load
from run_ablation_72 import owned_processes


SCOPES = (*GROUPS, 'all')
SCOPE_NAME = dict(nominal='Nominal', impaired='Impaired', all='Combined')
OUTCOMES = {
    'min_circle_gap_m': 'Cylinder gap (m)',
    'min_wall_gap_m': 'Wall gap (m)',
    'posthoc_risk_peak': 'Peak realized risk',
    'posthoc_risk_integral': 'Integrated realized risk',
    'arrival_s': 'Verified arrival (s)',
    'time_penalized_s': 'Penalized arrival (s)',
    'path_length_m': 'Path length (m)',
    'worker_p95_ms': 'Worker P95 (ms)',
}


def safety_counts(rows):
    return ', '.join(f"{v} {sum(r['safe_arrival'] for r in rows if r['config_name'] == v)}"
                     f"/{sum(r['config_name'] == v for r in rows)}" for v in VARIANTS)


def p_fmt(value):
    return '—' if value is None else f'{value:.5g}'


def comparisons(paired):
    lines = [
        '| Variant | Outcome | n | Median Δ | Mean Δ | Mean Δ bootstrap 95% CI | Wilcoxon p | Holm p | W/T/L |',
        '|---|---|---:|---:|---:|---|---:|---:|---:|',
    ]
    for pair in paired:
        for key, name in OUTCOMES.items():
            item = pair['metrics'][key]
            wins = '/'.join(str(item[k]) for k in ('wins', 'ties', 'losses'))
            lines.append(f"| {pair['comparison']} | {name} | {item['paired_count']} | {fmt(item['median'])} | "
                         f"{fmt(item['mean'])} | {ci(item['mean_bootstrap_95_ci'])} | "
                         f"{p_fmt(item['wilcoxon_two_sided_p'])} | {p_fmt(item['wilcoxon_holm_adjusted_p'])} | {wins} |")
    lines += ['', '| Variant | Adaptive unsafe → variant safe | Adaptive safe → variant unsafe | Both safe | Both unsafe |',
              '|---|---:|---:|---:|---:|']
    for pair in paired:
        transition = pair['safe_success_transitions']
        counts = ' | '.join(str(transition[k]) for k in ('False->True', 'True->False', 'True->True', 'False->False'))
        lines.append(f"| {pair['comparison']} | {counts} |")
    return lines


def findings(rows, paired):
    count = sum(item['wilcoxon_holm_adjusted_p'] is not None and item['wilcoxon_holm_adjusted_p'] < .05
                for pair in paired for item in pair['metrics'].values())
    corrected = [f"{pair['comparison']} / {name} (p={p_fmt(item['wilcoxon_holm_adjusted_p'])})"
                 for pair in paired for name, item in pair['metrics'].items()
                 if item['wilcoxon_holm_adjusted_p'] is not None and item['wilcoxon_holm_adjusted_p'] < .05]
    theta = next(pair['metrics'] for pair in paired if pair['comparison'] == 'theta5')
    arrival, gap = theta['arrival_s'], theta['min_circle_gap_m']
    no_srm = next(pair['metrics']['posthoc_risk_integral'] for pair in paired if pair['comparison'] == 'no_srm')
    result = ('No pooled continuous comparison met Holm-adjusted p < 0.05.'
              if count == 0 else 'Pooled continuous comparisons meeting Holm-adjusted p < 0.05 were '
              + ', '.join(corrected) + '.')
    return [f'Safe arrivals were {safety_counts(rows)}. {result}', '',
            f"Theta 5 minus adaptive had a matched median arrival delta of {fmt(arrival['median'])} s "
            f"across {arrival['paired_count']} verified arrival pairs and a matched median cylinder-gap "
            f"delta of {fmt(gap['median'])} m. The Holm-adjusted p-values were "
            f"{p_fmt(arrival['wilcoxon_holm_adjusted_p'])} and {p_fmt(gap['wilcoxon_holm_adjusted_p'])}, respectively. "
            f"No SRM minus adaptive had a matched median integrated-risk delta of {fmt(no_srm['median'])} loss s "
            f"with Holm-adjusted p = {p_fmt(no_srm['wilcoxon_holm_adjusted_p'])}."]


def exceptions(rows):
    flagged = [r for r in rows if not r['safe_arrival'] or r['outcome'] != 'goal_reached' or r['validity_errors']]
    lines = [
        f"{len(flagged)} attempts met the exception rule. "
        f"{sum(r['outcome'] == 'timed_out' for r in rows)} attempts timed out.", '',
        '| Trial | Outcome | Verified arrival | Circle / wall gap (m) | Arrival / penalty (s) | Reason |',
        '|---|---|---|---|---|---|',
    ]
    for r in flagged:
        reason = list(r['validity_errors'])
        if not r.get('successful_arrival'):
            reason.append('No verified arrival')
        for name, token in (('min_circle_gap_m', 'Cylinder'), ('min_wall_gap_m', 'Wall')):
            if r.get(name) is not None and r[name] < .02:
                reason.append(f'{token} gap below 0.02 m')
        circle, wall, arrival, penalty = (fmt(r.get(k)) for k in
            ('min_circle_gap_m', 'min_wall_gap_m', 'arrival_s', 'time_penalized_s'))
        lines.append(f"| {r['trial_id']} | {r['outcome']} | {'yes' if r.get('successful_arrival') else 'no'} | "
                     f"{circle} / {wall} | {arrival} / {penalty} | {', '.join(reason) or 'See trial audit'} |")
    return lines


def spotlights(group, figure):
    lines = [f"### {SCOPE_NAME[group]}", '',
             '| Scenario / seed | Variant | Safe | CPA target | CPA ROS (s) | Cylinder gap (m) | Peak risk | Path (m) |',
             '|---|---|---|---|---:|---:|---:|---:|']
    for cell in load(OUT / f'bifurcation_spotlights_{group}.json'):
        for variant, trial in cell['variants'].items():
            cpa = trial['cpa']
            lines.append(f"| {cell['scenario']} / {cell['seed_id']:02d} | {variant} | "
                         f"{'yes' if trial['safe_arrival'] else 'no'} | {cpa['target']} | "
                         f"{fmt(cpa['stamp_ros_s'], 6)} | {fmt(cpa['gap_m'])} | "
                         f"{fmt(trial['posthoc_risk_peak'])} | {fmt(trial['path_length_m'])} |")
    target = figure['truth_target']
    tail = figure['upper_quartile_spectral_mass']
    offset = figure['adaptive_cpa_ros_s'] - figure['decision_ros_s']
    no_plan = [t['trial_id'] for t in figure['trials'] if not t['accepted']]
    plan_status = (' Panel A also shows rejected proposals for ' + ', '.join(no_plan) + '.') if no_plan else ''
    if not figure['in_frozen_shortlist']:
        plan_status += (' The search used the full matched block because the frozen shortlist lacked a cell '
                        'in this safety tier with a logged adaptive decision in the requested window.')
    if not 1.5 <= offset <= 2:
        plan_status += ' The requested lead was 1.5–2.0 s and this was the closest available pre-CPA risk plan in the safety tier.'
    lines += ['', f"The figure uses {figure['scenario']}/{figure['seed_id']:02d} with "
              f"{figure['safe_count']}/4 safe arrivals and {figure['gap_spread_m']:.3f} m spread in closest cylinder "
              f"clearance. The adaptive decision was at ROS {figure['decision_ros_s']:.3f} s, "
              f"{offset:.2f} s before its CPA. The critical horizon step was {figure['critical_horizon_s']:.1f} s "
              f"for truth cylinder {target}, with logged theta {figure['adaptive_theta_at_critical_step']:.3f}. "
              f"The upper loss quartile receives {tail['adaptive']:.1%} of the adaptive weight, "
              f"compared with {tail['theta0']:.1%} at theta 0 and {tail['theta5']:.1%} at theta 5. "
              f"The closest spatial track match was {figure['track_to_truth_at_plan_origin_m']:.3f} m from the "
              f"truth position at horizon origin.{plan_status}", '',
              f"[Full {group} spotlight and per-target timestamps](bifurcation_spotlights_{group}.json)", '']
    return lines


def main():
    gate = verify_gate()['integrity']
    rows = {scope: load(OUT / f'canonical_rows_{scope}.json') for scope in SCOPES}
    paired = {scope: load(OUT / f'stats_{scope}/pooled_paired_comparisons.json') for scope in SCOPES}
    figures = load(OUT / 'figures/figure_manifest.json')['figures']
    cpa_gap = {g: figures['fig3_cpa_aligned_curves.png']['cpa_medians_in_panel_order'][g]['adaptive'][0]
               for g in GROUPS}
    assert len(rows['all']) == 96 and rows['all'] == rows['nominal'] + rows['impaired']
    cleanups = {g: load(OUT / f'cleanup_{g}.json') for g in GROUPS}
    receipts = {g: sum(bool(s.strip()) for s in (OUT / f'trial_execution_{g}.jsonl').read_text().splitlines())
                for g in GROUPS}
    valid = {g: sum(not r['validity_errors'] for r in rows[g]) for g in GROUPS}
    orphans = {g: len(cleanups[g]['remaining_owned_children']) for g in GROUPS}
    current = owned_processes()
    total_safe = sum(r['safe_arrival'] for r in rows['all'])
    lines = [
        '# Exp 72 | Matched SA-SRM ablation', '',
        f'The frozen design retained {len(rows["all"])} Gazebo trials across 24 matched cells. '
        f'{total_safe}/96 trials satisfied the frozen safe-arrival rule. '
        f'Nominal safe arrivals were {safety_counts(rows["nominal"])}. '
        f'Impaired safe arrivals were {safety_counts(rows["impaired"])}. '
        f'Combined safe arrivals were {safety_counts(rows["all"])}.', '',
        '## Design and integrity', '',
        'Each block crossed four predeclared seeds with crossing, dual and mixed scenes. All four variants shared the '
        'Exp 71 engineering configuration, scene seed and matched inputs within each cell. Adaptive continuously maps '
        'forecast uncertainty to theta, Theta 0 uses uniform spectral weights, Theta 5 uses fixed upper-tail weighting, '
        'and No SRM sets the risk objective coefficient to zero while retaining chance constraints. '
        'The impaired condition combines Gaussian measurement noise with standard deviation 0.01 m and a 0.05 s '
        'simulation-time delay. The comparison estimates their joint effect in this design.', '',
        f"The post-run gate checked {gate['protected_entries']} protected mainline hashes and "
        f"{gate['exp71_source_entries']} Exp 71 source hashes within {gate['exp71_frozen_entries']} total "
        f"Exp 71 freeze entries. Frozen Exp 67 inputs passed as well. The receipts contained "
        f"{receipts['nominal']}/48 nominal and {receipts['impaired']}/48 impaired attempts in manifest order, "
        f"with {valid['nominal'] + valid['impaired']}/96 valid traces, truth and post-hoc output records. "
        f"Cleanup recorded {orphans['nominal']} nominal and {orphans['impaired']} impaired residual experiment-owned "
        f'Gazebo/ROS processes. The final process check found {len(current)}.', '',
        'Runs were serial in the predeclared variant order, leaving possible run-position effects. Every receipt is '
        'retained. The worker derives its Monte Carlo seed from the shared sampling seed plus the runtime plan ID. '
        'The preflight smoke matched the draws at a fixed decision. The closed-loop trajectories can produce '
        'different request sequences. The Exp 67 risk seed field is preserved as manifest metadata.', '',
        '[Preflight audit](preflight_passed.json) · [Nominal receipts](trial_execution_nominal.jsonl) · '
        '[Impaired receipts](trial_execution_impaired.jsonl) · [Nominal cleanup](cleanup_nominal.json) · '
        '[Impaired cleanup](cleanup_impaired.json) · [All canonical rows](canonical_rows_all.json)', '',
        '## Statistics', '',
        'The summary tables show trial medians except for Wilson 95% safety intervals, cylinder-gap quartiles and '
        'minimum, and summed status counts. Safe arrival requires a goal event, a terminal error of at most 0.10 m, '
        'complete support and continuous cylinder and wall clearances of at least 0.02 m. Verified arrival includes '
        'physical arrivals that breached clearance. Penalized time assigns unsafe or unsuccessful trials the fixed '
        '90 s penalty. Realized risk uses the frozen truth-based loss integrated over the observed execution window. '
        'Its integral can grow with exposure time.', '',
        'Paired deltas are comparison minus adaptive. The frozen Exp 67 analysis uses the two-sided Wilcoxon test and '
        '10,000 bootstrap resamples of matched deltas for the mean CI. Each comparison and scope has its own Holm '
        'family across the frozen continuous metrics. The bootstrap intervals are pointwise. W/T/L counts follow the '
        'metric direction for the comparison variant. Arrival-time tests use pairs with two verified physical '
        'arrivals. Safety transitions are matched counts, with marginal Wilson intervals shown in the summary. '
        'The detail CSVs include the full continuous metric families and scenario-level tests. The small per-scenario '
        'samples can trigger the frozen SciPy Wilcoxon normal-approximation warning when deltas include zeros.', '',
    ]
    for scope in SCOPES:
        lines += [f'### {SCOPE_NAME[scope]} | {len(rows[scope])} trials, {len(rows[scope]) // 4} matched cells', '',
                  *findings(rows[scope], paired[scope]), '', *summary_lines(rows[scope]), '',
                  *comparisons(paired[scope]), '',
                  f'[Full paired tables, including scenario tests](stats_{scope}/paired_statistical_summary.csv) · '
                  f'[Full frozen stratified summary](stats_{scope}/statistical_summary.json) · '
                  f'[Pooled matched tests and excluded keys](stats_{scope}/pooled_paired_comparisons.json)', '']
    lines += [
        '## Unsafe arrivals, timeouts and execution exceptions', '',
        *exceptions(rows['all']), '',
        '## Bifurcation spotlights', '',
        'The supplied spotlights rank valid cells with at least three safe variants by cylinder-gap spread, then '
        'peak-risk spread. The mechanism figures prioritize all-four-safe cells with an accepted, logged adaptive '
        'theta 1.5–2.0 s before CPA. They use the frozen shortlist when it has an eligible cell in that safety tier '
        'and apply the same separation ranking in the full block if needed. Each example illustrates a divergence '
        'in closed-loop response. The selected divergence '
        'is an outcome-conditioned example, so aggregate conclusions come from the full matched blocks.', '',
        *spotlights('nominal', figures['fig4_decision_keyframe_breakdown.png']),
        *spotlights('impaired', figures['fig4b_decision_keyframe_impaired.png']),
        '## Figures', '',
        '1. **Engineering upgrade.** Safe arrivals rose from 10/14 to 13/14 on the nominal historical pairs and '
        'from 1/4 to 3/4 on the hard impaired historical pairs. Above-floor and breached-floor status 8 counts '
        'fell from 147 to 32 and 1174 to 73, respectively. Exp 71 worker P95 stayed below 80 ms across 18/18 '
        'pairs. Exp 71 applied its fixes together. [Figure 1](figures/fig1_engineering_upgrade_67_vs_71.png)',
        '2. **Ablation distributions.** The two conditions show where the same matched scenarios produce different '
        'clearance or risk, and the safe-arrival counts put any arrival-time advantage in context. Gray connectors '
        'preserve individual pairings. [Figure 2](figures/fig2_ablation_summary_96trials.png)',
        '3. **CPA-aligned encounters.** Each trial is centered on its own exact continuous cylinder CPA. Lines and '
        'bands give the median and IQR at each supported time. The adaptive median cylinder gap at CPA was '
        f"{fmt(cpa_gap['nominal'])} m nominal and {fmt(cpa_gap['impaired'])} m impaired. "
        'Coverage can shrink near either end of the window. '
        'The manifest includes support counts at every plotted time. [Figure 3](figures/fig3_cpa_aligned_curves.png)',
        '4. **Decision anatomy.** Logged horizons show the plans available around the decision, and the discrete '
        'weight curves show how adaptive theta changes the weight assigned to high-loss samples. Realized gap '
        'and risk follow the executed motion and supported ground truth. [Figure 4 nominal]'
        '(figures/fig4_decision_keyframe_breakdown.png) · [Figure 4b impaired]'
        '(figures/fig4b_decision_keyframe_impaired.png)', '',
        '[Figure provenance, source hashes and exact ROS timestamps](figures/figure_manifest.json)', '',
        '## Interpretation and limits', '',
        'The complete matched lattice supports direct comparison of the four frozen configurations. Twelve cells '
        'per condition limit Holm-corrected power, and the per-scenario estimates are especially coarse. The '
        'combined scope weights both conditions equally and treats each scenario/condition/seed cell as a sampled '
        'pair in the frozen inference. Seeds recur across conditions, while the cell bootstrap treats sampled '
        'pairs as independent. The combined results are exploratory. A '
        'non-significant comparison leaves the magnitude and direction uncertain.', '',
        'The plotted post-hoc loss is one fixed proxy based on the executed robot and ground-truth cylinders. '
        'Wall clearance contributes to safe-arrival classification. CPA alignment removes absolute encounter '
        'timing, and the time-varying bands describe observed heterogeneity. The keyframe uses a spatial match '
        'between a perception track and a truth cylinder. It illustrates the weighting mechanism at an observed '
        'decision and cannot establish an isolated causal chain from theta to clearance.', '',
        'Exp 71 recorded upstream perception breaches in mixed/00 nominal and dual/02 impaired. Its report '
        'documents those episodes and the bundled engineering upgrade independently of the Exp 72 treatment '
        'comparisons. The historical impaired suite is a selected hard suite. Its rates describe those 4 pairs. '
        '[Exp 71 report](../71_isolated_engineering_fixes_20261205/REPORT.md)', '',
    ]
    (OUT / 'REPORT_FINAL.md').write_text('\n'.join(lines))
    print(f"Report written with {valid['nominal'] + valid['impaired']}/96 valid traces and {total_safe}/96 safe arrivals.")
    return int(sum(valid.values()) != 96 or any(orphans.values()) or bool(current))


if __name__ == '__main__':
    raise SystemExit(main())
