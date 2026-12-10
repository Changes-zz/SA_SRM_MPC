from pathlib import Path
import csv
import hashlib
import json
import math
import os
import statistics
import subprocess
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image

P = Path(__file__).resolve().parent
ROOT = P.parents[1]
R6 = ROOT / 'results/85_triple_ratio_and_bubble_tuning'
sys.path.insert(0, str(ROOT / 'results/73_horizon_comparison_v2_20261206'))
from posthoc_metrics import read_jsonl

rows = json.loads((P / 'trial_metrics.json').read_text())
executions = [json.loads(x) for x in (P / 'execution.jsonl').read_text().splitlines() if x.strip()]
winners = json.loads((P / 'selection.json').read_text())['winners']
champion_info = json.loads((P / 'champion.json').read_text())
champion = champion_info['champion']
names = [e['variant'] for e in json.loads((P / 'preflight.json').read_text())]

def pick_8cell(rr, v, s, c):
    return next((r for r in rr if r['variant'] == v and r['scenario'] == s and r['condition'] == c), None)

def trace_odom(base, r):
    d = base / 'trials' / r['attempt']
    rec, _ = read_jsonl(d / 'recording.jsonl')
    m = json.loads((d / 'posthoc_metrics.json').read_text())
    start = m['first_request_ros']
    return [x for x in rec if x.get('type') == 'odom' and x['stamp'] >= start and (m['goal_stamp_ros'] is None or x['stamp'] <= m['goal_stamp_ros'])]

# 1. Full 8-cell summary for Part B winners
summary_8cell = []
for v in winners:
    rr = [r for r in rows if r['variant'] == v and r['condition'] in ('nominal', 'impaired')]
    cr = [r for r in rr if r['scenario'] == 'crossing']
    du = [r for r in rr if r['scenario'] == 'dual']
    summary_8cell.append({
        'variant': v,
        'safe_count': sum(r['safe_arrival'] is True for r in rr),
        'runs': len(rr),
        'mean_arrival_s': statistics.mean(r['arrival_s'] for r in rr if r['arrival_s'] is not None),
        'max_arrival_s': max(r['arrival_s'] for r in rr if r['arrival_s'] is not None),
        'worst_circle_gap_m': min(r['min_circle_gap_m'] for r in rr),
        'mean_circle_gap_m': statistics.mean(r['min_circle_gap_m'] for r in rr),
        'worst_wall_gap_m': min(r['min_wall_gap_m'] for r in rr),
        'mean_crossing_left_yaw_deg': statistics.mean(r['max_left_yaw_excursion_deg'] for r in cr),
        'mean_crossing_min_speed_mps': statistics.mean(r['min_speed_before_cross_mps'] for r in cr),
        'dual_nominal_s': next((r['arrival_s'] for r in du if r['condition'] == 'nominal'), None),
        'dual_impaired_s': next((r['arrival_s'] for r in du if r['condition'] == 'impaired'), None),
        'mean_slsqp': statistics.mean(r['raw_slsqp_success_fraction'] for r in rr),
        'mean_worker_p95_ms': statistics.mean(r['worker_p95_ms'] for r in rr),
        'mean_risk_integral': statistics.mean(r['posthoc_risk_integral'] for r in rr),
        'mean_low_speed_s': statistics.mean(r['low_speed_duration_s'] for r in rr),
    })

with (P / 'part_b_8cell_summary.csv').open('w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(summary_8cell[0]))
    w.writeheader()
    w.writerows(summary_8cell)

# 2. Multi-seed summary for the champion across all 4 scenarios (1 nominal + 4 impaired seeds = 5/scene = 20 total)
ms_rows = [r for r in rows if r['variant'] == champion]
ms_by_scene = []
for s in ('crossing', 'dual', 'mixed', 'occlusion'):
    rr = [r for r in ms_rows if r['scenario'] == s]
    ms_by_scene.append({
        'scenario': s,
        'runs': len(rr),
        'safe_count': sum(r['safe_arrival'] is True for r in rr),
        'seeds': ','.join(str(r['scan_seed']) + ('(nom)' if r['condition'] == 'nominal' else '') for r in rr),
        'min_circle_gap_worst_m': min(r['min_circle_gap_m'] for r in rr),
        'min_circle_gap_mean_m': statistics.mean(r['min_circle_gap_m'] for r in rr),
        'min_wall_gap_worst_m': min(r['min_wall_gap_m'] for r in rr),
        'arrival_mean_s': statistics.mean(r['arrival_s'] for r in rr),
        'arrival_max_s': max(r['arrival_s'] for r in rr),
        'slsqp_min': min(r['raw_slsqp_success_fraction'] for r in rr),
        'p95_max_ms': max(r['worker_p95_ms'] for r in rr),
        'left_yaw_max_deg': max((r['max_left_yaw_excursion_deg'] for r in rr if r['max_left_yaw_excursion_deg'] is not None), default=None),
        'rear_pass_count': sum((r['cross_side'] == 'rear' or r['cpa_side'] == 'rear') for r in rr) if s == 'crossing' else None,
    })

with (P / 'multiseed_summary.csv').open('w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(ms_by_scene[0]))
    w.writeheader()
    w.writerows(ms_by_scene)

# 3. Figures
(P / 'figures').mkdir(exist_ok=True)

# Fig 1: Neighborhood crossing impaired comparison (trajectory, speed vs y, yaw vs y)
fig, ax = plt.subplots(1, 3, figsize=(18, 5.5), layout='constrained')
for n in names:
    r = pick_8cell(rows, n, 'crossing', 'impaired')
    if not r:
        continue
    od = trace_odom(P, r)
    xy = np.array([x['position'][:2] for x in od])
    yaw = np.array([math.degrees(math.atan2(math.sin(x['yaw'] - math.pi / 2), math.cos(x['yaw'] - math.pi / 2))) for x in od])
    yaw[np.r_[False, np.abs(np.diff(yaw)) > 180]] = np.nan
    speed = [math.hypot(*x['velocity'][:2]) for x in od]
    lw = 2.4 if n == champion else 1.6
    ax[0].plot(xy[:, 0], xy[:, 1], label=f"{n} (gap {r['min_circle_gap_m']:.3f}m)", linewidth=lw)
    ax[1].plot(xy[:, 1], speed, linewidth=lw)
    ax[2].plot(xy[:, 1], yaw, linewidth=lw)
ax[0].set(xlabel='x (m)', ylabel='y (m)', title='Trajectory (Crossing impaired)')
ax[1].set(xlabel='y (m)', ylabel='Speed (m/s)', title='Speed profile')
ax[2].set(xlabel='y (m)', ylabel='Yaw relative to north (deg)', title='Heading excursion')
for a in ax:
    a.grid(alpha=0.25)
ax[0].legend(fontsize=8)
fig.suptitle('Round 7 Neighborhood Refinement — Crossing (impaired seed 4401)')
fig.savefig(P / 'figures/neighborhood_crossing_comparison.png', dpi=150)
plt.close(fig)

# Fig 2: Neighborhood dual nominal + Part B clearance vs arrival trade-off
fig, ax = plt.subplots(1, 2, figsize=(13, 5.5), layout='constrained')
for n in names:
    r = pick_8cell(rows, n, 'dual', 'nominal')
    if not r:
        continue
    od = trace_odom(P, r)
    xy = np.array([x['position'][:2] for x in od])
    ax[0].plot(xy[:, 0], xy[:, 1], label=f"{n} ({r['arrival_s']:.1f}s, gap {r['min_circle_gap_m']:.3f}m)")
ax[0].scatter([0], [4], marker='*', c='black', s=80)
ax[0].set_aspect('equal')
ax[0].grid(alpha=0.25)
ax[0].set(xlabel='x (m)', ylabel='y (m)', title='Dual nominal trajectory')
ax[0].legend(fontsize=8)

for s8 in summary_8cell:
    ax[1].scatter(s8['mean_arrival_s'], s8['worst_circle_gap_m'], s=220, label=f"{s8['variant']} ({s8['safe_count']}/8)")
    ax[1].annotate(s8['variant'], (s8['mean_arrival_s'], s8['worst_circle_gap_m']), textcoords='offset points', xytext=(6, 6), fontsize=8)
ax[1].axhline(0.35, color='green', linestyle='--', alpha=0.6, label='0.35 m target')
ax[1].grid(alpha=0.25)
ax[1].set(xlabel='8-cell mean arrival (s)', ylabel='8-cell worst cylinder gap (m)', title='Part B 8-cell Clearance vs Speed')
ax[1].legend(fontsize=8)
fig.savefig(P / 'figures/neighborhood_dual_and_8cell_tradeoff.png', dpi=150)
plt.close(fig)

# Fig 3: Champion multi-seed robustness across all 4 scenarios (20 runs)
fig, ax = plt.subplots(1, 2, figsize=(13, 5.2), layout='constrained')
scenes = ('crossing', 'dual', 'mixed', 'occlusion')
for idx, s in enumerate(scenes):
    rr = [r for r in ms_rows if r['scenario'] == s]
    gaps = [r['min_circle_gap_m'] for r in rr]
    arrs = [r['arrival_s'] for r in rr]
    ax[0].scatter([idx] * len(gaps), gaps, s=70, alpha=0.85, label=s if idx == 0 else None)
    ax[1].scatter([idx] * len(arrs), arrs, s=70, alpha=0.85)
ax[0].axhline(0.318, color='gray', linestyle=':', alpha=0.7, label='R6 AB1 worst (0.318 m)')
ax[0].axhline(0.35, color='green', linestyle='--', alpha=0.6, label='0.35 m target')
ax[0].set(xticks=range(4), xticklabels=scenes, ylabel='Min cylinder gap (m)', title=f'{champion}: Cylinder clearance across 5 seeds/scene')
ax[1].set(xticks=range(4), xticklabels=scenes, ylabel='Arrival time (s)', title=f'{champion}: Arrival time across 5 seeds/scene')
for a in ax:
    a.grid(alpha=0.25)
ax[0].legend(fontsize=8)
fig.savefig(P / 'figures/champion_multiseed_robustness.png', dpi=150)
plt.close(fig)

# 4. Verification checks
post = subprocess.check_output(['git', 'diff', '--binary'], cwd=ROOT)
(P / 'post_run_tracked.diff').write_bytes(post)
pre = (P / 'pre_run_tracked.diff').read_bytes()
checks = []
holds = []
for r in rows:
    d = P / 'trials' / r['attempt']
    files = ['controller.jsonl', 'recording.jsonl', 'posthoc_metrics.json', 'trial.json', 'outcome.json', 'launch.log', 'recorder.log']
    checks.append({
        'attempt': r['attempt'],
        'active_rtf': r['active_rtf'],
        'runner_exit': r['runner_exit'],
        'logs_complete': all((d / f).is_file() and (d / f).stat().st_size for f in files),
        'trajectory_complete': r['valid_trajectory'],
        'truth_complete': r['valid_truth'],
        'risk_complete': r['valid_risk'],
    })
    if r['scenario'] == 'occlusion':
        h = json.loads((d / 'posthoc_hold_metrics.json').read_text())
        dur = h['execution_end_ros'] - h['goal_stamp_ros'] if h.get('execution_end_ros') is not None and h.get('goal_stamp_ros') is not None else None
        holds.append({
            'attempt': r['attempt'],
            'audited_post_goal_seconds': dur,
            'complete': bool(h['validity']['trajectory_complete'] and h['validity']['truth_complete'] and dur is not None and dur >= 7.75),
        })

pg = subprocess.run(['pgrep', '-a', 'gzserver|gzclient|safe_mpc_controller|obstacle_extractor'], capture_output=True, text=True)
residual = pg.stdout.splitlines()
expected = 18 + 5 * len(winners) + 12
complete = len(rows) == expected and len({(r['variant'], r['scenario'], r['condition']) for r in rows}) == expected
images = {}
for image_path in (P / 'figures').glob('*.png'):
    try:
        with Image.open(image_path) as im:
            im.verify()
        images[image_path.name] = True
    except Exception:
        images[image_path.name] = False

v = {
    'images_decodable': images,
    'all_evaluators_success': all(e.get('evaluate_exit') == 0 and e.get('posthoc_exit') == 0 for e in executions if e['runner_exit'] == 0 or e['controller_request_seen']),
    'completed_encounters': len(rows),
    'expected_encounters': expected,
    'all_completed': complete and all(r['runner_exit'] == 0 for r in rows),
    'all_rtf_at_least_098': complete and all(r['active_rtf'] is not None and r['active_rtf'] >= 0.98 for r in rows),
    'all_logs_and_truth_complete': complete and all(all(x[k] for k in ('logs_complete', 'trajectory_complete', 'truth_complete', 'risk_complete')) for x in checks),
    'occlusion_hold_audits': holds,
    'all_occlusion_holds_complete': len(holds) == 2 * len(winners) + 3 and all(h['complete'] for h in holds),
    'trials': checks,
    'tracked_diff_byte_identical': pre == post,
    'pre_diff_sha256': hashlib.sha256(pre).hexdigest(),
    'post_diff_sha256': hashlib.sha256(post).hexdigest(),
    'zero_residual_matching_processes': not residual,
    'residual_matching_processes': residual,
}
(P / 'verification.json').write_text(json.dumps(v, indent=2) + '\n')

# 5. REPORT.md
pa = list(csv.DictReader((P / 'part_a_summary.csv').open()))
lines = [
    '# Round 7: AB1 Neighborhood Refinement & Multi-Seed Robustness',
    '',
    'All trials ran headless at `RTF ≈ 1.0` in standard `scene1` (`v_max = 0.28 m/s`, `T = 2.0 s`, `N = 20`, `dt = 0.10 s`).',
    '',
    '## Part A: Neighborhood Gate (3 cells/variant: `crossing` nominal+impaired, `dual` nominal)',
    '',
    '| Variant | Safe / 3 | Mean crossing yaw (°) | Crossing min speed (m/s) | Crossing arrival (s) | Dual nominal (s) | Worst cylinder gap (m) | Mean P95 (ms) | Eligible |',
    '|---|---:|---:|---:|---:|---:|---:|---:|---|',
]
for d in pa:
    lines.append(
        f"| {d['variant']} | {d['safe_count']}/3 | {float(d['mean_crossing_left_yaw_deg']):.2f} | "
        f"{float(d['mean_crossing_min_speed_mps']):.3f} | {float(d['mean_crossing_arrival_s']):.2f} | "
        f"{float(d['dual_nominal_arrival_s']):.2f} | {float(d['worst_circle_gap_m']):.3f} | "
        f"{float(d['mean_worker_p95_ms']):.1f} | {d['eligible']} |"
    )

lines += [
    '',
    f"Selected for Part B 8/8 cross-scene validation: {', '.join(winners)}.",
    '',
    '## Part B: Full 8-Cell Cross-Scene Validation',
    '',
    '| Variant | Safe / 8 | Mean arrival (s) | Max arrival (s) | Worst cylinder gap (m) | Mean cylinder gap (m) | Worst wall gap (m) | Mean crossing yaw (°) | Dual nom / imp (s) | Mean SLSQP | Mean P95 (ms) | Mean risk integral |',
    '|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|',
]
for s8 in summary_8cell:
    lines.append(
        f"| {s8['variant']} | {s8['safe_count']}/{s8['runs']} | {s8['mean_arrival_s']:.2f} | {s8['max_arrival_s']:.2f} | "
        f"{s8['worst_circle_gap_m']:.3f} | {s8['mean_circle_gap_m']:.3f} | {s8['worst_wall_gap_m']:.3f} | "
        f"{s8['mean_crossing_left_yaw_deg']:.2f} | {s8['dual_nominal_s']:.2f} / {s8['dual_impaired_s']:.2f} | "
        f"{s8['mean_slsqp']:.4f} | {s8['mean_worker_p95_ms']:.1f} | {s8['mean_risk_integral']:.2f} |"
    )

lines += [
    '',
    f"## Part C: Multi-Seed Robustness Verification (`{champion}`, 5 runs/scenario = 20 runs total)",
    '',
    '| Scenario | Safe / 5 | Seeds (incl. nominal) | Worst cylinder gap (m) | Mean cylinder gap (m) | Worst wall gap (m) | Mean arrival (s) | Max arrival (s) | Min SLSQP | Max P95 (ms) |',
    '|---|---:|---|---:|---:|---:|---:|---:|---:|---:|',
]
for ms in ms_by_scene:
    lines.append(
        f"| {ms['scenario']} | {ms['safe_count']}/{ms['runs']} | {ms['seeds']} | {ms['min_circle_gap_worst_m']:.3f} | "
        f"{ms['min_circle_gap_mean_m']:.3f} | {ms['min_wall_gap_worst_m']:.3f} | {ms['arrival_mean_s']:.2f} | "
        f"{ms['arrival_max_s']:.2f} | {ms['slsqp_min']:.4f} | {ms['p95_max_ms']:.1f} |"
    )

total_ms_safe = sum(m['safe_count'] for m in ms_by_scene)
total_ms_runs = sum(m['runs'] for m in ms_by_scene)
lines += [
    '',
    f"**Multi-seed summary for `{champion}`**: **{total_ms_safe}/{total_ms_runs}** safe arrivals across 4 scenarios × 5 conditions (nominal + 4 impaired seeds each), overall worst cylinder gap **{min(m['min_circle_gap_worst_m'] for m in ms_by_scene):.3f} m**, worst wall gap **{min(m['min_wall_gap_worst_m'] for m in ms_by_scene):.3f} m**, slowest arrival **{max(m['arrival_max_s'] for m in ms_by_scene):.2f} s**.",
    '',
    'Recommended MPC root:',
    '',
    '```bash',
    f'export SA_VIEW_MPC_ROOT="{P / "mpc_roots" / champion}"',
    '```',
]
(P / 'REPORT.md').write_text('\n'.join(lines) + '\n')
print('FINISH_OK', 'champion=', champion, 'expected=', expected, 'actual=', len(rows))
