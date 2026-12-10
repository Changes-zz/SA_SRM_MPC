"""Render the five Exp 72 advisor figures from audited, executed trajectories."""
import csv
import os
from pathlib import Path
import sys

sys.dont_write_bytecode = True
os.environ.setdefault('MPLCONFIGDIR', str(Path(__file__).resolve().parent / 'mpl'))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Rectangle
from matplotlib.ticker import PercentFormatter
import numpy as np
import yaml

from collect_72 import cells, stats
from prepare_72 import EXP67, EXP71, GROUPS, OUT, ROOT, VARIANTS, load, save, sha
import posthoc_metrics as ph
from risk.spectral_risk import spectral_weights


FIGURES = OUT / 'figures'
MAP = ROOT / 'sa_srm_mpc_gazebo/maps/scene1.txt'
COLORS = dict(zip(VARIANTS, ('#0072B2', '#D55E00', '#009E73', '#CC79A7')))
LABELS = dict(zip(VARIANTS, ('Adaptive', 'Theta 0', 'Theta 5', 'No SRM')))
LINESTYLES = dict(zip(VARIANTS, ('-', '--', '-.', ':')))
ALIGNED = np.arange(-160, 81) * ph.GRID_DT
SAFETY = .02
HISTORICAL = {'crossing_seed03_nominal', 'dual_seed02_nominal',
              'dual_seed06_nominal', 'mixed_seed08_nominal'}
RESIDUAL = {'mixed_seed00_nominal', 'dual_seed02_impaired'}
COLUMNS = ('Nearest cylinder gap (m)', 'Realized risk (loss)', 'Executed speed (m/s)')
STYLE = {
    'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.titlesize': 11,
    'axes.titleweight': 'bold', 'axes.spines.top': False, 'axes.spines.right': False,
    'axes.axisbelow': True, 'axes.grid': True, 'axes.grid.axis': 'y',
    'grid.color': '#e5e7eb', 'grid.linewidth': .65, 'legend.frameon': False,
    'figure.facecolor': 'white', 'savefig.dpi': 300,
}
SOURCE_HASHES = {}


def source(path):
    path = Path(path).resolve()
    key = str(path.relative_to(ROOT))
    if key not in SOURCE_HASHES:
        SOURCE_HASHES[key] = sha(path)
    return key


def csv_rows(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def handles():
    return [Line2D([], [], color=COLORS[v], linestyle=LINESTYLES[v], label=LABELS[v])
            for v in VARIANTS]


def heading(fig, title, subtitle):
    fig.suptitle(title + '\n' + subtitle, fontweight='bold', fontsize=14)


def write(fig, name):
    fig.savefig(FIGURES / name)
    plt.close(fig)
    return name


def clearance_line(ax):
    ax.axhline(SAFETY, color='#6b7280', linestyle='--', linewidth=.95, zorder=1)


def rate_point(ax, x, successes, count, color, marker='o'):
    rate = successes / count
    lo, hi = stats.wilson_interval(successes, count)
    ax.errorbar(x, rate, yerr=[[max(0, rate - lo)], [max(0, hi - rate)]],
                color=color, marker=marker, capsize=4, linewidth=1.3)
    ax.annotate(f'{successes}/{count}', (x, rate), xytext=(0, 9), textcoords='offset points',
                ha='center', fontsize=9, color=color,
                bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': .45})


def engineering():
    paired_path = EXP71 / 'paired_comparison_vs_67_69.csv'
    metrics_path = EXP71 / 'trial_metrics.csv'
    rows = csv_rows(paired_path)
    metrics = {r['trial_id']: r for r in csv_rows(metrics_path)}
    assert len(rows) == len(metrics) == 18
    title = 'Engineering upgrade on the 18 historical pairs'
    subtitle = 'Exp 67 nominal and Exp 69 hard impaired compared with Exp 71'
    fig, axes = plt.subplots(2, 2, figsize=(11.7, 8.6), layout='constrained')
    heading(fig, title, subtitle)
    ax, status, gap, worker = axes.flat
    colors = ('#596579', '#0072B2')
    for x, group in enumerate(GROUPS):
        subset = [r for r in rows if r['group'] == group]
        for side, offset, color in zip(('reference', 'exp71'), (-.16, .16), colors):
            rate_point(ax, x + offset, sum(r[f'{side}_safe_arrival'] == 'True' for r in subset),
                       len(subset), color, 'o' if side == 'reference' else 's')
    ax.set(xticks=[0, 1], xticklabels=['Nominal', 'Hard impaired'], ylim=(0, 1.12),
           title='A   Safe arrivals with Wilson 95% intervals')
    ax.yaxis.set_major_formatter(PercentFormatter(1))
    ax.legend([Line2D([], [], marker=m, color=c, linestyle='none') for m, c in zip(('o', 's'), colors)],
              ['Exp 67 / 69', 'Exp 71'], loc='lower left')
    for side, offset, color in zip(('reference', 'exp71'), (-.18, .18), colors):
        counts = [sum(int(r[f'{side}_status8_{floor}']) for r in rows)
                  for floor in ('above_floor', 'breached')]
        bars = status.bar(np.arange(2) + offset, counts, width=.32, color=color)
        status.bar_label(bars, padding=3)
    status.set(yscale='log', ylim=(15, 2200), xticks=[0, 1], xticklabels=['Above floor', 'Breached floor'],
               ylabel='Final status 8 count (log scale)', title='B   SLSQP status 8 by floor screen')
    clearance_line(gap)
    worker.axhline(85, color='#6b7280', linestyle='--', linewidth=.95, label='85 ms limit')
    for row in rows:
        trial = row['trial_id']
        style = {'color': '#8993a2', 'alpha': .55, 'marker': 'o', 'ms': 3, 'lw': .85, 'zorder': 2}
        if trial in HISTORICAL:
            style.update(color='#009E73', alpha=.95, ms=4, lw=1.4, zorder=3)
        if trial in RESIDUAL:
            style.update(color='#D55E00', alpha=1, marker='D', ms=4, lw=1.6, zorder=4)
        gap.plot([0, 1], [float(row[f'{s}_min_circle_gap_m']) for s in ('reference', 'exp71')], **style)
        worker.plot([0, 1], [float(row['reference_worker_p95_ms']),
                            float(metrics[trial]['worker_p95_ms'])],
                    color='#596579', alpha=.6, marker='o', ms=3, lw=.9)
    gap.legend([Line2D([], [], color='#009E73'), Line2D([], [], color='#D55E00', marker='D'),
                Line2D([], [], color='#6b7280', linestyle='--')],
               ['Fixed: crossing/03, dual/02, dual/06, mixed/08',
                'Residual: mixed/00 nominal, dual/02 impaired', '0.02 m floor'],
               loc='upper left', fontsize=8)
    below = sum(float(r['worker_p95_ms']) < 80 for r in metrics.values())
    worker.legend(loc='lower left', fontsize=8)
    for axis, label, title in ((gap, 'Minimum cylinder gap (m)', 'C   Paired truth clearance'),
                               (worker, 'Worker P95 (ms)', f'D   Exp 71 worker P95 below 80 ms in {below}/18')):
        axis.set(xlim=(-.28, 1.28), xticks=[0, 1], xticklabels=['Exp 67 / 69', 'Exp 71'],
                 ylabel=label, title=title)
    return write(fig, 'fig1_engineering_upgrade_67_vs_71.png'), {
        'sources': [source(p) for p in (paired_path, metrics_path, EXP71 / 'REPORT.md', EXP67 / 'stats_analyze.py')],
        'trials': [{k: r[k] for k in ('trial_id', 'reference', 'reference_trial_id', 'group')}
                   for r in rows],
        'fixed_nominal': sorted(HISTORICAL), 'residual_perception': sorted(RESIDUAL),
        'timestamps': 'Trial-level summaries over each run, no keyframes',
    }


def box_strip(ax, paired, metric):
    offsets = np.linspace(-.115, .115, len(paired))
    values = np.array([[cell[v].get(metric) for v in VARIANTS] for cell in paired], dtype=float)
    for shift, sequence in zip(offsets, values):
        ax.plot(np.arange(4) + shift, sequence, color='#afb7c1', lw=.58, alpha=.56, zorder=1)
    for i, variant in enumerate(VARIANTS):
        finite = np.isfinite(values[:, i])
        if finite.any():
            ax.boxplot(values[finite, i], positions=[i], widths=.44, showfliers=False,
                       patch_artist=True, manage_ticks=False,
                       boxprops={'facecolor': 'white', 'edgecolor': COLORS[variant], 'linewidth': 1.2},
                       medianprops={'color': COLORS[variant], 'linewidth': 1.4})
            ax.scatter(i + offsets[finite], values[finite, i], color=COLORS[variant],
                       edgecolor='white', linewidth=.25, s=15, zorder=4)


def block_summary(blocks):
    fig, axes = plt.subplots(len(blocks), 4, figsize=(15, 3.7 * len(blocks)),
                             squeeze=False, layout='constrained')
    heading(fig, f'Exp 72  |  Matched ablation across {sum(map(len, blocks.values()))} trials',
            '12 matched cells per condition  /  Gray lines connect the same scenario and seed')
    titles = ('Safe arrival (Wilson 95% CI)', 'Minimum cylinder gap (m)',
              'Integrated realized risk (loss s)', 'Verified arrival time (s)')
    metrics = ('min_circle_gap_m', 'posthoc_risk_integral', 'arrival_s')
    for (group, rows), (rate, *other) in zip(blocks.items(), axes):
        paired = list(cells(rows).values())
        rate.set(ylabel=group.title(), ylim=(0, 1.15))
        rate.yaxis.set_major_formatter(PercentFormatter(1))
        for i, v in enumerate(VARIANTS):
            rate_point(rate, i, sum(cell[v]['safe_arrival'] for cell in paired), len(paired), COLORS[v])
        for ax, metric in zip(other, metrics):
            box_strip(ax, paired, metric)
        clearance_line(other[0])
        other[0].set_ylabel('0.02 m safety floor shown')
        counts = [sum(not cell[v]['safe_arrival'] for cell in paired) for v in VARIANTS]
        arrival_deltas = [cell['theta5']['arrival_s'] - cell['adaptive']['arrival_s'] for cell in paired
                          if all(stats.finite(cell[v].get('arrival_s')) for v in ('theta5', 'adaptive'))]
        contrast = (f'Theta 5 - adaptive median: {np.median(arrival_deltas):+.2f} s'
                    if arrival_deltas else 'No paired verified arrivals')
        other[2].text(.03, .97, '90 s penalties: ' + ' / '.join(map(str, counts)) + '\n' + contrast,
                      transform=other[2].transAxes, va='top', fontsize=8,
                      bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .92})
        bottom, top = other[2].get_ylim()
        other[2].set_ylim(top=top + (top - bottom) * .18)
        for ax, title in zip((rate, *other), titles):
            ax.set(xlim=(-.5, 3.5), xticks=range(4), xticklabels=[LABELS[v] for v in VARIANTS],
                   title=title)
            for label, variant in zip(ax.get_xticklabels(), VARIANTS):
                label.set_color(COLORS[variant])
    return write(fig, 'fig2_ablation_summary_96trials.png'), {
        'sources': [source(OUT / f'canonical_rows_{g}.json') for g in blocks]
                   + [source(EXP67 / 'stats_analyze.py')],
        'trials': {g: [dict(trial_id=r['trial_id'],
                            execution_ros_s=[r['execution_start_ros'], r['execution_end_ros']],
                            goal_stamp_ros_s=r['goal_stamp_ros']) for r in rows]
                   for g, rows in blocks.items()},
    }


def read_trace(path):
    rows, errors = ph.read_jsonl(path)
    if errors or not rows:
        raise ValueError(f'{path}: {errors or "empty trace"}')
    return rows


def trial_curves(row):
    path = OUT / 'trials' / row['trial_id'] / 'recording.jsonl'
    recording = read_trace(path)
    robot = ph.series((r for r in recording if r.get('type') == 'odom'), lambda r: r['position'][:2])
    truth = {}
    for name, basis in row['validity']['truth_basis_by_id'].items():
        receipt = basis == 'receipt_stamp_constant_static_verified_no_extrapolation'
        samples = (r for r in recording if r.get('type') == 'truth' and r.get('frame') == 'world'
                   and r.get('id') == name
                   and (r.get('stamp_basis') == 'clock_at_model_states_receipt') == receipt)
        truth[name] = ph.series(samples, lambda r: r['position'][:2])
    lo, hi = row['execution_start_ros'], row['execution_end_ros']
    grid = np.arange(np.ceil((lo - 1e-9) / ph.GRID_DT) * ph.GRID_DT, hi + 1e-9, ph.GRID_DT)
    position = ph.interpolate(*robot, grid)
    common = ph.supported(robot[0], grid)
    velocity = ph.filtered_derivative(position, common)
    common &= np.isfinite(velocity).all(axis=1)
    positions, velocities = [], []
    for name in row['validity']['expected_obstacle_ids']:
        ts, xy = truth[name]
        mask = ph.supported(ts, grid)
        target = ph.interpolate(ts, xy, grid)
        target_v = ph.filtered_derivative(target, mask)
        common &= mask & np.isfinite(target_v).all(axis=1)
        positions.append(target)
        velocities.append(target_v)
    positions, velocities = np.asarray(positions), np.asarray(velocities)
    risk = np.full(len(grid), np.nan)
    for i in np.flatnonzero(common):
        risk[i] = np.sum(ph.random_loss(position[i], velocity[i], positions[:, i], velocities[:, i],
                                        **ph.RISK_PARAMETERS))
    valid_edges = common[:-1] & common[1:]
    integral = np.sum(.5 * (risk[:-1][valid_edges] + risk[1:][valid_edges]) * np.diff(grid)[valid_edges])
    if not np.isclose(integral, row['posthoc_risk_integral'], rtol=0, atol=1e-10):
        raise ValueError(f'Executed risk integral differs from frozen output for {row["trial_id"]}')
    return dict(robot=robot, truth=truth, grid=grid, risk=risk, speed=np.linalg.norm(velocity, axis=1),
                limits=(lo, hi), source=source(path))


def at_times(curve, times):
    lo, hi = curve['limits']
    common = (times >= lo - 1e-9) & (times <= hi + 1e-9)
    robot = curve['robot']
    common &= ph.supported(robot[0], times)
    xy = ph.interpolate(*robot, times)
    gaps = []
    radius = ph.RISK_PARAMETERS['robot_radius'] + ph.RISK_PARAMETERS['obstacle_radius']
    for truth in curve['truth'].values():
        common &= ph.supported(truth[0], times)
        gaps.append(np.linalg.norm(xy - ph.interpolate(*truth, times), axis=1) - radius)
    grid = curve['grid']
    output = [np.min(gaps, axis=0)]
    for name in ('risk', 'speed'):
        values = curve[name]
        sampled = np.interp(times, grid, values, left=np.nan, right=np.nan)
        # Preserve supported samples on the frozen grid even when arithmetic
        # shifts a mathematically exact grid match by a rounding unit.
        near = np.clip(np.rint((times - grid[0]) / ph.GRID_DT).astype(int), 0, len(grid) - 1)
        exact = np.abs(times - grid[near]) < 1e-9
        sampled[exact] = values[near[exact]]
        output.append(sampled)
    return np.where(common, np.asarray(output), np.nan)


def curve_metadata(row, curve):
    return dict(trial_id=row['trial_id'], recording=curve['source'],
                execution_ros_s=list(curve['limits']), cpa=row['cpa'],
                robot_recording_ros_s=curve['robot'][0][[0, -1]].tolist(),
                truth_recording_ros_s={name: values[0][[0, -1]].tolist()
                                       for name, values in curve['truth'].items()})


def aligned_curves(blocks, curves):
    fig, axes = plt.subplots(len(blocks), 3, figsize=(12.8, 3.7 * len(blocks)),
                             sharex=True, squeeze=False, layout='constrained')
    heading(fig, 'Realized encounters aligned to each trial’s closest approach',
            'Median and interquartile range across matched cells with ground-truth support')
    support, cpa_medians = {}, {}
    zero = int(np.flatnonzero(ALIGNED == 0)[0])
    for (group, rows), panels in zip(blocks.items(), axes):
        support[group] = {}
        cpa_medians[group] = {}
        for v in VARIANTS:
            variant_rows = [r for r in rows if r['config_name'] == v]
            values = np.stack([at_times(curves[r['trial_id']], ALIGNED + r['cpa']['stamp_ros_s'])
                               for r in variant_rows])
            support[group][v] = []
            cpa_medians[group][v] = []
            for j, ax in enumerate(panels):
                column = values[:, j, :]
                count = np.isfinite(column).sum(axis=0)
                present = count > 0
                q = np.full((3, len(ALIGNED)), np.nan)
                q[:, present] = np.nanpercentile(column[:, present], [25, 50, 75], axis=0)
                ax.fill_between(ALIGNED, q[0], q[2], color=COLORS[v], alpha=.13, lw=0)
                ax.plot(ALIGNED, q[1], color=COLORS[v], linestyle=LINESTYLES[v], lw=1.65)
                support[group][v].append(count.tolist())
                cpa_medians[group][v].append(float(q[1, zero]) if present[zero] else None)
        for ax, label in zip(panels, COLUMNS):
            ax.axvline(0, color='#6b7280', linewidth=.9)
            ax.set(title=label, xlim=(-8, 4))
        panels[0].set_ylabel(group.title())
        clearance_line(panels[0])
    for ax in axes[-1]:
        ax.set_xlabel('Seconds from trial CPA')
    axes[0, 2].legend(handles=handles(), fontsize=8, loc='best')
    return write(fig, 'fig3_cpa_aligned_curves.png'), {
        'sources': [source(OUT / f'canonical_rows_{g}.json') for g in blocks]
                   + [source(EXP67 / 'posthoc_metrics.py'), source(ROOT / 'risk/random_loss.py')],
        'trials': [curve_metadata(r, curves[r['trial_id']]) for rows in blocks.values() for r in rows],
        'relative_grid_s': dict(start=-8, stop=4, step=.05),
        'support_counts_in_panel_order': support, 'max_interpolation_gap_s': ph.MAX_SAMPLE_GAP,
        'cpa_medians_in_panel_order': cpa_medians,
        'alignment': 'Each run uses its own exact continuous CPA. Gap is evaluated at aligned times; '
                     'risk and speed are linearly sampled from the frozen 0.05 s absolute grid.',
    }


def plan_events(row):
    path = OUT / 'trials' / row['trial_id'] / 'controller.jsonl'
    trace = read_trace(path)
    requests = {r['plan_id']: r for r in trace if r.get('event') == 'request'}
    plans = [(r, requests[r['plan_id']]) for r in trace if r.get('event') == 'result'
             and len(r.get('predicted', [])) == 21 and r['plan_id'] in requests]
    if not plans:
        raise ValueError(f'No full controller horizon in {path}')
    return plans, source(path)


def nearest_plan(plans, stamp):
    # Prefer a nearby accepted plan. When a variant lacks one, show its nearest
    # logged proposal and mark the acceptance status explicitly.
    neighborhood = [pair for pair in plans if abs(pair[0]['ros'] - stamp) <= .15]
    candidates = [pair for pair in neighborhood if pair[0]['accepted']] or neighborhood or plans
    return min(candidates, key=lambda pair: abs(pair[0]['ros'] - stamp))


def track_and_step(result, request, target, horizon):
    origin = result['state_stamp']
    times = origin + horizon
    supported = ph.supported(target[0], times)
    if not np.any(supported):
        raise ValueError('Keyframe horizon has no target truth support')
    positions = ph.interpolate(*target, times)
    decision_xy = ph.interpolate(*target, np.array([origin]))[0]
    track_xy = np.array([np.asarray(o['mean'][:2]) + (origin - o['stamp']) * np.asarray(o['mean'][2:])
                         for o in request['obstacles']])
    assert len(track_xy) == len(result['theta'])
    track = int(np.argmin(np.linalg.norm(track_xy - decision_xy, axis=1)))
    separation = float(np.linalg.norm(track_xy[track] - decision_xy))
    distance = np.linalg.norm(np.asarray(result['predicted'])[1:, :2] - positions, axis=1)
    step = int(np.argmin(np.where(supported, distance, np.inf)))
    return track, step, separation


def spatial_panel(ax, cell, curves, plans, stamp, target):
    adaptive = curves[cell['adaptive']['trial_id']]
    paths = []
    for variant, row in cell.items():
        curve = curves[row['trial_id']]
        rt, xy = curve['robot']
        lo, hi = curve['limits']
        elapsed = (rt >= lo) & (rt <= hi)
        ax.plot(*xy[elapsed].T, color=COLORS[variant], linestyle=LINESTYLES[variant], lw=1.45)
        paths.append(xy[elapsed])
        plan = plans[variant][0]
        proposal = np.asarray(plan['predicted'])[:, :2]
        ax.plot(*proposal.T, color=COLORS[variant], lw=2.0, alpha=.57, marker='.',
                markersize=2.5, linestyle='-' if plan['accepted'] else ':')
        if ph.supported(rt, np.array([stamp]))[0] and lo <= stamp <= hi:
            robot_xy = ph.interpolate(rt, xy, np.array([stamp]))[0]
            ax.scatter(*robot_xy, s=22, color=COLORS[variant], edgecolor='white', linewidth=.5, zorder=5)
    for name, (ts, xy) in adaptive['truth'].items():
        focus = (ts >= stamp - 4) & (ts <= stamp + 4)
        style = '#343d49' if name == target else '#777f8a'
        if name != 'r3_static':
            ax.plot(*xy[focus].T, color=style, linestyle='--', lw=1)
        if ph.supported(ts, np.array([stamp]))[0]:
            center = ph.interpolate(ts, xy, np.array([stamp]))[0]
            ax.add_patch(Circle(center, ph.RISK_PARAMETERS['obstacle_radius'],
                                edgecolor=style, facecolor='#b5bdc8', alpha=.82, zorder=3))
            ax.annotate(name, center, xytext=(4, 7), textcoords='offset points', fontsize=8)
    xy = np.concatenate(paths)
    low = np.minimum(xy.min(axis=0) - .65, [-2.5, -1.6])
    high = np.maximum(xy.max(axis=0) + .65, [2.5, 4.4])
    for x0, y0, x1, y1 in ph.occupied_boxes(np.loadtxt(MAP, dtype=int)):
        if x1 >= low[0] and x0 <= high[0] and y1 >= low[1] and y0 <= high[1]:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, linewidth=.5,
                                   edgecolor='#9ba4b2', facecolor='#dfe4ea', zorder=0))
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), xlabel='World x (m)', ylabel='World y (m)',
           title='A   Executed routes and logged 2 s horizons', aspect='equal')
    ax.text(.015, .985, 'Solid dots: executed at decision\nDotted points: controller horizon steps',
            ha='left', va='top', transform=ax.transAxes, fontsize=8,
            bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': .92})


def keyframe(group, rows, curves):
    spotlight_path = OUT / f'bifurcation_spotlights_{group}.json'
    shortlist = load(spotlight_path)
    indexed = cells(rows)
    listed = {(s['scenario'], group, s['seed_id']) for s in shortlist}
    eligible, audit = [], []
    for key, cell in indexed.items():
        safe = sum(r['safe_arrival'] for r in cell.values())
        if safe < (4 if group == 'nominal' else 3):
            continue
        row = cell['adaptive']
        cpa = row['cpa']['stamp_ros_s']
        plans, controller = plan_events(row)
        candidates = [pair for pair in plans if pair[0]['accepted'] and pair[0]['theta']
                      and pair[0]['ros'] < cpa]
        decision = min(candidates, key=lambda p: abs(p[0]['ros'] - (cpa - 1.75))) if candidates else None
        offset = cpa - decision[0]['ros'] if decision else None
        on_time = offset is not None and 1.5 <= offset <= 2.0
        gap = float(np.ptp([r['min_circle_gap_m'] for r in cell.values()]))
        peak = float(np.ptp([r['posthoc_risk_peak'] for r in cell.values()]))
        audit.append(dict(trial_id=row['trial_id'], controller=controller, safe_count=safe,
                          gap_spread_m=gap, peak_risk_spread=peak, cpa_ros_s=cpa,
                          in_frozen_shortlist=key in listed,
                          nearest_theta_result_ros_s=decision[0]['ros'] if decision else None,
                          decision_lead_s=offset, within_requested_window=on_time))
        if decision:
            # Safety tier comes first. Within it, use the frozen shortlist when
            # it can support the requested decision lead, then the full block.
            rank = (-safe, not on_time, key not in listed if on_time else abs(offset - 1.75),
                    -gap, -peak, key[0], key[2])
            eligible.append((rank, key, decision, (plans, controller)))
    if not eligible:
        raise ValueError(f'No safe-tier cell with a pre-CPA adaptive risk plan for {group}')
    _, key, (result, request), adaptive_trace = min(eligible, key=lambda item: item[0])
    cell = indexed[key]
    adaptive = cell['adaptive']
    cpa = adaptive['cpa']['stamp_ros_s']
    trace_data = {'adaptive': adaptive_trace}
    trace_data.update((v, plan_events(cell[v])) for v in VARIANTS[1:])
    stamp = result['ros']
    curve = curves[adaptive['trial_id']]
    target = min((c for t, c in adaptive['cpa_by_target'].items() if t != 'r3_static'),
                 key=lambda c: c['gap_m'])['target']
    config_path = OUT / 'configs/adaptive/integration_config.yaml'
    config = yaml.safe_load(config_path.read_text())
    model, risk = config['model'], config['risk']
    horizon = np.arange(1, model['horizon'] + 1) * model['dt']
    track, step, separation = track_and_step(result, request, curve['truth'][target], horizon)
    schedule = np.asarray(result['theta'][track])
    chosen = float(schedule[step])
    slope = (risk['theta_max'] - risk['theta_min']) / risk['sigma_ref']
    plans = {'adaptive': (result, request)}
    plans.update((v, nearest_plan(trace_data[v][0], stamp)) for v in VARIANTS[1:])

    fig, axes = plt.subplots(2, 2, figsize=(12.8, 9.2), layout='constrained')
    spatial, theta, weights, encounter = axes.flat
    figure_title = f'{group.title()} decision anatomy  |  {key[0].title()} / seed {key[2]:02d}'
    heading(fig, figure_title,
            f'{sum(r["safe_arrival"] for r in cell.values())}/4 safe arrivals  /  '
            f'Adaptive decision at ROS {stamp:.3f} s, {cpa - stamp:.2f} s before its CPA')
    spatial_panel(spatial, cell, curves, plans, stamp, target)
    for v, value in (('theta0', 0), ('theta5', 5)):
        theta.axhline(value, color=COLORS[v], linestyle=LINESTYLES[v], lw=1.4)
    theta.plot(horizon, schedule, color=COLORS['adaptive'], linewidth=2)
    theta.scatter(horizon[step], chosen, color=COLORS['adaptive'], s=38, zorder=3)
    theta.axvline(horizon[step], color='#7c8591', lw=.8, linestyle=':')
    theta.set(title='B   Logged adaptive theta across the horizon', xlabel='Horizon time (s)',
              ylabel=r'$\theta$', ylim=(-.22, 5.34), xlim=(0, 2.05))
    secondary = theta.secondary_yaxis('right', functions=(lambda x: x / slope, lambda x: x * slope))
    secondary.set_yticks(np.arange(5) * .1)
    secondary.set_ylabel(r'Implied $\sigma$ below saturation (m)')
    theta.text(.04, .94, f'Track {request["obstacles"][track]["id"]} near {target}',
               transform=theta.transAxes, va='top', fontsize=8.5,
               bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1.5})

    count = model['sample_count']
    quartile_mass = {}
    for v, value in (('theta0', 0), ('adaptive', chosen), ('theta5', 5)):
        distribution = spectral_weights(value, count)
        quartile_mass[v] = float(distribution[-(count // 4):].sum())
        weights.step(np.arange(1, count + 1), distribution, where='mid',
                     color=COLORS[v], linestyle=LINESTYLES[v], lw=1.65, label=f'{LABELS[v]} ({value:.2f})')
    weights.set(title=f'C   Spectral weights at horizon step {horizon[step]:.1f} s',
                xlabel='Ordered loss quantile bin (1 to 64)', ylabel='Weight per bin',
                xlim=(1, count), ylim=(0, None))
    weights.legend(loc='upper left', fontsize=8.5)

    risk_axis = encounter.twinx()
    risk_axis.grid(False)
    risk_axis.spines['right'].set_visible(True)
    t = np.arange(-120, 61) * ph.GRID_DT
    for v, row in cell.items():
        gap, risk_values, _ = at_times(curves[row['trial_id']], cpa + t)
        encounter.plot(t, gap, color=COLORS[v], linestyle=LINESTYLES[v], lw=1.5)
        risk_axis.plot(t, risk_values, color=COLORS[v], linestyle=LINESTYLES[v], lw=1.1, alpha=.44)
    clearance_line(encounter)
    for x, label in ((stamp - cpa, 'Decision'), (0, 'CPA')):
        encounter.axvline(x, color='#5b6572', lw=.85, linestyle=':')
        encounter.text(x, .99, label, transform=encounter.get_xaxis_transform(),
                       ha='center', va='top', fontsize=8, backgroundcolor='white')
    encounter.set(xlabel='Seconds from adaptive CPA (shared ROS clock)', ylabel='Gap (m, dark lines)',
                  title='D   Realized gap and risk near the encounter', xlim=(-6, 3))
    risk_axis.set_ylabel('Risk (loss, light lines)')
    encounter.legend(handles=handles(), loc='lower right', ncol=2, fontsize=7.5,
                     facecolor='white', frameon=True, framealpha=.92)
    name = 'fig4_decision_keyframe_breakdown.png' if group == 'nominal' else 'fig4b_decision_keyframe_impaired.png'
    return write(fig, name), {
        'sources': [source(p) for p in (spotlight_path, OUT / f'canonical_rows_{group}.json',
                    MAP, config_path, EXP67 / 'posthoc_metrics.py', ROOT / 'risk/random_loss.py',
                    ROOT / 'risk/spectral_risk.py', Path(ph.occupied_boxes.__code__.co_filename))],
        'scenario': key[0], 'group': group, 'seed_id': key[2],
        'in_frozen_shortlist': key in listed, 'candidate_audit': audit,
        'safe_count': sum(r['safe_arrival'] for r in cell.values()),
        'gap_spread_m': float(np.ptp([r['min_circle_gap_m'] for r in cell.values()])),
        'decision_ros_s': stamp, 'adaptive_cpa_ros_s': cpa,
        'truth_display_ros_s': [stamp - 4, stamp + 4],
        'timeline_ros_s': [cpa - 6, cpa + 3],
        'critical_step': step + 1, 'critical_horizon_s': float(horizon[step]), 'spectral_sample_count': count,
        'adaptive_theta_at_critical_step': chosen, 'adaptive_theta_by_step': schedule.tolist(),
        'upper_quartile_spectral_mass': quartile_mass,
        'track_id': request['obstacles'][track]['id'], 'truth_target': target,
        'track_to_truth_at_plan_origin_m': separation,
        'track_association': 'Nearest constant-velocity-projected request track at the state timestamp; '
                             'a spatial correspondence, with no assumption of persistent shared IDs.',
        'step_definition': 'Minimum distance of the adaptive planned robot horizon to the selected '
                           'moving cylinder’s recorded truth on supported horizon steps.',
        'trials': [curve_metadata(r, curves[r['trial_id']]) | {
            'controller': trace_data[v][1], 'plan_id': plans[v][0]['plan_id'],
            'result_ros_s': plans[v][0]['ros'], 'horizon_origin_ros_s': plans[v][0]['state_stamp'],
            'request_ros_s': plans[v][1]['ros'], 'accepted': plans[v][0]['accepted'],
        } for v, r in cell.items()],
    }


def main():
    FIGURES.mkdir(exist_ok=True)
    blocks = {g: load(OUT / f'canonical_rows_{g}.json') for g in GROUPS}
    if any(len(rows) != 48 or any(r['validity_errors'] for r in rows) for rows in blocks.values()):
        raise ValueError('Advisor curves require the audited 48-trial blocks')
    curves = {r['trial_id']: trial_curves(r) for rows in blocks.values() for r in rows}
    with plt.rc_context(STYLE):
        evidence = dict([engineering(), block_summary(blocks), aligned_curves(blocks, curves),
                         *(keyframe(g, rows, curves) for g, rows in blocks.items())])
    save(FIGURES / 'figure_manifest.json',
         dict(schema_version=1, dpi=300, source_path_base='repository root', source_sha256=SOURCE_HASHES,
              color_by_variant=COLORS, figures=evidence))
    print(f'Rendered {len(evidence)} figures using {len(curves)} audited executed trials.')


if __name__ == '__main__':
    main()
