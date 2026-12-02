#!/usr/bin/env python3
"""Render the four crossing sweep figures from recorded, audited data."""
import csv
import json
import warnings

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

from prepare_experiment import OUT

warnings.filterwarnings('error', message='Glyph .* missing from current font')

FIGURES = (
    'fig1_trajectory_overlay.png',
    'fig2_cost_curves_over_time.png',
    'fig3_horizon_tradeoff_and_mechanism.png',
    'fig4_optimization_comparison.png',
)
BASE_COLORS = {2.: '#3865a1', 2.5: '#8294a1', 3.: '#008982', 3.5: '#7246a4',
               4.: '#477323', 5.: '#cf641d', 7.: '#437ca1', 9.: '#af3647'}
OPT_COLORS = ('#007e73', '#c56b17', '#7e3bab')
OPT_LABELS = ('4.0 s, dt=0.2 s', '5.0 s, dt=0.2 s', '2.0 s, multiseed')
TERMS = (
    ('total_cost', r'$J_{\mathrm{total}}$'),
    ('goal_cost', r'$J_{\mathrm{goal}}$'),
    ('control_cost', r'$J_{\mathrm{control}}$'),
    ('weighted_risk_cost', r'$\lambda_R J_{\mathrm{risk}}$'),
    ('slack_cost', r'$J_{\mathrm{slack}}$'),
)
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.titlesize': 11,
                     'axes.labelsize': 10, 'legend.fontsize': 9, 'axes.spines.top': False,
                     'axes.spines.right': False, 'figure.facecolor': 'white'})


def baseline_id(row):
    return f'T{row["T_s"]:.1f}_N{row["N"]}'


def truth_xy(run):
    with (OUT/'runs'/run/'crossing/recording.jsonl').open() as stream:
        samples = [(event['stamp'], event['position']) for line in stream
                   if (event := json.loads(line))['type'] == 'odom']
    return np.array([xy for _, xy in sorted(samples)])


def save(fig, name):
    fig.savefig(OUT/'figures'/name, dpi=200, facecolor='white')
    plt.close(fig)
    print(f'Wrote {name}')


def trajectories(baseline, optimizations):
    fig, axes = plt.subplots(1, 2, figsize=(12.8, 7.2))
    fig.subplots_adjust(left=.06, right=.98, bottom=.22, top=.94, wspace=.17)
    maps = np.loadtxt(OUT/'runs/T2.0_N20/crossing/map.txt', dtype=int)
    ymax, xmax = np.array(maps.shape)/2
    xys = {baseline_id(row): truth_xy(baseline_id(row)) for row in baseline}
    xys.update({row['run_id']: truth_xy(row['run_id']) for row in optimizations})
    for ax, title in zip(axes, ('Eight baseline horizons', 'Reference and optimization trials')):
        ax.imshow(np.ma.masked_where(maps != 1, maps), cmap='Greys', vmin=0, vmax=1.9,
                  extent=(-xmax, xmax, -ymax, ymax), origin='upper', interpolation='nearest', zorder=0)
        ax.add_patch(Rectangle((-1.3, 1.), 3.3, .4, color='#e1a44b', alpha=.22, zorder=1, lw=0))
        ax.plot([-1.1, 1.8], [1.2, 1.2], ':', color='#ac772d', lw=1.4, label='Cylinder crossing band')
        ax.scatter(0, -1, color='#102d3d', marker='s', s=52, label='Spawn', zorder=6)
        ax.scatter(0, 4, color='#132d3e', marker='*', s=152, label='Goal', zorder=6)
        ax.set(xlim=(-4.2, 4.2), ylim=(-2.35, 5.45), aspect='equal',
               xlabel='World x (m)', ylabel='World y (m)', title=title)
        ax.grid(lw=.45, alpha=.32)
        ax.set_axisbelow(True)
    for row in baseline:
        t = row['T_s']
        xy = xys[baseline_id(row)]
        emphasize = 3. <= t <= 4.
        axes[0].plot(*xy.T, color=BASE_COLORS[t], lw=2.4 if emphasize else 1.4,
                     alpha=1 if emphasize else .83, zorder=4 if emphasize else 3, label=f'{t:.1f} s')
        if t in (2., 3.5, 4.):
            axes[1].plot(*xy.T, color=BASE_COLORS[t], lw=1.7, label=f'{t:.1f} s baseline')
    for row, color, label, style in zip(optimizations, OPT_COLORS, OPT_LABELS, ('--', '--', '-.')):
        axes[1].plot(*xys[row['run_id']].T, color=color, ls=style, lw=2, label=label)
    for ax in axes:
        ax.legend(ncol=3, loc='upper center', bbox_to_anchor=(.5, -.14), frameon=False,
                  columnspacing=1.25, handlelength=2.35)
    save(fig, FIGURES[0])


def cost_traces(baseline):
    selected = [row for row in baseline if row['T_s'] in (2., 3., 4., 5., 7., 9.)]
    traces = {}
    for row in selected:
        with (OUT/'runs'/baseline_id(row)/'crossing/cost_frames.csv').open() as stream:
            traces[row['T_s']] = list(csv.DictReader(stream))
    fig, axes = plt.subplots(5, 2, figsize=(13.1, 13), sharex=True)
    fig.subplots_adjust(top=.90, bottom=.06, left=.105, right=.98, hspace=.22, wspace=.25)
    axes[0, 0].set_title('Raw objective components', pad=10)
    axes[0, 1].set_title('Objective components per horizon step', pad=10)
    for (key, label), pair in zip(TERMS, axes):
        for col, ax in enumerate(pair):
            for row in selected:
                t, n = row['T_s'], row['N']
                trace = traces[t]
                sim = [float(frame['ros']) for frame in trace]
                value = [float(frame[key]) / (n if col else 1) for frame in trace]
                ax.plot(sim, value, color=BASE_COLORS[t], lw=.88, alpha=.88)
            ax.set_ylabel(label + (r'$/N$' if col else ''))
            if key in ('total_cost', 'slack_cost', 'control_cost'):
                ax.set_yscale('symlog', linthresh=.02 if col else 1.)
            ax.grid(which='major', alpha=.3, lw=.6)
    for ax in axes[-1]:
        ax.set_xlabel('Simulation time (s)')
    fig.legend([Line2D([], [], color=BASE_COLORS[row['T_s']], lw=2) for row in selected],
               [f'{row["T_s"]:.1f} s' for row in selected], loc='upper center',
               bbox_to_anchor=(.5, .982), ncol=6, frameon=False, title='Prediction horizon')
    save(fig, FIGURES[1])


def tradeoffs(rows):
    horizons = [row['T_s'] for row in rows]
    def values(key):
        return [row[key] for row in rows]

    def line(ax, key, label, color, style='-'):
        return ax.plot(horizons, values(key), style, label=label, color=color, lw=1.8, marker='o', ms=4.3)[0]

    fig, axes = plt.subplots(2, 2, figsize=(13.1, 8.2), layout='constrained')
    for ax in axes.flat:
        ax.axvspan(3., 4., color='#6ea475', alpha=.16, lw=0)
        ax.set(xlabel='Prediction horizon (s)', xticks=horizons,
               xticklabels=[f'{t:g}' for t in horizons], xlim=(1.75, 9.3))
        ax.grid(alpha=.29, lw=.55)
        ax.set_axisbelow(True)

    a, b, c, d = axes.flat
    a2, c2, d2 = a.twinx(), c.twinx(), d.twinx()
    for ax in (a2, c2, d2):
        ax.spines.right.set_visible(True)
    a.set(title='(a) Goal arrival and path length', ylabel='Arrival simulation time (s)')
    a2.set_ylabel('Truth path length (m)')
    a.legend(handles=[line(a, 'arrival_sim_s', 'Arrival', '#305981'),
                      line(a2, 'path_length_m', 'Path length', '#c36e26', '--')], loc='upper left')
    b.set(title='(b) Minimum realized clearances', ylabel='Surface clearance (m)')
    line(b, 'min_cylinder_clearance_m', 'Cylinder', '#a44853')
    line(b, 'min_wall_clearance_m', 'Wall', '#338575', '--')
    b.legend(loc='lower right')

    c.set(title='(c) Solve latency and SLSQP convergence', ylabel='Wall-clock solve time (ms)', yscale='log')
    c2.set(ylabel='SLSQP success (%)', ylim=(50, 104))
    handles = [line(c, 'solve_p50_ms', 'P50', '#3a6a99'), line(c, 'solve_p95_ms', 'P95', '#ab3f52')]
    handles.append(c.axhline(150, color='#555555', lw=1.15, ls='--', label='150 ms reference'))
    handles += c2.plot(horizons, np.array(values('solver_success_rate'))*100, '--s',
                       color='#35876b', lw=1.6, ms=4, label='SLSQP success')
    c.legend(handles=handles, loc='lower right', ncol=2)

    d.set(title='(d) Terminal prediction uncertainty and slack', ylabel='Terminal means (m or unitless)')
    d2.set(ylabel='Mean slack cost per step', yscale='log')
    handles = [line(d, 'sigma_end_mean', r'$\sigma_N$ (m)', '#396c9a'),
               line(d, 'clearance_end_mean', 'Required clearance (m)', '#38845d'),
               line(d, 'theta_end_mean', r'$\theta_N$ (unitless)', '#744b9a'),
               line(d2, 'J_slack_mean_per_step', r'$J_{\mathrm{slack}}/N$', '#b45233', '--')]
    d.legend(handles=handles, loc='lower right', ncol=2)
    save(fig, FIGURES[2])


def compare(baseline, optimizations):
    names = ('2.0 s\nMultiseed', '4.0 s\nCoarser step', '5.0 s\nCoarser step')
    reference = {row['T_s']: row for row in baseline}
    pairs = [(reference[2.], optimizations[2]), (reference[4.], optimizations[0]),
             (reference[5.], optimizations[1])]
    metrics = (
        ('arrival_sim_s', 'Arrival (simulation s)', 1., '.1f'),
        ('min_cylinder_clearance_m', 'Minimum cylinder clearance (m)', 1., '.3f'),
        ('solve_p95_ms', 'P95 solve latency (ms)', 1., '.0f'),
        ('solver_success_rate', 'SLSQP success (%)', 100., '.1f'),
        ('J_total_mean_per_step', r'Mean $J_{\mathrm{total}}/N$', 1., '.3g'),
    )
    fig, axes = plt.subplots(2, 3, figsize=(13.4, 7.4))
    fig.subplots_adjust(top=.90, bottom=.10, left=.07, right=.98, wspace=.35, hspace=.58)
    x = np.arange(len(pairs))
    for ax, (key, title, scale, precision) in zip(axes.flat, metrics):
        ax.set(title=title, xticks=x, xticklabels=names)
        plotted = [row[key]*scale for pair in pairs for row in pair if row[key] is not None]
        log_scale = key in ('solve_p95_ms', 'J_total_mean_per_step') and min(plotted) > 0
        if log_scale:
            ax.set(yscale='log', ylim=(min(plotted)/2.5, max(plotted)*2))
        elif key == 'solver_success_rate':
            ax.set_ylim(0, 113)
        else:
            ax.set_ylim(0, 1.25*max(plotted))
        for i, color in enumerate(('#6a819e', '#16867a')):
            vals = [np.nan if pair[i][key] is None else pair[i][key]*scale for pair in pairs]
            bars = ax.bar(x+(i-.5)*.36, vals, width=.33, color=color)
            for bar, val in zip(bars, vals):
                ax.annotate(format(val, precision) if np.isfinite(val) else 'Timeout',
                            (bar.get_x()+bar.get_width()/2, val if np.isfinite(val) else 0),
                            xytext=(0, 3), textcoords='offset points', ha='center', va='bottom', fontsize=8.5)
        ax.grid(axis='y', alpha=.27, lw=.55)
        ax.set_axisbelow(True)
    axes.flat[-1].axis('off')
    fig.legend([Rectangle((0, 0), 1, 1, color=c) for c in ('#6a819e', '#16867a')],
               ['Matched sweep baseline', 'Optimization'], loc='upper center',
               bbox_to_anchor=(.5, .983), ncol=2, frameon=False)
    save(fig, FIGURES[3])


def main():
    baseline = json.loads((OUT/'sweep_summary.json').read_text())
    optimizations = json.loads((OUT/'optimization_summary.json').read_text())
    (OUT/'figures').mkdir(exist_ok=True)
    trajectories(baseline, optimizations)
    cost_traces(baseline)
    tradeoffs(baseline)
    compare(baseline, optimizations)


if __name__ == '__main__':
    main()
