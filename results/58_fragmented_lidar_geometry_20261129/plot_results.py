"""Plot measured baseline/current trajectories, timing, gaps and acceptance."""
from pathlib import Path
import json
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent / '54_condensed_static_20261129'
sys.path.insert(0, str(ROOT.parents[1] / 'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes


def main():
    rows = json.loads((ROOT / 'comparison.json').read_text())
    fig, axes = plt.subplots(2, 2, figsize=(13, 10), constrained_layout=True)
    ax = axes[0, 0]
    for x0, y0, x1, y1 in occupied_boxes(np.loadtxt(OLD / 'nominal/dual_02/map.txt', dtype=int)):
        ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, color='#e1e5e8', zorder=0))
    for root, color, label in [(OLD, '#ca6155', 'Baseline 54'), (ROOT, '#2479a6', 'Current 58')]:
        path = root / 'nominal/dual_02/recording.jsonl'
        if not (path.parent / 'summary.json').exists():
            continue
        xy = np.array([r['position'] for r in map(json.loads, path.open()) if r['type'] == 'odom'])
        ax.plot(*xy.T, color=color, lw=1.6, label=label)
    ax.scatter([0], [4], marker='*', s=100, color='#198047', zorder=5)
    ax.add_patch(plt.Circle((0, 4), .6, fill=False, ls=':', color='#198047'))
    ax.axhline(3.3, color='#777', ls='--', lw=.7)
    ax.set(xlim=(-2.5, 1.7), ylim=(-1.3, 5.1), xlabel='x / m', ylabel='y / m',
           title='Nominal dual 02 (independent ROS runs)')
    ax.set_aspect('equal'); ax.legend(fontsize=8); ax.grid(alpha=.15)

    ax = axes[0, 1]
    xx = np.arange(3)
    for version, shift, color, label in [('before', -.18, '#ca6155', 'Baseline 54'),
                                       ('after', .18, '#2479a6', 'Current 58')]:
        rr = {r['trial']: r for r in rows if r['version'] == version and r['group'] == 'nominal' and r['scene'] == 'dual'}
        for j in xx:
            r = rr.get(f'dual_{j+1:02}')
            if r is None:
                continue
            total, terminal = r['arrival_s'], r['terminal_s']
            ax.bar(j+shift, total, .33, color=color, alpha=.28, label=label+' total' if j == 0 else None)
            ax.bar(j+shift, terminal, .33, color=color, label=label+' after first <0.6 m' if j == 0 else None)
            ax.text(j+shift, total+.8, f'{total:.1f}', ha='center', fontsize=8)
    ax.set_xticks(xx, ['dual 01', 'dual 02', 'dual 03'])
    ax.set(ylabel='Elapsed simulation time / s', title='Total arrival time and near-goal phase')
    ax.legend(fontsize=8); ax.grid(alpha=.15, axis='y')

    scenes = ['crossing', 'dual', 'mixed', 'occlusion']; xx = np.arange(4)
    for ax, metric, title, ylabel in [
        (axes[1, 0], 'minimum_gap', 'Worst cylindrical clearance across repetitions', 'Surface gap / m'),
        (axes[1, 1], 'acceptance', 'Lowest controller acceptance across repetitions', 'Acceptance / %'),
    ]:
        for group, shift, color in [('nominal', -.18, '#2479a6'), ('impaired', .18, '#d69730')]:
            values = []
            for scene in scenes:
                rr = [r for r in rows if r['version'] == 'after' and r['group'] == group and r['scene'] == scene]
                values.append(min((r[metric] for r in rr), default=np.nan) * (100 if metric == 'acceptance' else 1))
            ax.bar(xx+shift, values, .34, color=color, label=group)
        ax.set_xticks(xx, scenes, rotation=15); ax.set(title=title, ylabel=ylabel)
        if metric == 'minimum_gap':
            ax.axhline(.02, color='#b12828', ls='--', lw=1, label='0.02 m criterion')
        else:
            ax.set_ylim(0, 105)
        ax.legend(fontsize=8); ax.grid(alpha=.15, axis='y')
    fig.savefig(ROOT / 'validation_overview.png', dpi=160)
    print(ROOT / 'validation_overview.png')


if __name__ == '__main__':
    main()
