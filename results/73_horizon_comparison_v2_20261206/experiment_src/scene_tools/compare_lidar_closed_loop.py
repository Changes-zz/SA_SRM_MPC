#!/usr/bin/env python3
"""Compare existing truth-control recordings and lidar closed-loop recordings."""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('baseline')
p.add_argument('lidar')
p.add_argument('--output', required=True)
a = p.parse_args()
fields = ['scene', 'mode', 'goal_reached', 'motion_duration_s', 'min_surface_gap_m', 'acceptance_fraction', 'solve_elapsed_p95_s', 'position_rmse_m']
rows = []
for scene in ('crossing', 'dual', 'mixed'):
    for mode, root in [('truth', Path(a.baseline)), ('lidar', Path(a.lidar))]:
        directory = root / scene
        summary = directory / 'summary.json'
        if mode == 'truth':
            # Store derived output alongside the new experiment, never modify historical data.
            summary = Path(a.lidar) / scene / 'truth_baseline_summary.json'
            subprocess.run([sys.executable, str(Path(__file__).with_name('evaluate_lidar_closed_loop.py')), str(directory), '--output', str(summary)], check=True, stdout=subprocess.DEVNULL)
        if not summary.exists():
            continue
        data = json.loads(summary.read_text())
        perception = data.get('perception', {})
        gaps = [x for x in data.get('min_surface_gap_m', {}).values() if x is not None]
        rows.append(dict(scene=scene, mode=mode, goal_reached=data['goal_reached'],
                         motion_duration_s=perception.get('motion_duration_s'),
                         min_surface_gap_m=min(gaps) if gaps else None,
                         acceptance_fraction=data.get('acceptance_fraction'),
                         solve_elapsed_p95_s=data.get('solve_elapsed_p95_s'),
                         position_rmse_m=perception.get('visible_or_coasting', {}).get('position_rmse_m')))
with open(a.output, 'w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=fields)
    writer.writeheader()
    writer.writerows(rows)
