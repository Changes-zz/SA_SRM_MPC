"""Display the frozen raw scan and geometry-only conservative refit."""
from pathlib import Path
import json
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parents[1] / 'sa_srm_mpc_ros'))
from sa_srm_mpc_ros.lidar_scene_policy import refine_fragmented_circles

data = json.loads((ROOT / 'frozen_geometry.json').read_text())
circle = min(data['circles'], key=lambda c: abs(c[1]-1.2))
segments = data['segments']
new = refine_fragmented_circles([circle[:3]], segments, [circle[2]-circle[3]])[0]
fig, ax = plt.subplots(figsize=(7, 6), constrained_layout=True)
for c, color, label in [(circle, '#c35850', 'Original observed disc'), (new, '#188468', 'Refit + original padding')]:
    ax.add_patch(plt.Circle(c[:2], c[2], fill=False, color=color, lw=2, label=label))
    ax.scatter(*c[:2], color=color, marker='+', s=70)
for i, segment in enumerate(segments):
    points = np.array(segment)
    ax.plot(*points.T, '-o', color='#d69b20', lw=3, label='Raw short segments' if i==0 else None)
ax.scatter(*data['sensor_world'], marker='^', color='#333', label='Sensor')
ax.set(xlabel='World x / m', ylabel='World y / m', title='Frozen lidar scan at 21.861 s: fragmented arc')
ax.set_aspect('equal'); ax.grid(alpha=.2); ax.legend(loc='lower left', fontsize=9)
fig.savefig(ROOT / 'fragmented_arc_refit.png', dpi=160)
print(json.dumps(dict(original=circle[:3], refit=new)))
