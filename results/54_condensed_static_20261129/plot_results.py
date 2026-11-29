"""Plot the retained failure, fixed trajectory and measured QP scaling."""
from pathlib import Path
import json
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parents[1]/'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes

fig, axes = plt.subplots(1, 3, figsize=(15, 5), constrained_layout=True)
ax = axes[0]
boxes = occupied_boxes(np.loadtxt(ROOT/'pilot/dual_01/map.txt', dtype=int))
for x0,y0,x1,y1 in boxes:
    ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,color='#d3d9df',zorder=0))
for group, color, label in [('pilot','#d64b44','Condensed only: failed'),('geometry_fix','#1d8c62','With geometry fix: passed')]:
    rows = [json.loads(x) for x in (ROOT/group/'dual_01/recording.jsonl').open()]
    xy = np.array([r['position'] for r in rows if r['type']=='odom'])
    ax.plot(xy[:,0],xy[:,1],lw=1.9,color=color,label=label)
ax.axhline(3.3,color='#777',ls='--',lw=1,label='Second obstacle crossing')
ax.scatter([0],[4],marker='*',s=100,color='#157a39',zorder=5)
ax.set(xlim=(-2.5,2.2),ylim=(-1.3,4.8),xlabel='x / m',ylabel='y / m',title='Retained dual ablation')
ax.set_aspect('equal');ax.legend(fontsize=8,loc='lower left');ax.grid(alpha=.15)
ax=axes[1]
bench=json.loads((ROOT/'benchmark.json').read_text())
for name,color in [('explicit','#d64b44'),('condensed','#2676b8')]:
    rows=[r for r in bench if r['formulation']==name]
    ax.plot([r['circles'] for r in rows],[r['slsqp_ms_per_iteration'] for r in rows],'-o',label=name,color=color)
ax.set(yscale='log',xlabel='Input static circles',ylabel='Measured ms / SLSQP iteration',title='Dense QP cost: N = 20')
ax.grid(alpha=.2,which='both');ax.legend()
ax=axes[2]
rows=json.loads((ROOT/'comparison.json').read_text());scenes=['crossing','dual','mixed','occlusion'];x=np.arange(4)
for group,shift,color in [('nominal',-.18,'#2676b8'),('impaired',.18,'#dd9631')]:
    mins=[]
    for scene in scenes:
        rr=[r for r in rows if r['group']==group and r['scene']==scene]
        mins.append(min((r['dynamic_gap'] for r in rr),default=np.nan))
    ax.bar(x+shift,mins,width=.34,label=group,color=color)
ax.axhline(.02,color='#b51e21',ls='--',lw=1,label='0.02 m criterion')
ax.set_xticks(x,scenes,rotation=20);ax.set(ylabel='Minimum dynamic surface gap / m',title='Final batch: worst repetition')
ax.legend(fontsize=8);ax.grid(alpha=.2,axis='y')
fig.savefig(ROOT/'validation_overview.png',dpi=160)
print(ROOT/'validation_overview.png')
