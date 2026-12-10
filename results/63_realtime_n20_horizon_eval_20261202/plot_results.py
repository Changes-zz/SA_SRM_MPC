from pathlib import Path
import json,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from prepare import OUT,ROOT
sys.path.insert(0,str(ROOT/'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes
from matplotlib.patches import Rectangle
rows=json.loads((OUT/'summary.json').read_text())
scenes=['crossing','dual','mixed','occlusion'];colors=['#3269aa','#dc8734','#39936b']
fig,axes=plt.subplots(3,4,figsize=(15,13),sharex=True,sharey=True)
for i,dt in enumerate((.1,.15,.2)):
 for j,scene in enumerate(scenes):
  ax=axes[i,j];d=OUT/'nominal'/f'dt{dt:.2f}'/f'{scene}_01'
  if not (d/'summary.json').exists():ax.set_visible(False);continue
  r=next(r for r in rows if r['dt_s']==dt and r['scene']==scene)
  records=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()]
  xy=np.array([r['position'] for r in records if r['type']=='odom'])
  boxes=occupied_boxes(np.loadtxt(d/'map.txt',dtype=int))
  for x,y,x1,y1 in boxes:ax.add_patch(Rectangle((x,y),x1-x,y1-y,facecolor='#c8cdd4',edgecolor='none'))
  ax.plot(xy[:,0],xy[:,1],color=colors[i],lw=2,label='robot')
  for name in ('r3_a','r3_b','r3_static'):
   truth=np.array([r['position'] for r in records if r['type']=='truth' and r['id']==name])
   if len(truth):ax.plot(truth[:,0],truth[:,1],color='#b34d51',alpha=.35,lw=1)
  ax.scatter([0,0],[-1,4],c=['#202530','#309350'],s=24,zorder=5)
  arrival=f'{r["arrival_sim_s"]:.1f}s' if r['arrival_sim_s'] else 'timeout'
  ax.set_title(f'{scene} | dt={dt:.2f}, T={20*dt:.1f}s\n{arrival}, gap={r["min_cylinder_gap_m"]:.3f}m, P95={r["worker_p95_ms"]:.1f}ms',fontsize=10)
  ax.set_xlim(-3.2,3.2);ax.set_ylim(-2.,5.3);ax.set_aspect('equal');ax.grid(alpha=.15)
  if i==2:ax.set_xlabel('x (m)')
  if j==0:ax.set_ylabel('y (m)')
fig.suptitle('N=20, RTF=1 nominal screening | one run per configuration / scene',fontsize=14)
fig.tight_layout();fig.savefig(OUT/'trajectories.png',dpi=170);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(15,4.6))
for i,dt in enumerate((.1,.15,.2)):
 rr=[next((r for r in rows if r['dt_s']==dt and r['scene']==s),None) for s in scenes]
 for ax,key,scale in zip(axes,['worker_p95_ms','accepted_rate','min_cylinder_gap_m'],[1,100,1]):
  ax.bar(np.arange(4)+(i-1)*.25,[r[key]*scale if r else np.nan for r in rr],width=.24,color=colors[i],label=f'dt={dt:.2f} / T={20*dt:.1f}s')
for ax in axes:ax.set_xticks(range(4),scenes);ax.grid(axis='y',alpha=.2)
axes[0].axhline(85,color='#b34d51',ls='--');axes[0].set_ylabel('Worker P95 (ms)')
axes[1].axhline(99,color='#b34d51',ls='--');axes[1].set_ylabel('Accepted results (%)');axes[1].set_ylim(0,104)
axes[2].set_ylabel('Minimum cylinder gap (m)');axes[2].axhline(.02,color='#b34d51',ls='--')
ref=[next(r for r in rows if r['scene']==s)['reference58_min_cylinder_m'] for s in scenes]
axes[2].scatter(range(4),ref,color='black',marker='_',s=200,label='58 historical minimum',zorder=5)
axes[1].annotate('65.3%',(2,65.275),xytext=(0,5),textcoords='offset points',ha='center',fontsize=9)
axes[0].legend(fontsize=8);axes[2].legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'screening_metrics.png',dpi=180)
