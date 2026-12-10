"""Static scientific figures from saved logs only; do not run while timing trials."""
import json,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from prepare import OUT,ROOT,PROFILES
sys.path.insert(0,str(ROOT/'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((OUT/'summary.json').read_text());scenes=['crossing','dual','mixed','occlusion']
colors=['#3269aa','#dc8734','#39936b'];profiles=list(PROFILES)
fig,axes=plt.subplots(3,4,figsize=(16,13),sharex=True,sharey=True)
for i,profile in enumerate(profiles):
 for j,scene in enumerate(scenes):
  ax=axes[i,j];d=OUT/'nominal'/profile/f'{scene}_01'
  if not (d/'summary.json').exists():ax.set_visible(False);continue
  r=next(r for r in rows if r['profile']==profile and r['scene']==scene)
  records=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()]
  xy=np.array([r['position'] for r in records if r['type']=='odom'])
  for x,y,x1,y1 in occupied_boxes(np.loadtxt(d/'map.txt',dtype=int)):
   ax.add_patch(Rectangle((x,y),x1-x,y1-y,facecolor='#c8cdd4',edgecolor='white',lw=.2))
  ax.plot(xy[:,0],xy[:,1],color=colors[i],lw=2)
  for name in ('r3_a','r3_b','r3_static'):
   tr=np.array([r['position'] for r in records if r['type']=='truth' and r['id']==name])
   if len(tr):ax.plot(tr[:,0],tr[:,1],color='#b34d51',alpha=.4,lw=1)
  ax.scatter([0,0],[-1,4],c=['#202530','#309350'],s=22,zorder=5)
  arrival=f'{r["arrival_sim_s"]:.1f}s' if r['arrival_sim_s'] else 'timeout'
  label=['uniform 2.0s','fine 0.8s / T=3.2s','fine 0.6s / T=3.4s'][i]
  ax.set_title(f'{scene} | {label}\n{arrival}; gap {r["min_cylinder_gap_m"]:.3f}m; P95 {r["worker_p95_ms"]:.1f}ms',fontsize=9)
  ax.set_xlim(-3.2,3.2);ax.set_ylim(-2,5.3);ax.set_aspect('equal');ax.grid(alpha=.15)
  if i==2:ax.set_xlabel('x (m)')
  if j==0:ax.set_ylabel('y (m)')
fig.suptitle('N=20, RTF=1 | one run per cell | red lines: obstacle tracks (time not synchronized)',fontsize=13)
fig.tight_layout();fig.savefig(OUT/'trajectories.png',dpi=170);plt.close(fig)
fig,axes=plt.subplots(2,3,figsize=(15,8))
keys=['worker_p95_ms','accepted_rate','slsqp_success_rate','arrival_sim_s','min_cylinder_gap_m','min_wall_gap_m']
labels=['Worker P95 (ms)','Accepted results (%)','Raw SLSQP success (%)','Arrival (simulation s)','Minimum cylinder gap (m)','Minimum wall gap (m)']
for ax,key,label in zip(axes.flat,keys,labels):
 for i,profile in enumerate(profiles):
  rr=[next((r for r in rows if r['profile']==profile and r['scene']==s),None) for s in scenes]
  scale=100 if key.endswith('_rate') else 1
  values=[r[key]*scale if r and r[key] is not None else np.nan for r in rr]
  ax.bar(np.arange(4)+(i-1)*.25,values,width=.24,color=colors[i],label=['uniform 2.0s','nonuniform 3.2s','nonuniform 3.4s'][i])
 ax.set_xticks(range(4),scenes);ax.set_ylabel(label);ax.grid(axis='y',alpha=.2)
 if key=='worker_p95_ms':ax.axhline(85,color='#b34d51',ls='--',lw=1)
 if key.endswith('_rate'):ax.axhline(99,color='#b34d51',ls='--',lw=1);ax.set_ylim(0,104)
 if key.endswith('_gap_m'):ax.axhline(.02,color='#b34d51',ls='--',lw=1)
 if key=='arrival_sim_s':ax.plot([2.65,3.35],[26,26],color='#b34d51',ls='--',lw=1)
 if key in ('min_cylinder_gap_m','worker_p95_ms'):
  old=[next(r for r in rows if r['scene']==s)[f'ref63_dt0.20_{key}'] for s in scenes]
  ax.scatter(range(4),old,color='black',marker='_',s=130,zorder=5,label='63 uniform 4.0s reference')
handles,legend_labels=axes[0,0].get_legend_handles_labels()
fig.legend(handles,legend_labels,loc='upper center',bbox_to_anchor=(.5,.955),ncol=4,fontsize=9)
fig.suptitle('Stage 3 screening | N=20, RTF=1, normal conditions, one trial per cell',fontsize=14)
fig.tight_layout(rect=[0,0,1,.90]);fig.savefig(OUT/'screening_metrics.png',dpi=180)
