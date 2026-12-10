"""Publication-style static comparisons from retained data only; run after timing trials."""
import json,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D
from prepare import OUT,ROOT,REF,SCENES
sys.path.insert(0,str(ROOT/'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((OUT/'summary.json').read_text())+json.loads((OUT/'reference58_summary.json').read_text())
colors={'58':'#4877ae','stage4':'#dc8133'}

def metrics(filename,keys,labels,percent):
 fig,axes=plt.subplots(2,len(keys),figsize=(4.15*len(keys),8.3),squeeze=False)
 for i,group in enumerate(('nominal','impaired')):
  for ax,key,label in zip(axes[i],keys,labels):
   scale=100 if key in percent else 1
   for offset,version in ((-.18,'58'),(.18,'stage4')):
    sets=[[r[key]*scale for r in rows if r['version']==version and r['group']==group and r['scene']==s and r[key] is not None] for s in SCENES]
    means=np.array([np.mean(a) if a else np.nan for a in sets]);lo=np.array([min(a) if a else np.nan for a in sets]);hi=np.array([max(a) if a else np.nan for a in sets])
    ax.bar(np.arange(4)+offset,means,width=.34,color=colors[version],alpha=.85,label='58 uniform 2.0s' if version=='58' else 'Stage4 nonuniform 3.2s')
    ax.errorbar(np.arange(4)+offset,means,yerr=np.maximum(0,np.array([means-lo,hi-means])),fmt='none',color='#202530',capsize=4,lw=1)
    for j,a in enumerate(sets):
     ax.scatter(np.full(len(a),j+offset),a,c='#202530',s=9,zorder=5,alpha=.6)
   ax.set_xticks(range(4),SCENES,rotation=15);ax.set_ylabel(label);ax.grid(axis='y',alpha=.18)
   ax.set_title(f'{group}: '+('3 runs / scene' if group=='nominal' else 'noise 0.01m + delay 0.05s, 1 run / scene'),fontsize=9)
   if key=='worker_p95_ms':ax.axhline(85,color='#b94d55',ls='--',lw=1)
   if key in ('min_cylinder_gap_m','min_wall_gap_m'):ax.axhline(.02,color='#b94d55',ls='--',lw=1)
   if key in percent:
    if key=='acceptance_rate':ax.axhline(99,color='#b94d55',ls='--',lw=1)
    ax.set_ylim(0,105)
 handles,labels=axes[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,.955),ncol=2)
 fig.suptitle('Stage 4 vs historical 58 | bars: means; whiskers: min-max; dots: individual runs',fontsize=13)
 
 if filename=='solver_health.png':fig.text(.5,.01,'* Historical 58 raw success reconstructed from status / fallback; new logs use solver_success.',ha='center',fontsize=9)
 fig.tight_layout(rect=[0,.04 if filename=='solver_health.png' else 0,1,.90]);fig.savefig(OUT/filename,dpi=180);plt.close(fig)
metrics('validation_overview.png',['arrival_s','min_cylinder_gap_m','min_wall_gap_m','worker_p95_ms'],['Arrival from first request (s)','Minimum cylinder gap (m)','Minimum wall gap (m)','Worker P95 (ms)'],set())
metrics('solver_health.png',['acceptance_rate','raw_slsqp_success_rate','budget_candidate_fraction'],['Accepted results (%)','Raw SLSQP success (%) *','Budget candidates (%)'],{'acceptance_rate','raw_slsqp_success_rate','budget_candidate_fraction'})
# Explicit historical qualification for raw-success reconstruction.
fig,axes=plt.subplots(2,4,figsize=(15.5,10.6),sharex=True,sharey=True)
for i,group in enumerate(('nominal','impaired')):
 for j,scene in enumerate(SCENES):
  ax=axes[i,j];d=OUT/group/f'{scene}_01'
  for x,y,x1,y1 in occupied_boxes(np.loadtxt(d/'map.txt',dtype=int)):
   ax.add_patch(Rectangle((x,y),x1-x,y1-y,facecolor='#d8dce1',edgecolor='white',lw=.2))
  for version,base in [('58',REF),('stage4',OUT)]:
   for rep in range(1,4 if group=='nominal' else 2):
    xy=[]
    for line in (base/group/f'{scene}_{rep:02}'/'recording.jsonl').open():
     r=json.loads(line)
     if r['type']=='odom':xy.append(r['position'])
    xy=np.asarray(xy);ax.plot(xy[:,0],xy[:,1],color=colors[version],lw=1.5,alpha=.75,ls='--' if version=='58' else '-')
  ax.scatter([0,0],[-1,4],c=['#202530','#32936b'],s=22,zorder=6)
  ax.set_title(f'{group} | {scene}',fontsize=11);ax.set_aspect('equal');ax.set_xlim(-2.5,2.5);ax.set_ylim(-1.7,5);ax.grid(alpha=.15)
  if i==1:ax.set_xlabel('x (m)')
  if j==0:ax.set_ylabel('y (m)')
fig.suptitle('All retained trajectories | repeated trials, not frame-paired | robot radius 0.30 m',fontsize=13)
fig.legend([Line2D([0],[0],color=colors['58'],ls='--'),Line2D([0],[0],color=colors['stage4'])],['58 uniform 2.0s','Stage4 nonuniform 3.2s'],ncol=2,loc='upper center',bbox_to_anchor=(.5,.96))
fig.tight_layout(rect=[0,0,1,.92]);fig.savefig(OUT/'trajectories.png',dpi=175);plt.close(fig)
print('Generated validation_overview.png, solver_health.png and trajectories.png')
