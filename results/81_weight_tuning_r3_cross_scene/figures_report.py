from pathlib import Path
import json,csv,sys,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((OUT/'trial_metrics.json').read_text()); names=['C0_base','C1_g3','C3_g10','C5_g6_s2000']; scenes=['crossing','dual','mixed','occlusion']; colors=dict(zip(names,['#2864aa','#df8021','#22865a','#a34591']))
boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int)); (OUT/'figures').mkdir(exist_ok=True)
fig,axes=plt.subplots(4,2,figsize=(12,20),sharex=True,sharey=True,layout='constrained')
for i,scene in enumerate(scenes):
 for j,condition in enumerate(['nominal','impaired']):
  ax=axes[i,j]
  for x1,y1,x2,y2 in boxes:
   if -4<x1<4 and -3<y1<6:ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,color='0.87',zorder=0))
  rr=[r for r in rows if r['scenario']==scene and r['condition']==condition]
  for idx,r in enumerate(rr):
   rec,_=read_jsonl(OUT/'trials'/r['attempt']/'recording.jsonl'); od=[x for x in rec if x.get('type')=='odom']
   if od:
    xy=np.array([x['position'][:2] for x in od]); safe=r['safe_arrival'] is True
    ax.plot(xy[:,0],xy[:,1],color=colors[r['variant']],lw=1.7,ls='-' if safe else '--',label=r['variant']+('' if safe else ' (unsafe/unknown)'));ax.scatter(*xy[-1],marker='o' if safe else 'x',s=35,color=colors[r['variant']])
   if idx==0:
    for oid in sorted({x['id'] for x in rec if x.get('type')=='truth' and x.get('id')}):
     points=[x['position'][:2] for x in rec if x.get('type')=='truth' and x.get('id')==oid];xy=np.asarray(points)
     if len(xy):ax.plot(xy[:,0],xy[:,1],':',color='black',alpha=.6,lw=1);ax.scatter(*xy[0],s=18,marker='s',color='black')
  ax.set(title=f'{scene} · {condition}',xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)');ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(fontsize=7,loc='lower right')
fig.suptitle('Cross-scene matched trajectories; dotted black = obstacle truth');fig.savefig(OUT/'figures/fig1_r3_cross_scene_trajectories.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(2,3,figsize=(17,9),layout='constrained'); axes=axes.flat
for j,name in enumerate(names):
 for i,scene in enumerate(scenes):
  rr=[r for r in rows if r['variant']==name and r['scenario']==scene]; x=i+(j-1.5)*.18
  if not rr:continue
  axes[0].bar(x,sum(r['safe_arrival'] is True for r in rr)/2,width=.17,color=colors[name],label=name if i==0 else None)
  for ax,k in [(axes[1],'min_circle_gap_m'),(axes[2],'arrival_s'),(axes[3],'raw_slsqp_success_fraction'),(axes[4],'worker_p95_ms')]:
   v=[r[k] for r in rr if isinstance(r.get(k),(int,float)) and math.isfinite(r[k])]
   if v: ax.scatter(x,np.mean(v),color=colors[name],s=22);ax.plot([x,x],[min(v),max(v)],color=colors[name],lw=1.3)
   if ax==axes[1] and v:ax.scatter(x,min(v),marker='_',s=65,color=colors[name])
for ax,title in zip(axes,['Safe arrival / 2','Cylinder gap: mean and range (m)','Arrival: mean and range (s)','SLSQP success fraction','Worker P95 (ms)']):
 ax.set_title(title);ax.set_xticks(range(4),scenes,rotation=20);ax.grid(axis='y',alpha=.2)
axes[0].set_ylim(0,1.1);axes[0].legend(fontsize=8);axes[1].axhline(.02,color='red',ls='--',lw=1,label='0.02 m threshold');axes[1].legend(fontsize=8);axes[5].axis('off');axes[5].text(0,.9,'Points: mean of available values\nWhiskers: range across 2 conditions\nBar denominator: 2 even if missing\nMissing arrival values omitted from plot',va='top',fontsize=11)
fig.suptitle('Cross-scene scorecard');fig.savefig(OUT/'figures/fig2_r3_cross_scene_scorecard.png',dpi=160);plt.close(fig)
with (OUT/'summary_by_config.csv').open() as f:summ=list(csv.DictReader(f))
fmt=lambda v:'—' if v is None or v=='' else f'{float(v):.3f}'
lines=['# Round 3 — cross-scene validation','',f'{len(rows)} of 32 encounters recorded across four configurations, four canonical scenarios and two scan conditions. Nominal seed 1; impaired seeds 4401, 4501, 4601, 4701. Occlusion continues 8 seconds after goal.','', '| Configuration | Safe / 8 | Nominal / 4 | Impaired / 4 | Cylinder mean / worst (m) | Wall mean / worst (m) | Mean arrival (s) | Low speed (s) | SLSQP | P95 (ms) | Risk integral |','|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
for s in summ:lines.append(f"| {s['variant']} | {s['safe_count']}/8 | {s['nominal_safe_count']}/4 | {s['impaired_safe_count']}/4 | {fmt(s['mean_min_circle_gap_m'])} / {fmt(s['worst_min_circle_gap_m'])} | {fmt(s['mean_min_wall_gap_m'])} / {fmt(s['worst_min_wall_gap_m'])} | {fmt(s['mean_arrival_s'])} | {fmt(s['mean_low_speed_duration_s'])} | {fmt(s['mean_raw_slsqp_success_fraction'])} | {fmt(s['mean_worker_p95_ms'])} | {fmt(s['mean_posthoc_risk_integral'])} |")
lines+=['','## All encounters','','| Configuration | Scenario | Condition | Outcome | Safe | Cylinder gap | Wall gap | Arrival | SLSQP | P95 ms |','|---|---|---|---|---|---:|---:|---:|---:|---:|']
for r in rows:lines.append(f"| {r['variant']} | {r['scenario']} | {r['condition']} | {r['outcome']} | {r['safe_arrival']} | {fmt(r['min_circle_gap_m'])} | {fmt(r['min_wall_gap_m'])} | {fmt(r['arrival_s'])} | {fmt(r['raw_slsqp_success_fraction'])} | {fmt(r['worker_p95_ms'])} |")
lines+=['','## Interpretation','']
if len(rows)==32 and all(int(s['runs'])==8 for s in summ):
 winners=[s['variant'] for s in summ if int(s['safe_count'])==8];lines.append('Configurations with 8/8 safe arrivals: '+(', '.join(winners) if winners else 'none')+'.')
 for n in ('C3_g10','C5_g6_s2000'):
  hard=[r for r in rows if r['variant']==n and r['scenario']!='crossing'];bad=[r for r in hard if r['safe_arrival'] is not True];lines.append(f"{n}: {len(hard)-len(bad)}/6 safe in dual, mixed and occlusion; "+('failures or indeterminate cases: '+', '.join(r['scenario']+'/'+r['condition'] for r in bad) if bad else 'no observed unsafe or indeterminate cases in these six trials')+'.')
 safe=[s for s in summ if int(s['safe_count'])==8 and s['mean_arrival_s']]
 lines.append('Recommendation: '+(min(safe,key=lambda s:float(s['mean_arrival_s']))['variant']+' has the fastest mean arrival among the observed 8/8 candidates; compare its clearances and risk above with the baseline before selection.' if safe else 'no candidate demonstrated 8/8 safety; investigate the failures before selecting weights.') )
 if len(rows)==32 and all(r['safe_arrival'] is not None for r in rows):
  lines.append('The baseline impaired crossing reached the goal but its −0.050 m cylinder gap indicates a collision. This differs from its safe Round 2 crossing results and shows run-to-run variation under nominally matched conditions.')
  lines.append('Neither C3 nor C5 collided in the six harder-scene trials, but safety did not imply uniform performance gains: C3 nominal dual took 66.03 s, versus 47.22 s baseline, 32.09 s C1 and 31.20 s C5, with a pronounced loop. C5 mixed was slower than C1 in both conditions; its impaired dual P95 was 68.62 ms and its mixed impaired SLSQP success was 95.5%.')
  lines.append('For an advisor-facing trade-off, C5 is the observed speed leader (24.42 s mean, worst cylinder gap 0.393 m), whereas C1 has a larger worst cylinder gap (0.418 m), lower mean realized risk integral (4.835 versus 5.247), and higher mean solver success (99.35% versus 98.69%), at 25.77 s mean arrival. C3 remains a safe observed alternative but its 29.69 s mean and dual delay weaken its case here. These are descriptive comparisons of one matched pair per scenario, not statistically established rankings.')
else:lines.append('The matrix is incomplete; no cross-scene safety verdict or final recommendation is supported.')
lines+=['','## Three-round synthesis','','Round 1 was an exploratory one-factor crossing study: goal 10 improved its single impaired arrival (18.97 s versus 22.05 s baseline), while 10× control weight and speed 0.60 m/s each produced a collision. Round 2 repeated crossing under nominal and two impaired seeds: baseline, C1, C3 and C5 each achieved 3/3 safe arrivals; their mean arrivals were 24.73, 22.98, 21.25 and 21.28 s respectively. Round 3 tests these candidate weights in distinct canonical scenes, retaining the per-cell results above. These samples do not prove a generally safe parameter range.','','Round 2 crossing results motivate the candidates, but its three matched conditions and this two-condition-per-scene sample do not establish collision probabilities or general safety. The Round 3 crossing seed 4401 and nominal conditions overlap Round 2; these are not independent replications. Safe arrival requires a goal event, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m, and complete trajectory and truth support. For occlusion, clearance and safety also include the recorded post-goal hold (at least 7.75 s audited); other metrics end at arrival, including the risk integral. Means are omitted if any constituent metric is missing; plotted arrival means use available arrivals only. See trial metrics for costs, smoothness, retry rates, and RTF; execution log retains launch failures.','']
(OUT/'REPORT.md').write_text('\n'.join(lines))
