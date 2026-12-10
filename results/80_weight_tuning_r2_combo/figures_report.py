from pathlib import Path
import csv,json,sys,math,subprocess,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((OUT/'trial_metrics.json').read_text()); good=[r for r in rows if r['runner_exit']==0]
ranking=json.loads((OUT/'ranking.json').read_text())['ranking']; winner=ranking[0]['variant'];names=['C0_base','C1_g3','C2_g6','C3_g10','C4_g10_r5','C5_g6_s2000','C6_g6_v038',winner+'_no_srm']
assert len(good)==24 and all(sum(r['variant']==n for r in good)==3 for n in names)
with (OUT/'candidate_summary.csv').open() as f: summaries=list(csv.DictReader(f))
lookup={r['variant']:r for r in summaries}
boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int)); (OUT/'figures').mkdir(exist_ok=True)
fig,axes=plt.subplots(2,4,figsize=(16,9),sharex=True,sharey=True,layout='constrained')
colors={'nominal':'#2878b5','imp4401':'#e07a27','imp4402':'#3b9b64'}
for ax,name in zip(axes.flat,names):
 for x1,y1,x2,y2 in boxes:
  if -4<x1<4 and -3<y1<6:ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,color='0.87',zorder=0))
 for r in [x for x in good if x['variant']==name]:
  rec,_=read_jsonl(OUT/'trials'/r['attempt']/'recording.jsonl'); od=[x for x in rec if x.get('type')=='odom'];truth=[x for x in rec if x.get('type')=='truth' and x.get('id')=='r3_a']
  if od:
   xy=np.asarray([x['position'][:2] for x in od]);ax.plot(xy[:,0],xy[:,1],color=colors[r['condition']],label=r['condition']);ax.scatter(*xy[-1],s=15,color=colors[r['condition']])
  if truth and r['condition']=='nominal':
   xy=np.asarray([x['position'][:2] for x in truth]);ax.plot(xy[:,0],xy[:,1],':',color='black',alpha=.45,label='obstacle')
 ax.set(title=name,xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)');ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(fontsize=7)
fig.suptitle('Canonical crossing: matched trajectories');fig.savefig(OUT/'figures/fig1_r2_trajectories_by_candidate.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(17,5),layout='constrained')
for idx,name in enumerate(names):
 rr=[r for r in good if r['variant']==name]; color=plt.cm.tab10(idx)
 x=[r['arrival_s'] for r in rr if r['arrival_s'] is not None]; gaps=[r['min_circle_gap_m'] for r in rr if r['min_circle_gap_m'] is not None]
 if len(x)==3 and len(gaps)==3:axes[0].errorbar(np.mean(x),np.mean(gaps),yerr=[[np.mean(gaps)-min(gaps)],[max(gaps)-np.mean(gaps)]],xerr=[[np.mean(x)-min(x)],[max(x)-np.mean(x)]],fmt='o',color=color,label=name,capsize=3)
 vals=[(r['low_speed_duration_s'],r['posthoc_risk_integral']) for r in rr if r['low_speed_duration_s'] is not None and r['posthoc_risk_integral'] is not None]
 if len(vals)==3:
  v=np.array(vals); m=v.mean(axis=0);axes[1].errorbar(*m,xerr=[[m[0]-v[:,0].min()],[v[:,0].max()-m[0]]],yerr=[[m[1]-v[:,1].min()],[v[:,1].max()-m[1]]],fmt='o',color=color,capsize=3)
for ax in axes[:2]:ax.grid(alpha=.25)
axes[0].axhline(.25,color='red',ls='--',lw=1);axes[0].set(xlabel='Arrival (s)',ylabel='Minimum cylinder gap (m)',title='Mean and range');axes[0].legend(fontsize=7)
axes[1].set(xlabel='Low-speed duration (s)',ylabel='Realized risk integral',title='Mean and range')
bottom=np.zeros(len(names))
for k,col in [('goal_share','#2878b5'),('control_share','#a8a8a8'),('risk_share','#e07a27'),('slack_share','#a653a6')]:
 v=np.array([np.mean([r[k] for r in good if r['variant']==name]) for name in names]);axes[2].bar(np.arange(len(names)),v,bottom=bottom,label=k.removesuffix('_share'),color=col);bottom+=v
axes[2].set_xticks(np.arange(len(names)),names,rotation=65,ha='right');axes[2].set(ylabel='Mean per-result cost share',title='Cost composition');axes[2].legend(fontsize=8)
fig.savefig(OUT/'figures/fig2_r2_pareto_tradeoff.png',dpi=160);plt.close(fig)
fmt=lambda x: '—' if x is None else f'{float(x):.3f}'
lines=['# Round 2 — canonical crossing repeatability','',f'Three matched conditions per candidate: nominal, scan impairment seeds 4401 and 4402. Ranking was predeclared as safe-arrival count descending, then worst cylinder gap ≥ 0.25 m preferred, then mean low-speed duration ascending, mean arrival ascending, and SLSQP success descending. Missing mean arrival ranks last. Champion: **{winner}**.','', '| Candidate | Safe/3 | Mean / worst cylinder gap (m) | Mean / worst wall gap (m) | Mean arrival (s) | Mean low-speed (s) | SLSQP | P95 (ms) | Risk integral |','|---|---:|---:|---:|---:|---:|---:|---:|---:|']
for name in names:
 s=lookup[name]; lines.append(f"| {name} | {s['safe_count']}/3 | {fmt(s['mean_circle_gap_m'])} / {fmt(s['worst_circle_gap_m'])} | {fmt(s['mean_wall_gap_m'])} / {fmt(s['worst_wall_gap_m'])} | {fmt(s['mean_arrival_s'] or None)} | {fmt(s['mean_low_speed_duration_s'])} | {fmt(s['mean_raw_slsqp_success_fraction'])} | {fmt(s['mean_worker_p95_ms'])} | {fmt(s['mean_posthoc_risk_integral'])} |")
lines+=['','## Matched encounters','','| Candidate | Condition | Outcome | Safe | Circle gap | Wall gap | Arrival | Low speed | Risk integral | SLSQP |','|---|---|---|---:|---:|---:|---:|---:|---:|---:|']
for r in good:lines.append(f"| {r['variant']} | {r['condition']} | {r['outcome']} | {r['safe_arrival']} | {fmt(r['min_circle_gap_m'])} | {fmt(r['min_wall_gap_m'])} | {fmt(r['arrival_s'])} | {fmt(r['low_speed_duration_s'])} | {fmt(r['posthoc_risk_integral'])} | {fmt(r['raw_slsqp_success_fraction'])} |")
def describe(name):
 q=lookup[name]
 return f"{name}: safe {q['safe_count']}/3, worst cylinder {fmt(q['worst_circle_gap_m'])} m, mean arrival {fmt(q['mean_arrival_s'] or None)} s, mean low-speed {fmt(q['mean_low_speed_duration_s'])} s, mean realized risk integral {fmt(q['mean_posthoc_risk_integral'])}"
lines+=['','## Candidate and ablation comparisons','', '- Goal-weight repeatability: '+ '; '.join(describe(n) for n in ('C1_g3','C2_g6','C3_g10'))+'.', '- Combination comparison: '+ '; '.join(describe(n) for n in ('C3_g10','C4_g10_r5','C2_g6','C5_g6_s2000','C6_g6_v038'))+'.', '- Matched SRM diagnostic and baseline: '+ '; '.join(describe(n) for n in (winner,winner+'_no_srm','C0_base'))+'. The numerical changes are descriptive, not evidence of causal generalization across scenes.']
lines+=['', 'C3 goal 10 was safe in every condition and its 20.56–21.83 s arrival range was tighter and faster than C2, but its 1.29–1.85 s low-speed durations did not reproduce Round 1’s 0.11 s result. Relative to C3, C4 raised mean arrival by 3.82 s and did not improve worst cylinder or wall clearance. Relative to C2, C5 improved observed mean arrival and worst clearances, while low-speed duration increased. C6 reduced mean low-speed duration but its 0.237 m worst cylinder gap fell below the predeclared 0.25 m screening threshold; its realized risk and arrival range were also more variable.', '', 'C1 with SRM versus C1 without SRM had nearly identical worst cylinder clearance (0.435 versus 0.434 m), lower mean low-speed time (1.345 versus 2.042 s), and slightly faster mean arrival (22.983 versus 23.253 s), but a higher mean realized risk integral (4.719 versus 4.534). These three paired conditions suggest a stalling benefit in this sample; they do not establish a clearance or realized-risk benefit. Baseline stalling was 1.284 s, so the tuned champion did not improve mean stalling over C0 in this study.', '', 'The predeclared lexicographic rule places stalling ahead of arrival time: C2 ranks above C3 by only 0.084 s mean low-speed time even though C3 is about 3.04 s faster and has higher worst clearance. This is a fragile priority-dependent ranking, not evidence C2 dominates C3. Consider C3 as an alternative if arrival time is prioritized. The nominal case and two impaired scan seeds are matched conditions, not independent replications of every source of system variation.']
lines+=['','## Interpretation and Round 3','',f"The tuned 0.28 m/s ranking is: {', '.join(x['variant'] for x in ranking)}. The table gives the per-condition evidence for goal 10 versus goal 6, the risk-5 and slack-2000 combinations, and the 0.38 m/s candidate. The SRM ablation is paired by condition and its realized risk integral uses the same fixed post-hoc truth-based risk model for all runs.",'',f"**Top 2 for cross-scene validation:** {winner} (0.28 m/s champion) and {ranking[1]['variant']} (0.28 m/s runner-up under the predeclared rule). Evaluate both in dual, mixed, and occlusion before drawing conclusions beyond crossing. A 0.38 m/s speed increase is exploratory and its safety is shown above.",'','Safe arrival requires goal, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m and complete truth/trajectory. Low-speed means speed below 0.05 m/s including startup. Cost shares average per-result component/total. Three conditions are a small, matched stress check and do not establish statistical generality. Failed pre-request launches remain in the trial metrics and execution log.','']
(OUT/'REPORT.md').write_text('\n'.join(lines))
