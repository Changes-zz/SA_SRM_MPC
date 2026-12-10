import json,csv
from pathlib import Path
import numpy as np
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent
trials=[json.loads(p.read_text()) for p in sorted((OUT/'part1_trials').glob('*.json'))]
rows=[x['metrics'] for x in trials]
for item,row in zip(trials,rows):
 terminal=np.array([t['theta_terminal'] for t in item['trace']])
 # Measure variation over time for each obstacle at a fixed lookahead;
 # pooling different horizon indices would create a spurious transition.
 row['theta_dynamic_range']=float(np.max(np.ptp(terminal,axis=0)))
def write(path,data):
 if not data:return
 with path.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
write(OUT/'part1_trial_metrics.csv',rows)
metrics=['arrived','collision_free','posthoc_risk_mean','safe_arrival','min_circle_gap_m','time_penalized_s','posthoc_risk_integral','arrival_s','path_length_m','posthoc_risk_peak','raw_slsqp_success_fraction','mean_solve_ms','mean_slack_per_step','theta_min','theta_median','theta_max','theta_dynamic_range','theta_obs_contrast']
def finite(x):return isinstance(x,(int,float,bool)) and np.isfinite(x)
summary=[];paired=[]
for scenario in ('occlusion_recapture_close','heterogeneous_dual'):
 for weight in (2.,5.,10.):
  block=[r for r in rows if r['scenario']==scenario and r['lambda_r']==weight]
  for variant in ('adaptive','theta0','theta5','no_srm'):
   subset=[r for r in block if r['variant']==variant]
   if subset:
    row={'scenario':scenario,'lambda_r':weight,'variant':variant,'n':len(subset)}
    for metric in metrics:
     values=[r[metric] for r in subset if finite(r.get(metric))]
     row[metric+'_mean']=float(np.mean(values)) if values else None
    summary.append(row)
  base={r['seed']:r for r in block if r['variant']=='adaptive'}
  for metric in metrics:
   tests=[]
   for variant in ('theta0','theta5','no_srm'):
    cmp={r['seed']:r for r in block if r['variant']==variant};ids=[i for i in sorted(base.keys() & cmp.keys()) if finite(base[i].get(metric)) and finite(cmp[i].get(metric))]
    if not ids:continue
    delta=np.array([cmp[i][metric]-base[i][metric] for i in ids]);rng=np.random.default_rng(761)
    boot=rng.choice(delta,(10000,len(delta)),replace=True).mean(axis=1)
    p=1. if np.all(delta==0) else float(wilcoxon(delta,alternative='two-sided').pvalue)
    test=dict(scenario=scenario,lambda_r=weight,metric=metric,comparison=variant+' - adaptive',n=len(ids),mean_delta=float(np.mean(delta)),ci_low=float(np.quantile(boot,.025)),ci_high=float(np.quantile(boot,.975)),p_wilcoxon=p,p_holm=1.)
    tests.append(test)
   ordered=sorted(range(len(tests)),key=lambda i:tests[i]['p_wilcoxon']);adj=0.
   for rank,i in enumerate(ordered):
    adj=max(adj,min(1.,(len(tests)-rank)*tests[i]['p_wilcoxon']));tests[i]['p_holm']=adj
   paired.extend(tests)
write(OUT/'part1_summary.csv',summary);write(OUT/'part1_paired_deltas.csv',paired)
figdir=OUT/'figures';figdir.mkdir(exist_ok=True)
fig,axes=plt.subplots(4,4,figsize=(15,12),constrained_layout=True)
blocks=[(s,w) for s in ('occlusion_recapture_close','heterogeneous_dual') for w in (2.,10.)]
for j,(s,w) in enumerate(blocks):
 for i,metric in enumerate(metrics[:4]):
  ax=axes[i,j]; data=[[r[metric] for r in rows if r['scenario']==s and r['lambda_r']==w and r['variant']==v] for v in ('adaptive','theta0','theta5','no_srm')]
  if all(data):ax.boxplot(data,labels=['A','θ0','θ5','off'],showfliers=True)
  if i==0:ax.set_title(f'{s}\nλ={w:g}')
  if j==0:ax.set_ylabel(metric)
fig.suptitle(f'Tier 1 — {len(rows)} of 320 trials');fig.savefig(figdir/'fig1_tier1_uncertainty_contrast_ablation.png',dpi=200);plt.close(fig)
fig,axes=plt.subplots(2,2,figsize=(12,7),constrained_layout=True)
for j,scenario in enumerate(('occlusion_recapture_close','heterogeneous_dual')):
 x=next((t for t in trials if t['metrics']['scenario']==scenario and t['metrics']['lambda_r']==2 and t['metrics']['seed']==0 and t['metrics']['variant']=='adaptive'),None)
 if x:
  traces=x['trace'];times=[t['t'] for t in traces]
  for index in range(len(traces[0]['sigma_terminal'])):
   axes[0,j].plot(times,[t['sigma_terminal'][index] for t in traces],label=f'Obstacle {index+1}')
   axes[1,j].plot(times,[t['theta_terminal'][index] for t in traces],label=f'Obstacle {index+1}')
  if j==0:
   for ax in axes[:,j]: ax.axvspan(4.5,6.,color='grey',alpha=.2,label='dropout')
  axes[0,j].set_title(scenario);axes[0,j].legend()
for ax in axes[0]:ax.set_ylabel('terminal σ (m)')
for ax in axes[1]:ax.set_ylabel('terminal θ');ax.set_xlabel('Time (s)')
fig.suptitle('Seed 0 — terminal-horizon uncertainty and adaptive θ');fig.savefig(figdir/'fig2_adaptive_theta_dynamics_and_heterogeneity.png',dpi=200);plt.close(fig)
print('rows',len(rows),'paired',len(paired))
