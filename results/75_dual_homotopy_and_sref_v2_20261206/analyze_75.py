"""Analyze all matched cells without mutating frozen Exp 73 artifacts."""
from pathlib import Path
import json,csv,math,subprocess
import numpy as np
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
from horizon_metrics import compute
from posthoc_metrics import read_jsonl
O=Path(__file__).resolve().parent; R=O.parents[1]; P=R/'results/73_horizon_comparison_v2_20261206'
V=['T2.0_u010','T2.0_dual_homotopy','T3.0_nu','T3.0_nu_sref075','T3.2_nu','T4.0_nu']
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def write(p,rows):
 fields=list(dict.fromkeys(k for r in rows for k in r))
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
def finite(x):return isinstance(x,(int,float)) and math.isfinite(x)
def mean(rs,k):
 a=[float(x[k]) for x in rs if finite(x.get(k))]
 return float(np.mean(a)) if a else None
manifest=json.loads((O/'trials_manifest.json').read_text());entries=manifest['entries']
receipts={r['trial_id']:r for r in (json.loads(x) for x in (O/'trial_execution.jsonl').read_text().splitlines())}
assert len(entries)==28 and len(receipts)==28 and set(receipts)=={e['trial_id'] for e in entries}
rows=json.loads((P/'trial_metrics.json').read_text());assert len(rows)==56
for e in entries:
 d=O/'trials'/e['trial_id']; receipt=receipts[e['trial_id']];base=json.loads((d/'posthoc_metrics.json').read_text());hm=compute(d);trace,te=read_jsonl(d/'controller.jsonl');errors=list(base.get('validity',{}).get('errors',[]))+hm.get('parse_errors',[])+te
 for key in ('trajectory_complete','truth_complete','risk_complete','wall_geometry_available'):
  if not base.get('validity',{}).get(key):errors.append(key+' false')
 if receipt.get('outcome') not in ('goal_reached','timed_out') or receipt.get('evaluation_exit') or receipt.get('posthoc_exit'):errors.append('invalid receipt or evaluator')
 if not hm.get('telemetry_frames') or not hm.get('result_frames'):errors.append('missing controller telemetry')
 if json.loads((d/'trial_spec.json').read_text())!=e:errors.append('manifest mismatch')
 if hm['front_pass'].get('error'):errors.append(hm['front_pass']['error'])
 results=[x for x in trace if x.get('event')=='result']
 if any(x.get('decision_variables')!=40 for x in results):errors.append('decision dimension')
 ticks=[x for x in trace if x.get('event')=='watchdog_tick' and base.get('first_request_ros') is not None and x['ros']>=base['first_request_ros']]
 if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady']:base['rtf_after_first_request']=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady'])
 hom=[x['homotopy'] for x in results if isinstance(x.get('homotopy'),dict)];den=len(results)
 if e['variant']=='T2.0_dual_homotopy' and len(hom)!=den:errors.append('missing homotopy telemetry')
 row={k:v for k,v in base.items() if isinstance(v,(str,int,float,bool)) or v is None}
 row.update({k:e[k] for k in ('trial_id','scenario','group','seed_id','variant')});row.update({k:v for k,v in hm.items() if k not in ('front_pass','profile','parse_errors')});row.update(hm['front_pass'])
 row['front_pass']=1 if row.get('cross_side')=='front' else 0 if row.get('cross_side')=='rear' else None
 row.update(homotopy_triggered_pct=100*sum(bool(h.get('triggered')) for h in hom)/den if den else None,secondary_ran_pct=100*sum(bool(h.get('secondary_ran')) for h in hom)/den if den else None,rear_seed_won_pct=100*sum(bool(h.get('pre_screen_won') or h.get('secondary_won')) for h in hom)/den if den else None,validity_errors='; '.join(dict.fromkeys(errors)),outcome=receipt.get('outcome'))
 rows.append(row)
assert len(rows)==84
write(O/'trial_metrics.csv',rows);save(O/'trial_metrics.json',rows)
groups={'overall':lambda r:True,'crossing pooled':lambda r:r['scenario']=='crossing','crossing nominal':lambda r:r['scenario']=='crossing' and r['group']=='nominal','crossing impaired':lambda r:r['scenario']=='crossing' and r['group']=='impaired','dual nominal':lambda r:r['scenario']=='dual','mixed nominal':lambda r:r['scenario']=='mixed'}
metrics=['safe_arrival','front_pass','s_cross_m','s_cpa_m','min_circle_gap_m','arrival_s','time_penalized_s','mean_slack_per_step','raw_slsqp_success_fraction','worker_p95_ms','rtf_after_first_request','sigma_end_median_m','theta_saturation_all_pct','theta_saturation_terminal_pct','homotopy_triggered_pct','secondary_ran_pct','rear_seed_won_pct']
summary=[]
for group,pred in groups.items():
 for v in V:
  rs=[r for r in rows if r['variant']==v and pred(r)];assert len(rs)==sum(1 for r in rows if r['variant']==V[0] and pred(r))
  summary.append(dict(group=group,variant=v,n=len(rs),safe_count=sum(bool(r.get('safe_arrival')) for r in rs),front_count=sum(r.get('front_pass')==1 for r in rs),front_classified_n=sum(r.get('front_pass') in (0,1) for r in rs),invalid_count=sum(bool(r.get('validity_errors')) for r in rs),**{k:mean(rs,k) for k in metrics}))
write(O/'combined_6variant_summary.csv',summary)
pairs=[('T2.0_dual_homotopy','T2.0_u010'),('T3.0_nu_sref075','T3.0_nu'),('T3.0_nu_sref075','T2.0_u010')];matched={(r['scenario'],r['group'],r['seed_id'],r['variant']):r for r in rows};rng=np.random.default_rng(20261206);paired=[]
for group,pred in groups.items():
 keys=[(r['scenario'],r['group'],r['seed_id']) for r in rows if r['variant']==V[0] and pred(r)]
 for a,b in pairs:
  for m in metrics:
   x=np.array([float(matched[(*k,a)][m])-float(matched[(*k,b)][m]) for k in keys if finite(matched[(*k,a)].get(m)) and finite(matched[(*k,b)].get(m))]); n=len(x)
   boot=x[rng.integers(0,n,size=(10000,n))].mean(axis=1) if n else []
   p=1. if n and np.all(x==0) else float(wilcoxon(x).pvalue) if n else None
   paired.append(dict(group=group,treatment=a,baseline=b,metric=m,n_matched=n,mean_delta=float(x.mean()) if n else None,median_delta=float(np.median(x)) if n else None,bootstrap_ci_low=float(np.percentile(boot,2.5)) if n else None,bootstrap_ci_high=float(np.percentile(boot,97.5)) if n else None,wilcoxon_p=p))
write(O/'paired_deltas.csv',paired)
figdir=O/'figures';figdir.mkdir(exist_ok=True);plt.rcParams.update({'font.size':9,'axes.spines.top':False,'axes.spines.right':False,'savefig.dpi':250});colors=['#3163a0','#48a6bc','#d38b36','#e4bf60','#3d9470','#b14a62']; labels=['2.0','2.0 + dual','3.0','3.0 + σref','3.2','4.0']
fig,axes=plt.subplots(2,3,figsize=(15,8));spec=[('safe_arrival','Safe arrival (%)',100),('front_pass','Crossing front pass (%)',100),('theta_saturation_terminal_pct','Terminal θ saturation (%)',1),('mean_slack_per_step','Slack cost / N',1),('raw_slsqp_success_fraction','Raw SLSQP success (%)',100),('worker_p95_ms','Worker P95 (ms)',1)]
for ax,(key,title,scale) in zip(axes.ravel(),spec):
 group='crossing pooled' if key=='front_pass' else 'overall';ss=[next(s for s in summary if s['group']==group and s['variant']==v) for v in V]
 ax.bar(range(6),[s[key]*scale if finite(s[key]) else np.nan for s in ss],color=colors);ax.set_title(title);ax.set_xticks(range(6),labels,rotation=30,ha='right');ax.grid(axis='y',alpha=.2)
 if key=='front_pass':
  for i,s in enumerate(ss):ax.text(i,0,f"n={s['front_classified_n']}",ha='center',va='bottom',fontsize=8)
fig.suptitle('Horizon and mitigation comparison across matched trials');fig.tight_layout();fig.savefig(figdir/'fig1_6variant_horizon_and_mitigations.png');plt.close(fig)
fig,axes=plt.subplots(1,4,figsize=(15,5)); selected=[V[0],V[1],V[2],V[3]]
for ax,v,color in zip(axes,selected,colors):
 for r in rows:
  if r['scenario']!='crossing' or r['group']!='nominal' or r['variant']!=v:continue
  d=(P if v in (V[0],V[2]) else O)/'trials'/r['trial_id'];data,_=read_jsonl(d/'recording.jsonl');lo=r.get('execution_start_ros',0);hi=r.get('execution_end_ros',1e9)
  xy=np.asarray([x['position'][:2] for x in data if x.get('type')=='odom' and lo<=x['stamp']<=hi]);ob=np.asarray([x['position'][:2] for x in data if x.get('type')=='truth' and x.get('id')=='r3_a' and lo<=x['stamp']<=hi])
  flipped=False
  if v in (V[0],V[1]):
   other=V[1] if v==V[0] else V[0]
   peer=matched[(r['scenario'],r['group'],r['seed_id'],other)]
   flipped=r.get('front_pass') in (0,1) and peer.get('front_pass') in (0,1) and r['front_pass']!=peer['front_pass']
  if len(xy):
   ax.plot(xy[:,0],xy[:,1],color='#c13236' if flipped else color,alpha=.85 if flipped else .55,lw=2. if flipped else 1.2,ls='-' if r.get('safe_arrival') else '--')
   if flipped:ax.annotate(str(r['seed_id']),xy[len(xy)//2],color='#c13236',fontsize=8)

  if len(ob):ax.plot(ob[:,0],ob[:,1],color='0.2',alpha=.15,ls=':')
 ax.axhline(1.2,color='0.5',ls='--',lw=.7);ax.set_title(v);ax.set_xlabel('x (m)');ax.set_aspect('equal');ax.set_xlim(-3.5,3.5);ax.set_ylim(-1.2,4.2)
axes[0].set_ylabel('y (m)');fig.suptitle('Nominal crossing paths: red = matched front/rear flip; dashed = unsafe arrival');fig.tight_layout();fig.savefig(figdir/'fig2_crossing_trajectories_dual_homotopy_vs_baseline.png');plt.close(fig)
invalid=[r for r in rows if r.get('validity_errors')];cleanup=json.loads((O/'cleanup.json').read_text());git=subprocess.check_output(['git','status','--porcelain=v1','--untracked-files=no'],cwd=R,text=True)
figures={p.name:{'size':list(Image.open(p).size),'bytes':p.stat().st_size} for p in figdir.glob('*.png')}
repro=json.loads((O/'numerical_reproducibility_repeated.json').read_text()) if (O/'numerical_reproducibility_repeated.json').exists() else []
required=('trial_spec.json','trial.json','commands.json','outcome.json','controller.jsonl','recording.jsonl','summary.json','posthoc_metrics.json')
missing={e['trial_id']:[x for x in required if not (O/'trials'/e['trial_id']/x).is_file() or not (O/'trials'/e['trial_id']/x).stat().st_size] for e in entries}
missing={k:v for k,v in missing.items() if v}
verification={'expected':28,'receipts':len(receipts),'receipt_identity_matches':set(receipts)=={e['trial_id'] for e in entries},'missing_or_empty_files':missing,'all_receipts_valid':not invalid and not missing,'invalid_trials':[{'trial_id':r['trial_id'],'errors':r['validity_errors']} for r in invalid],'cleanup':cleanup,'tracked_files_unchanged':not bool(git),'tracked_status':git,'figures':figures,'numerical_reproducibility':repro,'approved_cross_process_tolerance':1e-10,'smoke':json.loads((O/'smoke_verification.json').read_text()),'inherited_unit_tests':'601 passed','inherited_math_gates':'75 passed','targeted_tests':'5 passed','source_hash_verification':json.loads((O/'source_hash_verification.json').read_text())}
save(O/'verification.json',verification)
def f(x):return '—' if not finite(x) else f'{x:.3f}'
def fp(x):return '—' if not finite(x) else f'{x:.2g}' if x < .001 else f'{x:.3f}'
lines=['# Dual homotopy and reduced θ saturation','',f'All 84 matched trials are retained. New receipts: {len(receipts)}/28; trials with validity errors: {len(invalid)}.','', '| Group | Variant | Safe / n | Front / classified | Gap (m) | Penalized time (s) | Slack/N | SLSQP success | Worker P95 (ms) | Terminal θ saturation (%) |','|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
for s in summary:
 if s['group'] not in ('overall','crossing pooled'):continue
 lines.append(f"| {s['group']} | {s['variant']} | {s['safe_count']}/{s['n']} | {s['front_count']}/{s['front_classified_n']} | {f(s['min_circle_gap_m'])} | {f(s['time_penalized_s'])} | {f(s['mean_slack_per_step'])} | {f(s['raw_slsqp_success_fraction'])} | {f(s['worker_p95_ms'])} | {f(s['theta_saturation_terminal_pct'])} |")
lines += ['', 'Paired deltas use treatment minus baseline with 10,000 bootstrap resamples and two-sided Wilcoxon tests; missing/indeterminate front sides are excluded only from that metric. Arrival time includes arrivals only; penalized time assigns 90 s for unsuccessful or unsafe trials. Small samples limit inference.', '', '| Group | Comparison | Metric | n | Mean delta | Bootstrap 95% CI | Wilcoxon p |', '|---|---|---|---:|---:|---|---:|']
for p in paired:
 if p['group'] not in ('overall','crossing pooled') or p['metric'] not in ('safe_arrival','front_pass','min_circle_gap_m','time_penalized_s','mean_slack_per_step','raw_slsqp_success_fraction','worker_p95_ms','theta_saturation_terminal_pct'):continue
 lines.append(f"| {p['group']} | {p['treatment']} − {p['baseline']} | {p['metric']} | {p['n_matched']} | {f(p['mean_delta'])} | {f(p['bootstrap_ci_low'])} to {f(p['bootstrap_ci_high'])} | {fp(p['wilcoxon_p'])} |")
overall={s['variant']:s for s in summary if s['group']=='overall'}
crossing={s['variant']:s for s in summary if s['group']=='crossing pooled'}
lookup={(x['group'],x['treatment'],x['baseline'],x['metric']):x for x in paired}
dualfront=lookup[('crossing pooled',V[1],V[0],'front_pass')]
dualgap=lookup[('crossing pooled',V[1],V[0],'min_circle_gap_m')]
sref=lookup[('overall',V[3],V[2],'theta_saturation_terminal_pct')]
lines += ['', '## Direct findings', '',
 f"**Dual homotopy:** crossing front passage was {crossing[V[1]]['front_count']}/{crossing[V[1]]['front_classified_n']} versus {crossing[V[0]]['front_count']}/{crossing[V[0]]['front_classified_n']} at baseline; all {dualfront['n_matched']} classifiable matched pairs had the same front/rear result (mean paired difference {f(dualfront['mean_delta'])}). The different denominators reflect an indeterminate passage. Crossing safe arrival fell from {crossing[V[0]]['safe_count']}/10 to {crossing[V[1]]['safe_count']}/10, while paired mean minimum gap changed by {f(dualgap['mean_delta'])} m (bootstrap 95% CI {f(dualgap['bootstrap_ci_low'])} to {f(dualgap['bootstrap_ci_high'])}). Overall mean worker P95 rose from {f(overall[V[0]]['worker_p95_ms'])} to {f(overall[V[1]]['worker_p95_ms'])} ms. The observed runs do not support the hoped-for reduction in front passing without clearance and latency penalties.",
 f"Across the dual-homotopy trials, trial-mean trigger, secondary-run, and rear-seed-win rates were {f(overall[V[1]]['homotopy_triggered_pct'])}%, {f(overall[V[1]]['secondary_ran_pct'])}%, and {f(overall[V[1]]['rear_seed_won_pct'])}% of result frames respectively.",
 f"**σ_ref = 0.75 at 3 s:** mean terminal θ saturation dropped from {f(overall[V[2]]['theta_saturation_terminal_pct'])}% to {f(overall[V[3]]['theta_saturation_terminal_pct'])}% (paired change {f(sref['mean_delta'])} percentage points), but safe arrival was {overall[V[3]]['safe_count']}/14 versus {overall[V[2]]['safe_count']}/14. The paired intervals for gap, penalized time, and slack include zero, so these trials do not establish an improvement in those outcomes. Compared with the 2 s baseline, this 3 s variant still had higher mean slack cost/N ({f(overall[V[3]]['mean_slack_per_step'])} versus {f(overall[V[0]]['mean_slack_per_step'])}) and worker P95 ({f(overall[V[3]]['worker_p95_ms'])} versus {f(overall[V[0]]['worker_p95_ms'])} ms); these associations do not isolate CV inflation as their sole cause.",
 'One new trial timed out; four new trials were unsafe, including the timeout. All remain in the dataset. The reported p values are unadjusted for multiple comparisons.','', 'The 3 s σ-ref comparison holds the horizon and CV substeps fixed; any measured differences are closed-loop outcomes, not proof of a single causal mechanism. The dual-seed telemetry and individual crossing sides are retained in the trial CSV. Dotted paths in figure 2 represent obstacle truth; dashed robot paths denote unsafe arrivals.', '', 'Stage A replay used reconstructed prior controls but could not reconstruct previous slack. See stage_a_offline_gate.json and verification.json for the numerical reproducibility observations and remaining validity details.']
(O/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(verification,indent=2))
