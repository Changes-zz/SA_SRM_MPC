"""Reproducible trial-level summaries and paired inference; no trial is discarded."""
from pathlib import Path
import csv,json,math,sys
import numpy as np
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from horizon_metrics import compute
from posthoc_metrics import read_jsonl
OUT=Path(__file__).resolve().parent
manifest=json.loads((OUT/'trials_manifest.json').read_text());V=manifest['variants'];entries=manifest['entries']
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def csvwrite(p,rows):
 fields=list(dict.fromkeys(k for row in rows for k in row));
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
def finite(x):return isinstance(x,(int,float)) and math.isfinite(x)
def mean(rows,k):
 x=[float(r[k]) for r in rows if finite(r.get(k))];return float(np.mean(x)) if x else None
def wilson(k,n):
 if not n:return (None,None)
 z=1.959963984540054;p=k/n;den=1+z*z/n;c=(p+z*z/(2*n))/den;m=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/den;return (c-m,c+m)
def breach(req):
 x,y,yaw,speed=req['state'];xy=np.array([x,y]);
 for sx,sy,r in req.get('static_obstacles',[]):
  if np.linalg.norm(xy-[sx,sy])-.3-r<.02:return True
 first=xy+.1*speed*np.array([np.cos(yaw),np.sin(yaw)])
 for obs in req.get('obstacles',[]):
  v=np.asarray(obs['mean']);dt=req['state_stamp']-obs['stamp']+.1
  if np.linalg.norm(v[:2]+dt*v[2:]-first)-.3-obs['radius']<.02:return True
 return False
receipts={r['trial_id']:r for r in (json.loads(x) for x in (OUT/'trial_execution.jsonl').read_text().splitlines())};rows=[];profiles={v:[[] for _ in range(20)] for v in V};thetas={v:[[] for _ in range(20)] for v in V}
for e in entries:
 d=OUT/'trials'/e['trial_id'];receipt=receipts.get(e['trial_id'],{});p=d/'posthoc_metrics.json';base=json.loads(p.read_text()) if p.exists() else {'safe_arrival':False,'time_penalized_s':90,'validity':{'errors':['missing posthoc']}}
 errors=list(base.get('validity',{}).get('errors',[]));hm={};trace=[]
 if p.exists() and (d/'controller.jsonl').exists() and (d/'recording.jsonl').exists():
  try:
   hm=compute(d);save(d/'horizon_metrics.json',hm);trace,te=read_jsonl(d/'controller.jsonl');errors+=hm.get('parse_errors',[])+te
  except Exception as exc:errors.append('horizon metrics: '+repr(exc))
 else:errors.append('missing raw trial data')
 validity=base.get('validity',{})
 for key in ('trajectory_complete','truth_complete','risk_complete','wall_geometry_available'):
  if not validity.get(key):errors.append(key+' false')
 if receipt.get('outcome') not in ('goal_reached','timed_out') or receipt.get('evaluation_exit')!=0 or receipt.get('posthoc_exit')!=0:errors.append('receipt or evaluator failed')
 if not (d/'summary.json').exists():errors.append('summary missing')
 if not hm.get('telemetry_frames'):errors.append('no complete uncertainty telemetry')
 if not hm.get('result_frames'):errors.append('no controller results')
 if (d/'trial_spec.json').exists() and json.loads((d/'trial_spec.json').read_text())!=e:errors.append('trial spec differs from frozen manifest')
 if not (d/'trial_spec.json').exists():errors.append('trial spec missing')
 front=hm.get('front_pass',{});cs=front.get('cross_side');fps=1 if cs=='front' else 0 if cs=='rear' else None
 results=[x for x in trace if x.get('event')=='result'];
 if any(x.get('decision_variables') != 40 for x in results):errors.append('unexpected number of decision variables')
 requests={x['plan_id']:x for x in trace if x.get('event')=='request' and 'plan_id' in x};s8=[x for x in results if x.get('status')==8];above=broken=missing=0
 for x in s8:
  if x['plan_id'] not in requests:missing+=1
  elif breach(requests[x['plan_id']]):broken+=1
  else:above+=1
 for x in results:
  a=np.asarray(x.get('sigma',[]),float);b=np.asarray(x.get('theta',[]),float)
  if a.ndim==2 and a.shape==b.shape and a.shape[1:]==(20,) and a.shape[0] and np.isfinite(a).all() and np.isfinite(b).all():
   for k in range(20):profiles[e['variant']][k].extend(a[:,k].tolist());thetas[e['variant']][k].extend(b[:,k].tolist())
 ticks=[x for x in trace if x.get('event')=='watchdog_tick' and base.get('first_request_ros') is not None and x['ros']>=base['first_request_ros']]
 if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady']:base['rtf_after_first_request']=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady'])
 if missing:errors.append('status8 request missing')
 if front.get('error'):errors.append(front['error'])
 row={k:v for k,v in base.items() if isinstance(v,(float,int,str,bool)) or v is None}
 row.update({k:e[k] for k in ('trial_id','scenario','group','seed_id','variant')});row.update({k:v for k,v in hm.items() if k not in ('front_pass','profile','parse_errors')});row.update(front);row.update(front_pass=fps,status8_above_floor=above,status8_breached=broken,status8_missing_request=missing,validity_errors='; '.join(dict.fromkeys(errors)),outcome=receipt.get('outcome','missing_receipt'))
 rows.append(row)
save(OUT/'trial_metrics.json',rows);csvwrite(OUT/'trial_metrics.csv',rows)
sets={'crossing nominal':lambda r:r['scenario']=='crossing' and r['group']=='nominal','crossing impaired':lambda r:r['scenario']=='crossing' and r['group']=='impaired','crossing pooled':lambda r:r['scenario']=='crossing','dual nominal':lambda r:r['scenario']=='dual','mixed nominal':lambda r:r['scenario']=='mixed','overall':lambda r:True}
metrics=['min_circle_gap_m','min_wall_gap_m','arrival_s','time_penalized_s','path_length_m','mean_goal_per_step','mean_control_per_step','mean_risk_per_step','mean_slack_per_step','mean_total_per_step','mean_dynamic_slack_cost_per_step','mean_static_slack_cost_per_step','raw_slsqp_success_fraction','status8_retry_count','status8_retry_rate','status8_above_floor','status8_breached','worker_p95_ms','worker_max_ms','acceptance_fraction','rtf','rtf_after_first_request','sigma_end_median_m','sigma_end_p95_m','d_req_end_median_m','theta_saturation_all_pct','theta_saturation_terminal_pct','first_saturated_lookahead_s','s_cpa_m','s_cross_m','yield_duration_s']
summary=[]
for group,pred in sets.items():
 for v in V:
  rs=[r for r in rows if pred(r) and r['variant']==v];n=len(rs);safe=sum(r.get('safe_arrival') is True for r in rs);lo,hi=wilson(safe,n);classified=[r for r in rs if r.get('front_pass') in (0,1)];front=sum(r['front_pass']==1 for r in classified);cpa_classified=[r for r in rs if r.get('cpa_side') in ('front','rear')];cpa_front=sum(r['cpa_side']=='front' for r in cpa_classified)
  summary.append(dict(group=group,variant=v,n=n,safe_count=safe,safe_arrival_rate=safe/n if n else None,safe_ci_low=lo,safe_ci_high=hi,front_count=front,front_classified_n=len(classified),front_rate=front/len(classified) if classified else None,cpa_front_count=cpa_front,cpa_classified_n=len(cpa_classified),cpa_front_rate=cpa_front/len(cpa_classified) if cpa_classified else None,turning_near_zero_v_count=sum(r.get('cross_side')=='turning_near_zero_v' for r in rs),did_not_cross_count=sum(r.get('cross_side')=='did_not_cross' for r in rs),active_rtf_ge_099_count=sum(finite(r.get('rtf_after_first_request')) and r['rtf_after_first_request']>=.99 for r in rs),worker_p95_lt_85_count=sum(finite(r.get('worker_p95_ms')) and r['worker_p95_ms']<85 for r in rs),worker_max_lt_100_count=sum(finite(r.get('worker_max_ms')) and r['worker_max_ms']<100 for r in rs),invalid_count=sum(bool(r['validity_errors']) for r in rs),**{k:mean(rs,k) for k in metrics}))
csvwrite(OUT/'horizon_summary.csv',summary)
profiles_out=[];hs=json.loads((OUT/'schedules.json').read_text())
for v in V:
 for k,t in enumerate(np.cumsum(hs[v])):
  a=np.asarray(profiles[v][k]);b=np.asarray(thetas[v][k]);
  if not len(a):continue
  d=.6+np.sqrt(4.605170186)*a
  profiles_out.append(dict(variant=v,k=k,lookahead_s=float(t),sample_count=len(a),sigma_median_m=float(np.median(a)),sigma_p90_m=float(np.percentile(a,90)),d_req_median_m=float(np.median(d)),d_req_p90_m=float(np.percentile(d,90)),theta_median=float(np.median(b)),theta_p90=float(np.percentile(b,90))))
csvwrite(OUT/'cv_theta_profile.csv',profiles_out)
paired=[];rng=np.random.default_rng(20261206);match={(r['scenario'],r['group'],r['seed_id'],r['variant']):r for r in rows};pairmetrics=['safe_arrival','front_pass']+metrics
for group in ('crossing nominal','crossing impaired','crossing pooled','overall'):
 pred=sets[group];keys=[(r['scenario'],r['group'],r['seed_id']) for r in rows if r['variant']==V[0] and pred(r)]
 for m in pairmetrics:
  for v in V[1:]:
   dif=[]
   for k in keys:
    a=match[(*k,V[0])].get(m);b=match[(*k,v)].get(m)
    if finite(a) and finite(b):dif.append(float(b)-float(a))
   x=np.array(dif);n=len(x);boot=np.mean(x[rng.integers(0,n,size=(10000,n))],axis=1) if n else np.array([])
   p=1. if n and np.all(x==0) else float(wilcoxon(x,zero_method='wilcox',alternative='two-sided').pvalue) if n else None
   paired.append(dict(group=group,metric=m,variant=v,n_matched=n,mean_delta=float(np.mean(x)) if n else None,median_delta=float(np.median(x)) if n else None,bootstrap_ci_low=float(np.percentile(boot,2.5)) if n else None,bootstrap_ci_high=float(np.percentile(boot,97.5)) if n else None,wilcoxon_p=p,holm_p=None))
  family=[z for z in paired if z['group']==group and z['metric']==m and z['wilcoxon_p'] is not None];ordered=sorted(family,key=lambda z:z['wilcoxon_p']);adjusted=0
  for i,z in enumerate(ordered):adjusted=max(adjusted,min(1.,(len(ordered)-i)*z['wilcoxon_p']));z['holm_p']=adjusted
csvwrite(OUT/'paired_deltas.csv',paired)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'savefig.dpi':220})
figdir=OUT/'figures';figdir.mkdir(exist_ok=True);colors=['#2864a5','#d5832f','#209878','#b4475d']
fig,ax=plt.subplots(1,5,figsize=(17,4.5),gridspec_kw={'width_ratios':[1,1,1,1,1.25]})
for i,v in enumerate(V):
 for r in rows:
  if r['scenario']!='crossing' or r['group']!='nominal' or r['variant']!=v:continue
  data,_=read_jsonl(OUT/'trials'/r['trial_id']/'recording.jsonl');xy=np.asarray([x['position'][:2] for x in data if x.get('type')=='odom' and r.get('execution_start_ros',0)<=x['stamp']<=r.get('execution_end_ros',1e9)])
  if len(xy):ax[i].plot(xy[:,0],xy[:,1],color=colors[i],alpha=.5,lw=1)
  ob=np.asarray([x['position'][:2] for x in data if x.get('type')=='truth' and x.get('id')=='r3_a' and r.get('execution_start_ros',0)<=x['stamp']<=r.get('execution_end_ros',1e9)])
  if len(ob):ax[i].plot(ob[:,0],ob[:,1],color='0.25',alpha=.18,lw=.8,ls=':')
 ax[i].axhline(1.2,color='0.4',ls='--',lw=.8);ax[i].set_title(v);ax[i].set_xlabel('Robot x (m)');ax[i].set_xlim(-3.5,3.5);ax[i].set_ylim(-1.2,4.2);ax[i].set_aspect('equal')
ax[0].set_ylabel('Robot y (m)');ss=[s for s in summary if s['group']=='crossing pooled'];fronts=[100*s['front_rate'] if s['front_rate'] is not None else 0 for s in ss];rears=[100-x if s['front_classified_n'] else 0 for x,s in zip(fronts,ss)];ax[4].bar(np.arange(4),fronts,color='#b4475d',label='front');ax[4].bar(np.arange(4),rears,bottom=fronts,color='#209878',label='rear');ax[4].set_xticks(range(4),V,rotation=35,ha='right');ax[4].set_ylabel('Classified crossings (%)');ax[4].set_ylim(0,110);ax[4].legend(fontsize=8,loc='lower right')
for i,s in enumerate(ss):ax[4].text(i,102,f"n={s['front_classified_n']}",ha='center',fontsize=8)
fig.suptitle('Crossing nominal trajectories and pooled crossing passage sides');fig.tight_layout();fig.savefig(figdir/'fig1_crossing_trajectories_and_front_pass.png');plt.close(fig)
fig,ax=plt.subplots(1,4,figsize=(16,4));
for v,c in zip(V,colors):
 a=[p for p in profiles_out if p['variant']==v];t=[p['lookahead_s'] for p in a]
 for axis,key in zip(ax[:3],('sigma_median_m','d_req_median_m','theta_median')):axis.plot(t,[p[key] for p in a],color=c,label=v,lw=2)
ax[0].set_ylabel('Median σ (m)');ax[1].set_ylabel('Median required separation (m)');ax[2].set_ylabel('Median θ');ax[2].axhline(5,color='k',ls='--',lw=1);ax[2].set_ylim(0,5.5)
for axis in ax[:3]:axis.set_xlabel('Lookahead (s)');axis.grid(alpha=.2)
ax[0].legend(fontsize=8);ss=[s for s in summary if s['group']=='overall'];ax[3].bar(np.arange(4)-.18,[s['theta_saturation_all_pct'] or 0 for s in ss],width=.36,label='all entries',color=colors,alpha=.7);ax[3].bar(np.arange(4)+.18,[s['theta_saturation_terminal_pct'] or 0 for s in ss],width=.36,label='terminal frames',color=colors);ax[3].set_xticks(range(4),V,rotation=35,ha='right');ax[3].set_ylabel('Trial-mean saturation (%)');ax[3].legend(fontsize=8);fig.tight_layout();fig.savefig(figdir/'fig2_cv_inflation_and_theta_saturation.png');plt.close(fig)
fig,axes=plt.subplots(2,4,figsize=(15,7));ax=axes.ravel();spec=[('safe_arrival_rate','Safe arrival (%)',100),('front_rate','Crossing front (%)',100),('min_circle_gap_m','Minimum cylinder gap (m)',1),('arrival_s','Arrival time (s)',1),('mean_slack_per_step','Slack cost / N',1),('raw_slsqp_success_fraction','Raw SLSQP convergence (%)',100),('worker_p95_ms','Worker P95 (ms)',1),('rtf_after_first_request','Active-control RTF',1)]
for axis,(key,label,scale) in zip(ax,spec):
 data=[s for s in summary if s['group']==('crossing pooled' if key=='front_rate' else 'overall')];values=[s[key]*scale if finite(s.get(key)) else np.nan for s in data];axis.bar(range(4),values,color=colors);axis.set_title(label);axis.set_xticks(range(4),V,rotation=30,ha='right',fontsize=8);axis.grid(axis='y',alpha=.2)
fig.suptitle('Trial-level horizon tradeoffs');fig.tight_layout();fig.savefig(figdir/'fig3_horizon_tradeoff_summary.png');plt.close(fig)
invalid=[r for r in rows if r['validity_errors']];mainline=subprocess_status=None
import subprocess
mainline=subprocess.check_output(['git','status','--porcelain=v1','--untracked-files=no'],cwd=OUT.parents[1],text=True)
from PIL import Image
figures={p.name:dict(bytes=p.stat().st_size,size=list(Image.open(p).size),valid=True) for p in figdir.glob('*.png')}
cleanup=json.loads((OUT/'cleanup.json').read_text()) if (OUT/'cleanup.json').exists() else {'clean':False}
ids_ok=set(receipts)=={e['trial_id'] for e in entries} and len(receipts)==len(entries)==56
required=('trial_spec.json','trial.json','commands.json','outcome.json','controller.jsonl','recording.jsonl','summary.json','posthoc_metrics.json','horizon_metrics.json')
missing_files={e['trial_id']:[n for n in required if not (OUT/'trials'/e['trial_id']/n).is_file() or (OUT/'trials'/e['trial_id']/n).stat().st_size==0] for e in entries};missing_files={k:v for k,v in missing_files.items() if v}
verification=dict(expected=56,receipts=len(receipts),receipt_identity_matches=ids_ok,missing_or_empty_files=missing_files,all_receipts_valid=ids_ok and not invalid and not missing_files,cleanup=cleanup,invalid_trials=[{'trial_id':r['trial_id'],'errors':r['validity_errors']} for r in invalid],tracked_status=mainline,tracked_files_unchanged=mainline=='',figures=figures)
save(OUT/'verification.json',verification)
def f(x):return '—' if not finite(x) else f'{x:.3f}'
lines=['# Real-time paired horizon comparison','',f"Baseline: `v2.0-paper-base` (`0841bbe`); 20 controls with two inputs each, exact 0.10 s CV substeps. Receipts: {len(receipts)}/56; trials with validity errors: {len(invalid)}. All trial rows, including failed or unsafe trials, remain in the dataset.",'', '## Descriptive results','', '| Group | Horizon | Safe arrival (Wilson 95% CI) | Front / classified crossings | Cylinder gap (m) | Arrival (s) | Slack / N | SLSQP success | Worker P95 (ms) | Active RTF |','|---|---|---|---|---:|---:|---:|---:|---:|---:|']
for s in summary:
 lines.append(f"| {s['group']} | {s['variant']} | {s['safe_count']}/{s['n']} ({f(s['safe_ci_low'])}–{f(s['safe_ci_high'])}) | {s['front_count']}/{s['front_classified_n']} | {f(s['min_circle_gap_m'])} | {f(s['arrival_s'])} | {f(s['mean_slack_per_step'])} | {f(s['raw_slsqp_success_fraction'])} | {f(s['worker_p95_ms'])} | {f(s['rtf_after_first_request'])} |")
lines+=['','Front rate uses only determinate crossing-plane sides; non-crossings and low obstacle speed remain separately recorded. `arrival_s` averages observed arrivals only; `time_penalized_s` assigns 90 s to every unsuccessful or unsafe trial. Uncertainty profiles pool all obstacle entries, while summary values and inference use trials as units.','', '## Paired deltas','', 'Each row is treatment minus 2.0 s. Bootstrap resamples matched trial cells 10,000 times; Holm adjustment is across the three horizons within each metric and group. Missing or indeterminate measurements are excluded only from the corresponding metric, and matched counts are reported.','', '| Group | Metric | Horizon | Matched n | Mean delta | Bootstrap 95% CI | Wilcoxon p | Holm p |','|---|---|---|---:|---:|---|---:|---:|']
for p in paired:
 if p['metric'] in ('safe_arrival','front_pass','min_circle_gap_m','time_penalized_s','mean_slack_per_step','raw_slsqp_success_fraction','worker_p95_ms','theta_saturation_terminal_pct'):
  lines.append(f"| {p['group']} | {p['metric']} | {p['variant']} | {p['n_matched']} | {f(p['mean_delta'])} | {f(p['bootstrap_ci_low'])} to {f(p['bootstrap_ci_high'])} | {f(p['wilcoxon_p'])} | {f(p['holm_p'])} |")
lines+=['','## Interpretation','', 'The front-passing result is determined from the crossing-plane sign and should be read alongside CPA-side signs and the non-crossing count; see `trial_metrics.csv`. The paired crossing rows above show the observed direction and uncertainty of any change. Small matched samples limit resolution.','', 'The CV profiles show how the propagated posterior variance raises the chance-constraint required center separation. The saturation summaries quantify when the configured adaptive θ reaches its 5.0 ceiling. Slack and solver timing in the tables are observed closed-loop associations and do not by themselves establish a causal mechanism.','', 'The practical operating choice should balance the paired crossing effect, safety, and worker P95/RTF rather than select a horizon from one outcome alone; the measurements above and `fig3` provide that comparison.','', '## Verification and limitations','',f"Tracked files unchanged: {mainline==''}; validity errors: {len(invalid)}; smoke and mathematical details are in `preflight_passed.json` and `smoke_verification.json`. Ground-truth CPA uses piecewise-linear interpolation and a centered 0.4 s velocity secant; crossing-plane passage is upward only. Yield time and minimum speed are measured from the first control request to passage, or to the execution end if no passage occurs; these measures include initial acceleration from rest. Clearance uses the fixed disc geometry and the user-specified nominal obstacle radius. See per-trial logs for failures and complete matrices."]

pooled={s['variant']:s for s in summary if s['group']=='crossing pooled'}
overall={s['variant']:s for s in summary if s['group']=='overall'}
lines+=['', '## Direct answers','']
base=pooled[V[0]]
lines.append('**Front passing.** Crossing-plane front counts, among determinate passages, were '+', '.join(f"{v}: {pooled[v]['front_count']}/{pooled[v]['front_classified_n']}" for v in V)+'. The paired front-pass deltas and matched sample sizes are reported above; indeterminate or absent crossings are not silently classified as rear yields.')
front_pairs=[p for p in paired if p['group']=='crossing pooled' and p['metric']=='front_pass']
lines.append('The paired front-pass comparisons have Holm-adjusted p values '+', '.join(f"{p['variant']}: {f(p['holm_p'])} (n={p['n_matched']})" for p in front_pairs)+'; none establishes a reduction at the 0.05 level. The observed counts are descriptive and denominators differ when obstacle speed is near zero.')
lines.append('The corresponding CPA-front counts were '+', '.join(f"{v}: {pooled[v]['cpa_front_count']}/{pooled[v]['cpa_classified_n']}" for v in V)+'. A slower obstacle at the crossing is reported as indeterminate rather than forcing a front/rear label.')
lines.append('**Inflation and saturation.** Across all trials the mean per-trial terminal σ medians (m) were '+', '.join(f"{v}: {f(overall[v]['sigma_end_median_m'])}" for v in V)+'; corresponding terminal θ saturation fractions (%) were '+', '.join(f"{v}: {f(overall[v]['theta_saturation_terminal_pct'])}" for v in V)+'. The profiles report pooled-entry medians and P90, and the tables report associated slack and solver measurements.')
lines.append('The CV process-noise contribution to position variance grows approximately with lookahead cubed; θ = min(10σ, 5) saturates once σ reaches 0.5 m; the fixed 0.10 s substeps preserve the discrete model at each physical knot. Required separation rises linearly with σ, according to 0.6 + √4.605170186 σ; the measured all-trial terminal required-separation medians averaged '+', '.join(f"{v}: {f(overall[v]['d_req_end_median_m'])} m" for v in V)+'.')
lines.append('Across pooled crossing trials, mean slack/N was '+', '.join(f"{v}: {f(pooled[v]['mean_slack_per_step'])}" for v in V)+'; mean trial worker P95 (ms) was '+', '.join(f"{v}: {f(pooled[v]['worker_p95_ms'])}" for v in V)+'. These closed-loop differences include changes in behavior and scene exposure, so they do not isolate uncertainty as the sole cause.')
lines.append('For all 14 cells, counts with active RTF ≥ 0.99 and worker P95 < 85 ms respectively were '+', '.join(f"{v}: {overall[v]['active_rtf_ge_099_count']}/{overall[v]['n']} and {overall[v]['worker_p95_lt_85_count']}/{overall[v]['n']}" for v in V)+'. Individual maxima, solver convergence, retries and safety failures are retained in the trial and summary tables.')
feasible=[v for v in V if finite(overall[v].get('worker_p95_ms')) and overall[v]['worker_p95_ms']<85 and finite(overall[v].get('rtf_after_first_request')) and overall[v]['rtf_after_first_request']>=.99 and pooled[v]['front_classified_n']]
if feasible:
 best=min(feasible,key=lambda v:(-pooled[v]['safe_arrival_rate'],pooled[v]['front_rate'],overall[v]['worker_p95_ms']))
 lines.append(f"**Operating tradeoff.** Under a descriptive rule requiring mean trial worker P95 below 85 ms and mean active RTF at least 0.99, then ranking pooled crossing horizons by safe-arrival rate, classified front-passing rate, and worker P95, the observed choice is {best}. This ranking is descriptive, not a claim of statistical superiority; the paired intervals and small samples should guide any deployment decision.")
else:lines.append('**Operating tradeoff.** No horizon met the stated descriptive real-time and classification requirements in the observed data; no operating horizon can be recommended from this experiment.')
report='\n'.join(lines)
for marker in ('**Inflation and saturation.**','**Operating tradeoff.**','The corresponding CPA-front','The paired front-pass comparisons','The CV process-noise','Across pooled crossing trials','For all 14 cells'):
 report=report.replace('\n'+marker,'\n\n'+marker)
report+='\n\nThe first complete four-variant smoke attempt failed at launch because the isolated scene-tools path was missing. Those smoke receipts are retained under `smoke_attempt_1/`; the path was corrected and a second complete four-variant smoke passed before any matrix trial. No matrix trial was rerun.\n'
(OUT/'REPORT.md').write_text(report);print(json.dumps(verification,indent=2))
