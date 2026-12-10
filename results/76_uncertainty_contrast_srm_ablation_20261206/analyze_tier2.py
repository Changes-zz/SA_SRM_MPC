import json,csv,math,re
from pathlib import Path
import numpy as np
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from horizon_metrics import compute
OUT=Path(__file__).resolve().parent
entries=json.loads((OUT/'tier2_manifest.json').read_text())['entries'];variants=['adaptive','theta0','theta5','no_srm']
receipts={r['trial_id']:r for r in map(json.loads,(OUT/'trial_execution.jsonl').read_text().splitlines())}
def write(path,data):
 if not data:return
 fields=list(dict.fromkeys(k for x in data for k in x))
 with path.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(data)
rows=[]
def transitions(dest,trace):
 log=(dest/'simulation.log').read_text()
 events=re.findall(r'EXP76_BLACKOUT active=(\d) scan_stamp=([\d.]+) first_scan_stamp=([\d.]+)',log)
 if not events:return {'pulse1_transition':None,'pulse2_transition':None,'pulse_diagnostic':'missing mask timing'}
 base=float(events[0][2]);record=[json.loads(x) for x in (dest/'recording.jsonl').read_text().splitlines()]
 scenes=[x for x in record if x.get('type')=='scene' and x.get('valid')]
 truths=[x for x in record if x.get('type')=='truth' and x.get('id')=='r3_a']
 requests={x['plan_id']:x for x in trace if x.get('event')=='request' and 'plan_id' in x}
 results=[x for x in trace if x.get('event')=='result' and x.get('theta') and x['plan_id'] in requests]
 out={}
 for n,start in enumerate((9.5,10.5),1):
  a,b=base+start,base+start+.55
  pre=[(x['stamp'],o) for x in scenes if a-.6<=x['stamp']<a for o in x.get('obstacles',[]) if o.get('status')=='active']
  matches=[]
  for t,o in pre:
   if truths:
    truth=min(truths,key=lambda z:abs(z['stamp']-t))
    if abs(truth['stamp']-t)<.25 and np.linalg.norm(np.asarray(o['mean'][:2])-np.asarray(truth['position'][:2]))<.4:matches.append(o['id'])
  tid=max(set(matches),key=matches.count) if matches else None
  def sigma(o):return float(np.sqrt(np.linalg.eigvalsh(np.asarray(o['covariance'])[:2,:2])[-1]))
  before=[sigma(o) for t,o in pre if o['id']==tid]
  coast=[sigma(o) for x in scenes if a<=x['stamp']<b+.1 for o in x.get('obstacles',[]) if o['id']==tid and o.get('status')=='coasting']
  after=[sigma(o) for x in scenes if b<=x['stamp']<b+1 for o in x.get('obstacles',[]) if o['id']==tid and o.get('status')=='active']
  theta_pre=[];theta_coast=[];theta_after=[]
  for x in results:
   for i,o in enumerate(requests[x['plan_id']].get('obstacles',[])):
    if o['id']!=tid or i>=len(x['theta']):continue
    t=x['ros'];value=x['theta'][i][-1]
    if a-.6<=t<a and o['status']=='active':theta_pre.append(value)
    if a<=t<b+.15 and o['status']=='coasting':theta_coast.append(value)
    if b<=t<b+1 and o['status']=='active':theta_after.append(value)
  # Fixed-theta variants cannot show a theta spike by construction.
  adaptive=dest.name.endswith(('_adaptive','_no_srm'))
  cov_ok=bool(before and coast and after and max(coast)>np.median(before) and min(after)<max(coast))
  theta_ok=bool(theta_pre and theta_coast and theta_after and max(theta_coast)>np.median(theta_pre) and min(theta_after)<max(theta_coast)) if adaptive else None
  out.update({f'pulse{n}_target_track':tid,f'pulse{n}_transition':cov_ok,f'pulse{n}_theta_transition':theta_ok,f'pulse{n}_sigma_before':float(np.median(before)) if before else None,f'pulse{n}_sigma_coast_max':max(coast) if coast else None,f'pulse{n}_sigma_after_min':min(after) if after else None})
 return out
for e in entries:
 d=OUT/'trials'/e['trial_id'];r=receipts.get(e['trial_id'],{});errors=[]
 try:
  m=json.loads((d/'posthoc_metrics.json').read_text());hm=compute(d);tr=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()]
  errors+=m['validity']['errors']+hm['parse_errors'];front=hm.get('front_pass',{})
  if front.get('error'):errors.append(front['error'])
  if r.get('evaluation_exit')!=0 or r.get('posthoc_exit')!=0:errors.append('evaluator failure')
  if r.get('outcome') not in ('goal_reached','timed_out'):errors.append('incomplete outcome')
  for k in ('trajectory_complete','truth_complete','risk_complete','wall_geometry_available'):
   if not m['validity'].get(k):errors.append(k+' false')
  frames=[x for x in tr if x.get('event')=='result'];times=[x['solver_elapsed']*1000 for x in frames if isinstance(x.get('solver_elapsed'),(int,float))]
  if not hm.get('telemetry_frames'):errors.append('missing uncertainty telemetry')
  if any(x.get('decision_variables')!=40 for x in frames):errors.append('wrong decision variable count')
  ticks=[x for x in tr if x.get('event')=='watchdog_tick' and x.get('ros',0)>=m.get('first_request_ros',1e9)]
  rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
  row={k:v for k,v in m.items() if isinstance(v,(float,int,str,bool)) or v is None}
  row.update({k:v for k,v in hm.items() if k not in ('front_pass','profile','parse_errors')});row.update(front)
  row.update(solver_p95_ms=float(np.percentile(times,95)) if times else None,rtf_active=rtf)
  row.update(transitions(d,tr))
 except Exception as ex:
  row={};errors.append('missing or invalid input: '+repr(ex))
 row.update(trial_id=e['trial_id'],scenario='crossing',seed_id=e['seed_id'],variant=e['variant'],validity_errors='; '.join(errors));rows.append(row)
write(OUT/'tier2_trial_metrics.csv',rows)
metrics=['safe_arrival','min_circle_gap_m','time_penalized_s','posthoc_risk_integral','worker_p95_ms','arrival_s','path_length_m','posthoc_risk_peak','raw_slsqp_success_fraction','mean_slack_per_step','rtf_active','sigma_end_median_m','theta_saturation_terminal_pct']
def finite(x):return isinstance(x,(int,float,bool)) and math.isfinite(x)
summary=[];paired=[]
for v in variants:
 group=[x for x in rows if x['variant']==v];z={'variant':v,'n':len(group),'invalid_count':sum(bool(x['validity_errors']) for x in group)}
 for m in metrics:
  vals=[float(x[m]) for x in group if finite(x.get(m))];z[m+'_mean']=float(np.mean(vals)) if vals else None
 summary.append(z)
base={x['seed_id']:x for x in rows if x['variant']=='adaptive'}
for m in metrics:
 family=[]
 for v in variants[1:]:
  cmp={x['seed_id']:x for x in rows if x['variant']==v};ids=[i for i in sorted(base.keys()&cmp.keys()) if finite(base[i].get(m)) and finite(cmp[i].get(m))];delta=np.array([float(cmp[i][m])-float(base[i][m]) for i in ids]);n=len(delta)
  boot=np.random.default_rng(761).choice(delta,(10000,n),replace=True).mean(axis=1) if n else []
  p=1. if n and np.all(delta==0) else float(wilcoxon(delta).pvalue) if n else None
  family.append(dict(metric=m,comparison=v+' - adaptive',n=n,mean_delta=float(delta.mean()) if n else None,ci_low=float(np.quantile(boot,.025)) if n else None,ci_high=float(np.quantile(boot,.975)) if n else None,p_wilcoxon=p,p_holm=None))
 adj=0.;ordered=sorted([x for x in family if x['p_wilcoxon'] is not None],key=lambda x:x['p_wilcoxon'])
 for i,x in enumerate(ordered):adj=max(adj,min(1.,(len(ordered)-i)*x['p_wilcoxon']));x['p_holm']=adj
 paired.extend(family)
write(OUT/'tier2_summary.csv',summary);write(OUT/'tier2_paired_deltas.csv',paired)
fig,axes=plt.subplots(2,3,figsize=(14,8),constrained_layout=True);ax=axes.ravel()
smoke=OUT/'smoke_trials/crossing_seed00_impaired_adaptive/controller.jsonl'
if smoke.exists():
 tr=[json.loads(x) for x in smoke.read_text().splitlines()];z=[x for x in tr if x.get('event')=='result' and x.get('theta')]
 if z:
  rec=[json.loads(x) for x in (smoke.parent/'recording.jsonl').read_text().splitlines()];points=[(x['stamp'],float(np.sqrt(np.linalg.eigvalsh(np.asarray(o['covariance'])[:2,:2])[-1]))) for x in rec if x.get('type')=='scene' and x.get('valid') for o in x.get('obstacles',[]) if o.get('id')=='lidar_1'];ax[0].plot([x[0] for x in points],[x[1] for x in points],label='tracker position σ');axis=ax[0].twinx();axis.plot([x['ros'] for x in z],[x['theta'][0][-1] for x in z],color='C1',label='terminal θ');axis.set_ylabel('θ');ax[0].set_xlabel('ROS time (s)');ax[0].set_ylabel('tracker position σ (m)');ax[0].set_title('Smoke seed 0 (tracker id lidar_1)')
  events=re.findall(r'EXP76_BLACKOUT active=(\d) scan_stamp=([\d.]+) first_scan_stamp=([\d.]+)',(smoke.parent/'simulation.log').read_text())
  if len(events)==4:
   for i in (0,2):ax[0].axvspan(float(events[i][1]),float(events[i+1][1]),color='grey',alpha=.2)
for a,m in zip(ax[1:],metrics[:5]):
 data=[[float(x[m]) for x in rows if x['variant']==v and finite(x.get(m))] for v in variants]
 if all(data):a.boxplot(data,labels=['A','θ0','θ5','off'])
 a.set_title(m)
fig.suptitle(f'Gazebo blackout verification — {len(receipts)}/24 receipts');(OUT/'figures').mkdir(exist_ok=True);fig.savefig(OUT/'figures/fig3_tier2_gazebo_blackout_ablation.png',dpi=200);plt.close(fig)
print('tier2 rows',len(rows),'invalid',sum(bool(x['validity_errors']) for x in rows))
