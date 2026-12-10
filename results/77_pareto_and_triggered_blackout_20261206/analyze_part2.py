import csv,json,math,re
from pathlib import Path
import numpy as np
from scipy.stats import wilcoxon
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
OUT=Path(__file__).resolve().parent
entries=json.loads((OUT/'tier2_manifest.json').read_text())['entries'];duration=json.loads((OUT/'tier2_manifest.json').read_text())['blackout']['blackout_duration_s'];variants=['adaptive','theta0','theta5','no_srm']
receipts={r['trial_id']:r for r in map(json.loads,(OUT/'trial_execution.jsonl').read_text().splitlines())}
def write(p,rows):
 fields=list(dict.fromkeys(k for row in rows for k in row))
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def finite(v):return isinstance(v,(int,float,bool)) and math.isfinite(v)
def audit(d,tr):
 events=re.findall(r'EXP77_BLACKOUT active=(\d) scan_stamp=([\d.]+)',(d/'simulation.log').read_text());trigger=re.findall(r'EXP77_TRIGGER scan_stamp=([\d.]+) first_scan_stamp=([\d.]+) range_min=([\d.]+) points=(\d+)',(d/'simulation.log').read_text());out={'triggered':len(trigger)==1,'blackout_clean':len(trigger)==1 and [e[0] for e in events]==['1','0'] and duration-1e-6<=float(events[1][1])-float(trigger[0][0])<=duration+.15,'same_track_sigma_recovery':False,'same_track_coast_recapture':False,'same_track_theta_recovery':None,'target_track':None}
 if not trigger:return out,{}
 a=float(trigger[0][0]);out.update(trigger_ros=a,trigger_range_m=float(trigger[0][2]),trigger_points=int(trigger[0][3]),mask_end_ros=float(events[1][1]) if len(events)>1 else None)
 rec=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()];truths=[x for x in rec if x.get('type')=='truth' and x.get('id')=='r3_a'];targets=[]
 for x in rec:
  if x.get('type')!='scene' or not x.get('valid') or not a-.8<=x['stamp']<a+duration+.15 or not truths:continue
  truth=min(truths,key=lambda t:abs(t['stamp']-x['stamp']))
  if abs(truth['stamp']-x['stamp'])>.25:continue
  for o in x.get('obstacles',[]):
   if np.linalg.norm(np.asarray(o['mean'][:2])-np.asarray(truth['position'][:2]))<.4:targets.append(o['id'])
 tid=max(set(targets),key=targets.count) if targets else None;out['target_track']=tid
 coast_seen=any(x.get('type')=='scene' and x.get('valid') and a<=x['stamp']<a+duration+.15 and any(o.get('id')==tid and o.get('status')=='coasting' for o in x.get('obstacles',[])) for x in rec)
 active_seen=any(x.get('type')=='scene' and x.get('valid') and a+duration<=x['stamp']<a+1.5 and any(o.get('id')==tid and o.get('status')=='active' for o in x.get('obstacles',[])) for x in rec)
 out['same_track_coast_recapture']=bool(tid and coast_seen and active_seen)
 req={x['plan_id']:x for x in tr if x.get('event')=='request' and 'plan_id' in x};series={}
 for x in tr:
  if x.get('event')!='result' or not x.get('sigma') or not x.get('theta') or x.get('plan_id') not in req:continue
  for i,o in enumerate(req[x['plan_id']].get('obstacles',[])):
   if o.get('id')!=tid or i>=len(x['sigma']) or i>=len(x['theta']):continue
   t=x['ros'];status=o.get('status');phase='pre' if a-.8<=t<a and status=='active' else 'coast' if a<=t<a+duration+.15 and status=='coasting' else 'after' if a+duration<=t<a+1.5 and status=='active' else None
   if phase:series.setdefault(phase,[]).append((t,x['sigma'][i][-1],x['theta'][i][-1]))
 for j,metric in [(1,'sigma'),(2,'theta')]:
  if len(series.get('coast',[]))>=2 and series.get('after'):
   baseline=float(series['coast'][0][j]);peak=max(x[j] for x in series['coast']);after=min(x[j] for x in series['after']);out.update({metric+'_coast_first':baseline,metric+'_coast_max':peak,metric+'_after_min':after});out['same_track_'+metric+'_recovery']=bool(peak>baseline and after<peak)
 return out,series
rows=[];series_by_id={}
for e in entries:
 d=OUT/'trials'/e['trial_id'];r=receipts.get(e['trial_id'],{});errors=[];row={}
 try:
  m=json.loads((d/'posthoc_metrics.json').read_text());tr=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];errors+=m['validity']['errors']
  for key in ('trajectory_complete','truth_complete','risk_complete','wall_geometry_available'):
   if not m['validity'].get(key):errors.append(key+' false')
  if r.get('evaluation_exit')!=0 or r.get('posthoc_exit')!=0:errors.append('evaluator failure')
  if r.get('outcome') not in ('goal_reached','timed_out'):errors.append('incomplete outcome')
  frames=[x for x in tr if x.get('event')=='result']
  if not frames or any(x.get('decision_variables')!=40 for x in frames):errors.append('missing results or wrong decision variable count')
  ticks=[x for x in tr if x.get('event')=='watchdog_tick' and x.get('ros',0)>=m.get('first_request_ros',1e9)];rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
  row={k:v for k,v in m.items() if isinstance(v,(float,int,str,bool)) or v is None};row['rtf_active']=rtf
  transition,series=audit(d,tr);row.update(transition);series_by_id[e['trial_id']]=series
 except Exception as ex:errors.append('missing or invalid input: '+repr(ex))
 row.update(trial_id=e['trial_id'],scenario='crossing',seed_id=e['seed_id'],variant=e['variant'],validity_errors='; '.join(errors));rows.append(row)
write(OUT/'part2_trial_metrics.csv',rows)
metrics=['safe_arrival','min_circle_gap_m','time_penalized_s','posthoc_risk_integral','worker_p95_ms','arrival_s','path_length_m','posthoc_risk_peak','posthoc_risk_mean','rtf_active']
summary=[];paired=[]
for v in variants:
 group=[x for x in rows if x['variant']==v];z={'variant':v,'n':len(group),'invalid_count':sum(bool(x['validity_errors']) for x in group),'triggers':sum(bool(x.get('triggered')) for x in group),'sigma_transitions':sum(bool(x.get('same_track_sigma_recovery')) for x in group),'theta_transitions':sum(x.get('same_track_theta_recovery') is True for x in group)}
 for m in metrics:
  vals=[float(x[m]) for x in group if finite(x.get(m))];z[m+'_mean']=float(np.mean(vals)) if vals else None
 summary.append(z)
base={x['seed_id']:x for x in rows if x['variant']=='adaptive'}
for m in metrics:
 family=[]
 for v in variants[1:]:
  cmp={x['seed_id']:x for x in rows if x['variant']==v};ids=[i for i in sorted(base.keys()&cmp.keys()) if finite(base[i].get(m)) and finite(cmp[i].get(m))];delta=np.array([float(cmp[i][m])-float(base[i][m]) for i in ids]);n=len(delta);boot=np.random.default_rng(761).choice(delta,(10000,n),replace=True).mean(axis=1) if n else []
  p=1. if n and np.all(delta==0) else float(wilcoxon(delta).pvalue) if n else None
  family.append(dict(metric=m,comparison=v+' - adaptive',n=n,mean_delta=float(delta.mean()) if n else None,ci_low=float(np.quantile(boot,.025)) if n else None,ci_high=float(np.quantile(boot,.975)) if n else None,p_wilcoxon=p,p_holm=None))
 adj=0.;ordered=sorted([x for x in family if x['p_wilcoxon'] is not None],key=lambda x:x['p_wilcoxon'])
 for i,x in enumerate(ordered):adj=max(adj,min(1.,(len(ordered)-i)*x['p_wilcoxon']));x['p_holm']=adj
 paired.extend(family)
write(OUT/'part2_summary.csv',summary);write(OUT/'part2_paired_deltas.csv',paired)
fig,axes=plt.subplots(2,4,figsize=(17,8),constrained_layout=True);ax=axes.ravel();colors=plt.cm.viridis(np.linspace(.05,.95,6))
for color,seed in zip(colors,range(6)):
 key=f'crossing_seed{seed:02d}_impaired_adaptive';z=series_by_id.get(key,{});row=next((x for x in rows if x['trial_id']==key),{});a=row.get('trigger_ros')
 if a is None:continue
 points=sorted((point for values in z.values() for point in values),key=lambda x:x[0])
 for j in range(2):ax[j].plot([x[0]-a for x in points],[x[j+1] for x in points],marker='.',color=color,label=f'seed {seed}')
for j in range(2):ax[j].axvspan(0,duration,color='grey',alpha=.2);ax[j].set_xlabel('Time from trigger (s)');ax[j].grid(alpha=.2)
ax[0].set_title('Target terminal σ (m)');ax[1].set_title('Target terminal θ');ax[0].legend(fontsize=8)
for a,m,title in zip(ax[2:7],['safe_arrival','min_circle_gap_m','posthoc_risk_integral','arrival_s','worker_p95_ms'],['Safe arrival','Minimum gap (m)','Integrated risk','Arrival time (s)','Worker P95 (ms)']):
 data=[[float(x[m]) for x in rows if x['variant']==v and finite(x.get(m))] for v in variants]
 if all(data):a.boxplot(data,labels=['A','θ0','θ5','off'])
 a.set_title(title);a.grid(axis='y',alpha=.2)
ax[7].axis('off');ax[7].text(0,.8,f"Valid receipts: {sum(not x['validity_errors'] for x in rows)}/24\nSame-ID coast/recapture: {sum(bool(x.get('same_track_coast_recapture')) for x in rows)}/24\nDirect σ rise/recovery: {sum(bool(x.get('same_track_sigma_recovery')) for x in rows)}/24\nAdaptive θ recovery: {sum(x.get('same_track_theta_recovery') is True for x in rows if x['variant']=='adaptive')}/6\nMask: {duration:.2f} s",va='top')
fig.suptitle('Proximity-triggered Gazebo blackout: direct controller telemetry');fig.savefig(OUT/'figures/fig2_triggered_gazebo_blackout_ablation.png',dpi=220);print('rows',len(rows),'invalid',sum(bool(x['validity_errors']) for x in rows))
