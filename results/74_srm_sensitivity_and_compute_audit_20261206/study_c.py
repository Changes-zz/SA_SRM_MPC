#!/usr/bin/env python3
"""Offline analysis of the saved Exp 73 telemetry; no simulated execution."""
import sys, os
sys.dont_write_bytecode=True
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
from pathlib import Path
import csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent; SRC=ROOT/'results/73_horizon_comparison_v2_20261206'
sys.path.insert(0,str(ROOT))
from risk.spectral_risk import spectral_weights
from risk.adaptive_theta import adaptive_theta
V=['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu']
profiles=list(csv.DictReader((SRC/'cv_theta_profile.csv').open()))
schedules=json.loads((SRC/'schedules.json').read_text())
sig={v:[] for v in V}; frame_terminal={v:[] for v in V}
for path in sorted((SRC/'trials').glob('*/controller.jsonl')):
 v=next((v for v in V if path.parent.name.endswith('_'+v)),None)
 if v is None: continue
 for line in path.open():
  x=json.loads(line)
  if x.get('event')!='result':continue
  a=np.asarray(x.get('sigma',[]),float); b=np.asarray(x.get('theta',[]),float)
  if a.ndim==2 and a.shape[1:]==(20,) and a.shape==b.shape and len(a) and np.isfinite(a).all() and np.isfinite(b).all():
   sig[v].extend(a.tolist());frame_terminal[v].append(a[:,-1].tolist())

def write(name,rows):
 with (OUT/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
rows=[]
for v in V:
 a=np.asarray(sig[v]);assert a.ndim==2 and a.shape[1]==20
 for p in [p for p in profiles if p['variant']==v]:
  k=int(p['k']); theta=float(p['theta_median']); t=float(p['lookahead_s']); sat=np.asarray(adaptive_theta(a[:,k]))==5
  rows.append(dict(variant=v,k=k,lookahead_s=t,sample_count=len(a),sigma_median_m=float(np.median(a[:,k])),theta_median=theta,top_quartile_weight_mass=float(spectral_weights(theta,64)[48:].sum()),saturation_pct=float(100*np.mean(sat))))
write('study_c_horizon_collapse.csv',rows)
collapse_summary=[]
for v in V:
 a=np.asarray(sig[v]); ts=np.cumsum(schedules[v]); sat=a>=.5; med=np.median(a,axis=0)>=.5; first=np.flatnonzero(med); dt=np.asarray(schedules[v]); collapse_summary.append(dict(variant=v,median_profile_first_saturation_s=float(ts[first[0]]) if len(first) else None,median_profile_saturated_knot_fraction=float(med.mean()),median_profile_saturated_duration_fraction=float(np.sum(dt*med)/sum(dt)),pooled_entry_saturated_knot_fraction=float(sat.mean()),pooled_entry_saturated_duration_fraction=float(np.mean(np.sum(sat*dt,axis=1)/sum(dt))),note='duration counts full intervals ending at saturated knots; median profile and pooled entries are distinct'))
(OUT/'study_c_collapse_summary.json').write_text(json.dumps(collapse_summary,indent=2)+'\n')
sweep=[]
for v in V:
 a=np.asarray(sig[v]);ends=frame_terminal[v]
 for ref in [.25,.35,.50,.75,1.]:
  theta=adaptive_theta(a,sigma_ref=ref)
  term=[np.any(np.asarray(x)>=ref) for x in ends]
  sweep.append(dict(variant=v,sigma_ref=ref,theta_saturation_all_pct=100*np.mean(theta==5),theta_saturation_terminal_pct=100*np.mean(term),theta_dynamic_range_p90_p10=np.percentile(theta,90)-np.percentile(theta,10),obstacle_samples=a.shape[0],result_frames=len(ends)))
write('study_b_sigma_ref_sweep.csv',sweep)
metrics={r['trial_id']:r for r in csv.DictReader((SRC/'trial_metrics.csv').open())}
ids=['crossing_seed00_impaired_T3.0_nu','crossing_seed00_impaired_T3.2_nu','crossing_seed01_impaired_T4.0_nu','crossing_seed00_impaired_T2.0_u010','crossing_seed01_impaired_T2.0_u010']
forensics=[]
for ident in ids:
 m=metrics[ident]; cpa=float(m['t_cpa_ros']); first=float(m['first_request_ros']); frames=[]
 for line in (SRC/'trials'/ident/'controller.jsonl').open():
  x=json.loads(line)
  if x.get('event')=='result':frames.append(x)
 onset_slack=next((float(x['ros']) for x in frames if x.get('costs',{}).get('slack',0)>1e-6),None)
 onset_status8=next((float(x['ros']) for x in frames if x.get('status')==8 or 'status8_scaled_retry' in x.get('message','')),None)
 od=[];truth=[]
 for line in (SRC/'trials'/ident/'recording.jsonl').open():
  x=json.loads(line)
  if x.get('type')=='odom' and isinstance(x.get('stamp'),(int,float)) and len(x.get('velocity',[]))>=2: od.append(x)
  if x.get('type')=='truth' and x.get('id')=='r3_a' and x.get('frame')=='world' and x.get('stamp_basis')!='clock_at_model_states_receipt': truth.append(x)
 near=min(od,key=lambda x:abs(x['stamp']-cpa)) if od else None
 speed=float(np.linalg.norm(near['velocity'][:2])) if near else None
 impact=None; pre_speed=None
 if od and len(truth)>1:
  truth.sort(key=lambda x:x['stamp']);tt=np.array([x['stamp'] for x in truth]);pos=np.array([x['position'][:2] for x in truth]);
  for x in od:
   t=x['stamp'];j=np.searchsorted(tt,t)
   if j==0 or j>=len(tt) or tt[j]-tt[j-1]>.25:continue
   xy=pos[j-1]+(pos[j]-pos[j-1])*(t-tt[j-1])/(tt[j]-tt[j-1])
   if np.linalg.norm(np.asarray(x['position'][:2])-xy)<.5:
    impact=t;break
  if impact is not None:
   pre=min(od,key=lambda x:abs(x['stamp']-(impact-.1)));pre_speed=float(np.linalg.norm(pre['velocity'][:2]))
 def onset(t):return None if t is None else {'ros_s':t,'since_first_request_s':t-first,'relative_to_cpa_s':t-cpa}
 forensics.append(dict(trial_id=ident,min_circle_gap_m=float(m['min_circle_gap_m']),cpa_ros_s=cpa,first_request_ros_s=first,first_slack_onset=onset(onset_slack),first_status8_or_retry_onset=onset(onset_status8),slack_per_step=float(m['mean_slack_per_step']),status8_final_count=sum(x.get('status')==8 for x in frames),status8_retry_count=int(m['status8_retry_count']),acceptance_pct=100*float(m['acceptance_fraction']),raw_success_pct=100*float(m['raw_slsqp_success_fraction']),speed_nearest_cpa_mps=speed,speed_nearest_cpa_stamp_ros_s=near['stamp'] if near else None,stopped_at_cpa_under_0_05_mps=(speed<.05 if speed is not None else None),first_observed_overlap_ros_s=impact,speed_0_1_s_before_overlap_mps=pre_speed,stopped_0_1_s_before_overlap_under_005=(pre_speed<.05 if pre_speed is not None else None),safe_arrival=m['safe_arrival'],outcome=m['outcome']))
(OUT/'study_c_exp73_forensics.json').write_text(json.dumps({'definition':'First result with slack cost >1e-6 or status 8/retry; stopped means speed <0.05 m/s at recorded odometry closest to CPA, not proof of impact.','trials':forensics},indent=2)+'\n')
print(json.dumps({'samples':{v:len(sig[v]) for v in V},'forensics':forensics},indent=2))
