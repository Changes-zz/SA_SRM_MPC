"""All 16 new trials and the same 16 historical 58 cells; no selected retries."""
from pathlib import Path
from collections import Counter
import csv,json,math
import numpy as np
from prepare import OUT,ROOT,REF,SCENES,PROFILE,save

def read(p):return json.loads(p.read_text())
def finite(x):return x is not None and math.isfinite(x)
def pct(a,p):return float(np.percentile(a,p)) if len(a) else None
def collect(base,version):
 rows=[]
 for group in ('nominal','impaired'):
  for scene in SCENES:
   for rep in range(1,4 if group=='nominal' else 2):
    d=base/group/f'{scene}_{rep:02}'
    if not (d/'summary.json').exists():continue
    s=read(d/'summary.json');t=read(d/'trial.json')
    ev=[json.loads(x) for x in (d/'controller.jsonl').open()]
    req=[x for x in ev if x['event']=='request'];res=[x for x in ev if x['event']=='result']
    times=[x['elapsed']*1000 for x in res];cl=[x for x in ev if x['event']=='watchdog_tick' and x.get('ros',0)>0]
    rtf=(cl[-1]['ros']-cl[0]['ros'])/(cl[-1]['steady']-cl[0]['steady']) if len(cl)>1 else None
    gaps=s.get('dynamic_gap_estimate_m',{});validg=[v for v in gaps.values() if finite(v)]
    expected={'r3_a','r3_b'} if scene=='dual' else {'r3_a','r3_static'} if scene=='mixed' else {'r3_a'}
    truth_covered=set(gaps)==expected and all(finite(v) for v in gaps.values())
    cyl=min(validg) if validg else None;wall=s.get('minimum_wall_gap_estimate_m');err=s.get('last_goal_distance_m')
    arrival=s['goal_stamp']-req[0]['ros'] if s.get('goal_stamp') is not None and req else None
    safe=bool(s.get('goal_reached') and finite(err) and err<=.1 and truth_covered and finite(cyl) and cyl>=.02 and finite(wall) and wall>=.02)
    # 58 logs lack solver_success; reconstruct from raw status/fallback, explicitly labelled.
    raw=[bool(x['solver_success']) if 'solver_success' in x and x['solver_success'] is not None else x.get('status')==0 and not x.get('fallback_reason') for x in res]
    falls=Counter(x.get('fallback_reason') or 'converged_or_no_fallback' for x in res)
    near=[x for x in req if np.linalg.norm(np.array(x['state'][:2])-x['goal'])<.6]
    row=dict(version=version,group=group,scene=scene,rep=rep,trial=f'{group}/{scene}_{rep:02}',
      profile=PROFILE if version=='stage4' else 'uniform_2.0s',goal_reached=bool(s.get('goal_reached')),safe_arrival=safe,truth_objects_covered=truth_covered,
      arrival_s=arrival,goal_stamp_sim_s=s.get('goal_stamp'),terminal_error_m=err,
      min_cylinder_gap_m=cyl,min_wall_gap_m=wall,dynamic_gaps=gaps,
      worker_p50_ms=pct(times,50),worker_p95_ms=pct(times,95),worker_max_ms=max(times,default=None),
      worker_over85_fraction=float(np.mean(np.array(times)>85)) if times else None,
      acceptance_rate=s.get('acceptance_fraction'),raw_slsqp_success_rate=float(np.mean(raw)) if raw else None,
      raw_slsqp_basis='solver_success' if version=='stage4' else 'historical proxy: raw status==0 and no fallback',
      budget_candidate_fraction=falls['budget_candidate']/len(res) if res else None,
      escape_candidate_fraction=falls['escape_candidate']/len(res) if res else None,
      fallback_counts=dict(falls),rejection_reasons=s.get('rejection_reasons',{}),result_frames=len(res),measured_rtf=rtf,
      terminal_phase_s=s['goal_stamp']-near[0]['ros'] if near and s.get('goal_stamp') else None,
      scan_noise_std=t['scan_impairment']['noise_std_m'],scan_delay=t['scan_impairment']['delay_sim_s'],scan_seed=t['scan_impairment']['seed'])
    row['gate_real_time']=bool(finite(rtf) and rtf>=.99)
    row['gate_p95']=bool(times and row['worker_p95_ms']<85)
    row['gate_acceptance']=bool(finite(row['acceptance_rate']) and row['acceptance_rate']>=.99)
    row['all_trial_gates_passed']=safe and all(row[k] for k in ('gate_real_time','gate_p95','gate_acceptance'))
    costs=[x.get('costs') for x in res];complete_costs=bool(costs and all(costs))
    for k in ('goal','control','risk','slack','total'):
     row[f'J_{k}_mean_per_N']=float(np.mean([x[k]/20 for x in costs])) if complete_costs else None
     row[f'J_{k}_max_raw']=float(max(x[k] for x in costs)) if complete_costs else None
    rows.append(row)
 return rows

# Higher cylinder/wall/acceptance is better; other selected metrics lower is better.
METRICS={'arrival_s':False,'terminal_error_m':False,'min_cylinder_gap_m':True,'min_wall_gap_m':True,
 'worker_p95_ms':False,'worker_max_ms':False,'acceptance_rate':True,'raw_slsqp_success_rate':True,'budget_candidate_fraction':False}
MERGE_METRICS=('arrival_s','min_cylinder_gap_m','min_wall_gap_m','worker_p95_ms','acceptance_rate')
def aggregate(rows):
 groups=[]
 for version in ('58','stage4'):
  for g in ('nominal','impaired'):
   for s in SCENES:
    rr=[r for r in rows if (r['version'],r['group'],r['scene'])==(version,g,s)]
    if not rr:continue
    a=dict(version=version,group=g,scene=s,trials=len(rr),safe_arrivals=sum(r['safe_arrival'] for r in rr),all_gate_passes=sum(r['all_trial_gates_passed'] for r in rr))
    for k,higher in METRICS.items():
     vals=[r[k] for r in rr if finite(r[k])]
     a[k+'_mean']=float(np.mean(vals)) if vals else None
     a[k+'_worst']=(min(vals) if higher else max(vals)) if vals else None
    groups.append(a)
 return groups

def write_csv(name,rows):
 if not rows:return
 with (OUT/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader()
  for r in rows:w.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in r.items()})

def main():
 current=collect(OUT,'stage4');baseline=collect(REF,'58');groups=aggregate(baseline+current)
 contrasts=[]
 for a in groups:
  if a['version']!='stage4':continue
  b=next(r for r in groups if r['version']=='58' and r['group']==a['group'] and r['scene']==a['scene'])
  c=dict(group=a['group'],scene=a['scene'],stage4_trials=a['trials'],reference58_trials=b['trials'])
  worse=[]
  for k,higher in METRICS.items():
   for stat in ('mean','worst'):
    key=k+'_'+stat;x=a[key];y=b[key];delta=x-y if finite(x) and finite(y) else None
    c['stage4_'+key]=x;c['ref58_'+key]=y;c['delta_'+key]=delta
    ok=bool(delta is not None and (delta>=-1e-12 if higher else delta<=1e-12));c[key+'_no_worse']=ok
    if k in MERGE_METRICS and not ok:worse.append(key)
  c['non_regression_failed']=worse;c['non_regression_passed']=not worse;contrasts.append(c)
 for r in current:
  ref=next(x for x in baseline if x['trial']==r['trial'])
  for k in ('arrival_s','terminal_error_m','min_cylinder_gap_m','min_wall_gap_m','worker_p95_ms','worker_max_ms','acceptance_rate','raw_slsqp_success_rate','budget_candidate_fraction'):
   r['ref58_'+k]=ref[k];r['delta_vs58_'+k]=r[k]-ref[k] if finite(r[k]) and finite(ref[k]) else None
 save(OUT/'summary.json',current);write_csv('summary.csv',current)
 save(OUT/'reference58_summary.json',baseline);write_csv('reference58_summary.csv',baseline)
 save(OUT/'aggregate.json',groups);write_csv('aggregate.csv',groups)
 save(OUT/'comparison.json',contrasts);write_csv('comparison.csv',contrasts)
 integrity=read(OUT/'verification.json') if (OUT/'verification.json').exists() else {}
 costs=read(OUT/'cost_recomputation.json') if (OUT/'cost_recomputation.json').exists() else {}
 complete=len(current)==16
 dec=dict(completed=len(current),expected=16,safe_arrivals=sum(x['safe_arrival'] for x in current),
  runtime_passes=sum(all(x[k] for k in ('gate_real_time','gate_p95','gate_acceptance')) for x in current),
  all_trial_gate_passes=sum(x['all_trial_gates_passed'] for x in current),
  safety_16_of_16=complete and all(x['safe_arrival'] for x in current),
  all_trial_gates_passed=complete and all(x['all_trial_gates_passed'] for x in current),
  historical58_group_non_regression=complete and len(contrasts)==8 and all(x['non_regression_passed'] for x in contrasts),
  integrity_passed=integrity.get('passed',False),cost_recomputation_passed=costs.get('passed',False),
  mainline_merged=False,automatic_merge=False)
 dec['video_gate_passed']=dec['all_trial_gates_passed'] and dec['integrity_passed'] and dec['cost_recomputation_passed']
 dec['eligible_for_merge_review']=dec['video_gate_passed'] and dec['historical58_group_non_regression']
 save(OUT/'decisions.json',dec)
 print(json.dumps(dec,ensure_ascii=False,indent=2))
 return current,baseline,groups,contrasts,dec
if __name__=='__main__':main()
