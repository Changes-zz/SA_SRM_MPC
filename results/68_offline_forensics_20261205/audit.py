#!/usr/bin/env python3
"""Read-only descriptive audit of experiment 67; results are trial-level, not causal tests."""
import csv,json,math,statistics
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np
BASE=Path(__file__).resolve().parents[1]/'67_statistical_eval_framework_20261204'
OUT=Path(__file__).resolve().parent
metrics=json.loads((BASE/'trial_metrics.json').read_text())
rows=[]; details=[]; vals=defaultdict(list); event_counts=Counter()
for m in metrics:
 p=Path(m['trial_directory']); trace=[json.loads(s) for s in (p/'controller.jsonl').open() if s.strip()]
 req={x['plan_id']:x for x in trace if x.get('event')=='request'}
 res=[x for x in trace if x.get('event')=='result']; counts=Counter(str(x.get('status')) for x in res)
 near=[]; far=[]; failures=[]; sig=[]; th=[]; costs=defaultdict(list)
 for x in res:
  q=req.get(x.get('plan_id'),{}); state=q.get('state',[]); obs=q.get('static_obstacles',[])
  gap=min((math.hypot(state[0]-o[0],state[1]-o[1])-.3-o[2] for o in obs),default=None) if len(state)>=2 else None
  subset=near if gap is not None and gap<.6 else far
  subset.append(x)
  for k,v in (x.get('costs') or {}).items():
   if isinstance(v,(int,float)) and math.isfinite(v):costs[k].append(v);vals['cost_'+k].append(v)
  for a in x.get('theta',[]):
   for v in a:
    if isinstance(v,(int,float)) and math.isfinite(v):th.append(v);vals['theta'].append(v)
  for v in x.get('sigma_end',[]):
   if isinstance(v,(int,float)) and math.isfinite(v):sig.append(v);vals['sigma_end'].append(v)
  if not x.get('accepted') or x.get('status') in (8,9) or 'budget' in str(x.get('fallback_reason','')):
   failures.append(dict(ros=x.get('ros'),plan_id=x.get('plan_id'),status=x.get('status'),accepted=x.get('accepted'),fallback=x.get('fallback_reason'),elapsed=x.get('elapsed'),static_count=q.get('static_count'),dynamic_count=q.get('dynamic_count'),estimated_static_gap=gap,first_step_slack=x.get('first_step_slack')))
 def rate(xs,pred):return sum(bool(pred(x)) for x in xs)/len(xs) if xs else None
 spec=json.loads((p/'trial_spec.json').read_text()); var=spec['variation']; phase=var['phase_offset_rad']+(0 if m['scenario']=='occlusion' else .6); speed=(.45 if m['scenario']=='occlusion' else .25)*var['speed_multiplier']; jump=abs(speed*math.sin(phase))
 e=Counter(x.get('event') for x in trace);event_counts.update(e)
 row=dict(scenario=m['scenario'],seed=m['seed_id'],safe=m['safe_arrival'],circle_gap=m['min_circle_gap_m'],wall_gap=m['min_wall_gap_m'],acceptance=m['acceptance_fraction'],results=len(res),status8=counts['8'],status9=counts['9'],near_count=len(near),near_status89_rate=rate(near,lambda x:x.get('status') in (8,9)),far_count=len(far),far_status89_rate=rate(far,lambda x:x.get('status') in (8,9)),near_acceptance=rate(near,lambda x:x.get('accepted')),far_acceptance=rate(far,lambda x:x.get('accepted')),solver_failure_stop=e['solver_failure_stop'],safety_guard_stop=e['safety_guard_stop'],start_delay_s=var['start_delay_s'],analytic_start_speed_jump_mps=jump,theta_n=len(th),theta_p25=float(np.quantile(th,.25)) if th else None,theta_median=float(np.median(th)) if th else None,theta_p75=float(np.quantile(th,.75)) if th else None,theta_p95=float(np.quantile(th,.95)) if th else None,theta_saturation_fraction=sum(v >= 5 for v in th)/len(th) if th else None,sigma_end_n=len(sig),sigma_lower_bound_p50=float(np.median(th))/10 if th else None,cost_goal_median=float(np.median(costs['goal'])) if costs['goal'] else None,cost_control_median=float(np.median(costs['control'])) if costs['control'] else None,cost_risk_median=float(np.median(costs['risk'])) if costs['risk'] else None,cost_slack_median=float(np.median(costs['slack'])) if costs['slack'] else None)
 rows.append(row);details.append(dict(scenario=m['scenario'],seed=m['seed_id'],events=dict(e),status=dict(counts),failures=failures))
with (OUT/'trial_audit.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
(OUT/'event_details.json').write_text(json.dumps(details,ensure_ascii=False,indent=2))
def quant(a):return dict(n=len(a),p0=min(a),p25=float(np.quantile(a,.25)),p50=float(np.quantile(a,.5)),p75=float(np.quantile(a,.75)),p95=float(np.quantile(a,.95)),p100=max(a)) if a else {'n':0}
summary={'distributions_result_weighted':{k:quant(v) for k,v in vals.items()},'events':dict(event_counts),'trial_count':len(rows),'status8_total':sum(x['status8'] for x in rows),'status9_total':sum(x['status9'] for x in rows),'near_results':sum(x['near_count'] for x in rows),'far_results':sum(x['far_count'] for x in rows),'near_status89_count':sum(round((x['near_status89_rate'] or 0)*x['near_count']) for x in rows),'far_status89_count':sum(round((x['far_status89_rate'] or 0)*x['far_count']) for x in rows)}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False));print(json.dumps(summary,indent=2))
