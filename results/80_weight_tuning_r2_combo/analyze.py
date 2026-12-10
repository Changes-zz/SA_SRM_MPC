from pathlib import Path
import sys,json,csv,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from horizon_metrics import front
from evaluate_wall_smoke import occupied_boxes
spec=json.loads((OUT/'preflight.json').read_text()); params={e['variant']:e['parameters'] for e in spec}
executions=[json.loads(line) for line in (OUT/'execution.jsonl').read_text().splitlines()];rows=[];traces={}
for ex in executions:
 name=ex['attempt'];d=OUT/'trials'/name;p=d/'posthoc_metrics.json'; outcome=json.loads((d/'outcome.json').read_text()).get('outcome') if (d/'outcome.json').exists() else 'incomplete'
 m=json.loads(p.read_text()) if p.exists() else {}; valid=m.get('validity',{}); trace,_=read_jsonl(d/'controller.jsonl');record,_=read_jsonl(d/'recording.jsonl');traces[name]=record
 result=[r for r in trace if r.get('event')=='result'];ticks=[r for r in trace if r.get('event')=='watchdog_tick' and isinstance(r.get('ros'),(int,float)) and isinstance(r.get('steady'),(int,float)) and m.get('first_request_ros') is not None and r['ros']>=m['first_request_ros']]
 active=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
 f=front(record,m,'crossing') if m and record else {};cs=f.get('cross_side'); cs=cs if cs in ('front','rear') else 'indeterminate'
 costs=[r['costs'] for r in result if isinstance(r.get('costs'),dict) and all(isinstance(r['costs'].get(k),(int,float)) and math.isfinite(r['costs'][k]) for k in ('goal','control','risk','slack','total'))]
 totals=[c['total'] for c in costs if c['total']>0]; shares={k:float(np.mean([c[k]/c['total'] for c in costs if c['total']>0])) if totals else None for k in ('goal','control','risk','slack')}
 entry={'parameters':params[ex['variant']]}
 row={'variant':ex['variant'],'condition':ex['condition'],'attempt':name,'runner_exit':ex['runner_exit'],**entry['parameters'],'outcome':outcome,'goal_reached':m.get('arrived_event') if m else None,'safe_arrival':m.get('safe_arrival') if valid.get('trajectory_complete') and valid.get('truth_complete') else None,'valid_trajectory':valid.get('trajectory_complete',False),'valid_truth':valid.get('truth_complete',False),'valid_risk':valid.get('risk_complete',False),'validity_errors':'; '.join(valid.get('errors',[]))}
 for k in ('min_circle_gap_m','min_wall_gap_m','terminal_goal_error_m','arrival_s','path_length_m','mean_speed_mps','low_speed_duration_s','posthoc_risk_peak','posthoc_risk_integral','acceptance_fraction','raw_slsqp_success_fraction','worker_p50_ms','worker_p95_ms','worker_max_ms'):row[k]=m.get(k)
 row.update(cross_side=cs,cpa_side=f.get('cpa_side','indeterminate'),front_pass=(cs=='front') if cs in ('front','rear') else None,min_speed_before_cross_mps=f.get('robot_speed_min_before_cross_mps'),yield_duration_s=f.get('yield_duration_s'),acceleration_jitter_rms=m.get('acceleration_jitter_rms_mps3'),angular_velocity_rms=m.get('angular_velocity_rms_radps'),active_rtf=active,status8_retry_rate=float(np.mean([str(r.get('message','')).startswith('status8_scaled_retry; ') for r in result])) if result else None,slack_active_fraction=float(np.mean([c['slack']>1e-12 for c in costs])) if costs else None,mean_slack_per_step=float(np.mean([c['slack']/20 for c in costs])) if costs else None,**{k+'_share':v for k,v in shares.items()})
 rows.append(row)
(OUT/'trial_metrics.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
with (OUT/'trial_metrics.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)

completed=[r for r in rows if r['runner_exit']==0]
summary=[]
for e in spec:
 rr=[r for r in completed if r['variant']==e['variant']]
 if not rr:continue
 def mean(k):
  v=[r[k] for r in rr if r[k] is not None];return float(np.mean(v)) if len(v)==len(rr) else None
 def worst(k):
  v=[r[k] for r in rr if r[k] is not None];return min(v) if len(v)==len(rr) else None
 row={'variant':e['variant'],'runs':len(rr),'safe_count':sum(r['safe_arrival'] is True for r in rr),'mean_circle_gap_m':mean('min_circle_gap_m'),'worst_circle_gap_m':worst('min_circle_gap_m'),'mean_wall_gap_m':mean('min_wall_gap_m'),'worst_wall_gap_m':worst('min_wall_gap_m')}
 for k in ('arrival_s','low_speed_duration_s','raw_slsqp_success_fraction','worker_p95_ms','posthoc_risk_integral','risk_share','goal_share','slack_share'):
  row['mean_'+k]=mean(k)
 summary.append(row)
if summary:
 with (OUT/'candidate_summary.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=summary[0].keys());w.writeheader();w.writerows(summary)
if len([r for r in summary if not r['variant'].endswith('_no_srm') and r['runs']==3])>=7:
 candidates=[r for r in summary if r['variant'] in ('C1_g3','C2_g6','C3_g10','C4_g10_r5','C5_g6_s2000')]
 # Lexicographic: safe count, clearance threshold, mean stall, arrival, success; missing arrival is infinity.
 key=lambda r:(-r['safe_count'], -(r['worst_circle_gap_m'] is not None and r['worst_circle_gap_m']>=.25), r['mean_low_speed_duration_s'] if r['mean_low_speed_duration_s'] is not None else float('inf'),r['mean_arrival_s'] if r['mean_arrival_s'] is not None else float('inf'),-(r['mean_raw_slsqp_success_fraction'] if r['mean_raw_slsqp_success_fraction'] is not None else -1))
 ranking=sorted(candidates,key=key);(OUT/'ranking.json').write_text(json.dumps({'rule':'safe_count desc, worst_gap >= 0.25 first, mean low-speed asc, mean arrival asc, mean SLSQP success desc; missing means rank last','ranking':ranking},indent=2)+'\n')
