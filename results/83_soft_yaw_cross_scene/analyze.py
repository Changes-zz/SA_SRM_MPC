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
from posthoc_hold import compute_metrics as hold_metrics
from horizon_metrics import front
from evaluate_wall_smoke import occupied_boxes
spec=json.loads((OUT/'preflight.json').read_text()); params={e['variant']:e['parameters'] for e in spec}
executions=[json.loads(line) for line in (OUT/'execution.jsonl').read_text().splitlines()];rows=[];traces={}
for ex in executions:
 
 if not ex['controller_request_seen'] and ex['runner_exit'] != 0: continue
 name=ex['attempt'];d=OUT/'trials'/name;p=d/'posthoc_metrics.json'; outcome=json.loads((d/'outcome.json').read_text()).get('outcome') if (d/'outcome.json').exists() else 'incomplete'
 m=json.loads(p.read_text()) if p.exists() else {}
 if m and ex['scenario']=='occlusion':
  h=hold_metrics(d); (d/'posthoc_hold_metrics.json').write_text(json.dumps(h,indent=2,allow_nan=False)+'\n'); m['min_circle_gap_m']=h['min_circle_gap_m'];m['min_wall_gap_m']=h['min_wall_gap_m'];m['safe_arrival']=m['safe_arrival'] and h['safe_arrival'];m['validity']['trajectory_complete'] &= h['validity']['trajectory_complete'];m['validity']['truth_complete'] &= h['validity']['truth_complete'];m['validity']['risk_complete'] &= h['validity']['risk_complete'];m['validity']['errors'] += h['validity']['errors']
 valid=m.get('validity',{}); trace,_=read_jsonl(d/'controller.jsonl');record,_=read_jsonl(d/'recording.jsonl');traces[name]=record
 result=[r for r in trace if r.get('event')=='result'];ticks=[r for r in trace if r.get('event')=='watchdog_tick' and isinstance(r.get('ros'),(int,float)) and isinstance(r.get('steady'),(int,float)) and m.get('first_request_ros') is not None and r['ros']>=m['first_request_ros']]
 active=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
 f=front(record,m,'crossing') if m and record and ex['scenario']=='crossing' else {};cs=f.get('cross_side'); cs=cs if cs in ('front','rear') else 'indeterminate'
 costs=[r['costs'] for r in result if isinstance(r.get('costs'),dict) and all(isinstance(r['costs'].get(k),(int,float)) and math.isfinite(r['costs'][k]) for k in ('goal','control','risk','slack','total'))]
 totals=[c['total'] for c in costs if c['total']>0]; shares={k:float(np.mean([c[k]/c['total'] for c in costs if c['total']>0])) if totals else None for k in ('goal','control','risk','slack')}
 entry={'parameters':params[ex['variant']]}
 row={'variant':ex['variant'],'condition':ex['condition'],'scenario':ex['scenario'],'attempt':name,'runner_exit':ex['runner_exit'],**entry['parameters'],'outcome':outcome,'goal_reached':m.get('arrived_event') if m else None,'safe_arrival':m.get('safe_arrival') if valid.get('trajectory_complete') and valid.get('truth_complete') else None,'valid_trajectory':valid.get('trajectory_complete',False),'valid_truth':valid.get('truth_complete',False),'valid_risk':valid.get('risk_complete',False),'validity_errors':'; '.join(valid.get('errors',[]))}
 for k in ('min_circle_gap_m','min_wall_gap_m','terminal_goal_error_m','arrival_s','path_length_m','mean_speed_mps','low_speed_duration_s','posthoc_risk_peak','posthoc_risk_integral','acceptance_fraction','raw_slsqp_success_fraction','worker_p50_ms','worker_p95_ms','worker_max_ms'):row[k]=m.get(k)
 row.update(cross_side=cs,cpa_side=f.get('cpa_side','indeterminate'),front_pass=(cs=='front') if cs in ('front','rear') else None,min_speed_before_cross_mps=f.get('robot_speed_min_before_cross_mps'),yield_duration_s=f.get('yield_duration_s'),acceleration_jitter_rms=m.get('acceleration_jitter_rms_mps3'),angular_velocity_rms=m.get('angular_velocity_rms_radps'),active_rtf=active,status8_retry_rate=float(np.mean([str(r.get('message','')).startswith('status8_scaled_retry; ') for r in result])) if result else None,slack_active_fraction=float(np.mean([c['slack']>1e-12 for c in costs])) if costs else None,mean_slack_per_step=float(np.mean([c['slack']/20 for c in costs])) if costs else None,**{k+'_share':v for k,v in shares.items()})
 if ex['scenario']=='crossing':
  # Restrict to first traversal before y exceeds 1.2 and to the actual control interval.
  od=[r for r in record if r.get('type')=='odom' and isinstance(r.get('stamp'),(int,float)) and r['stamp']>=m.get('first_request_ros',float('inf')) and (m.get('goal_stamp_ros') is None or r['stamp']<=m['goal_stamp_ros'])]
  pre=[]
  for r in od:
   if r['position'][1]>1.2: break
   pre.append(r)
  row['max_left_deviation_m']=max(0.,-min(r['position'][0] for r in pre)) if pre else None
  row['max_left_yaw_excursion_deg']=max(0.,max(math.degrees(math.atan2(math.sin(r['yaw']-math.pi/2),math.cos(r['yaw']-math.pi/2))) for r in pre)) if pre else None
  eligible=[r for r in pre if r['position'][1]>=-0.7]
  row['min_speed_before_cross_mps']=min(math.hypot(*r['velocity'][:2]) for r in eligible) if eligible else None
  reached=False; row['first_decel_y_m']=None
  for r in pre:
   speed=math.hypot(*r['velocity'][:2])
   if reached and speed<.20:
    row['first_decel_y_m']=r['position'][1];break
   if speed>=.20:reached=True
 else:
  row.update(max_left_deviation_m=None,max_left_yaw_excursion_deg=None,first_decel_y_m=None)
 rows.append(row)
(OUT/'trial_metrics.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
if rows:
 with (OUT/'trial_metrics.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)

def aggregate(rr):
 def calc(k,fun):
  v=[r[k] for r in rr if isinstance(r.get(k),(int,float)) and math.isfinite(r[k])]
  return float(fun(v)) if len(v)==len(rr) and v else None
 d={'runs':len(rr),'safe_count':sum(r['safe_arrival'] is True for r in rr),'nominal_safe_count':sum(r['safe_arrival'] is True and r['condition']=='nominal' for r in rr),'impaired_safe_count':sum(r['safe_arrival'] is True and r['condition']=='impaired' for r in rr)}
 for k in ('min_circle_gap_m','min_wall_gap_m'):
  d['mean_'+k]=calc(k,np.mean);d['worst_'+k]=calc(k,min)
 for k in ('arrival_s','low_speed_duration_s','raw_slsqp_success_fraction','worker_p95_ms','posthoc_risk_integral'): d['mean_'+k]=calc(k,np.mean)
 return d
for filename,groups in [('summary_by_config.csv',[(e['variant'],None) for e in spec]),('summary_by_scenario.csv',[(e['variant'],s) for s in ('crossing','dual','mixed','occlusion') for e in spec])]:
 summaries=[]
 for name,scene in groups:
  rr=[r for r in rows if r['variant']==name and (scene is None or r['scenario']==scene)]
  d={'variant':name};
  if scene is not None:d['scenario']=scene
  d.update(aggregate(rr));summaries.append(d)
 with (OUT/filename).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=summaries[0]);w.writeheader();w.writerows(summaries)
