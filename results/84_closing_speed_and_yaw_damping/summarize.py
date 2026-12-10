from pathlib import Path
import csv,json,math,statistics
P=Path(__file__).resolve().parent
rows=json.loads((P/'trial_metrics.json').read_text())
names=[x['variant'] for x in json.loads((P/'preflight.json').read_text())]
def write(name, data, fields=None):
 if not data and not fields:return
 with (P/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields or list(data[0]),extrasaction='ignore');w.writeheader();w.writerows(data)
def calc(rr,k,fn=statistics.mean):
 v=[r.get(k) for r in rr]
 return fn(v) if v and all(isinstance(x,(int,float)) and math.isfinite(x) for x in v) else None
cross=[r for r in rows if r['scenario']=='crossing']
write('part_a_crossing_metrics.csv',cross)
summ=[]
for name in names:
 rr=[r for r in cross if r['variant']==name]
 d={'variant':name,'runs':len(rr),'safe_count':sum(r['safe_arrival'] is True for r in rr)}
 for k in ('max_left_yaw_excursion_deg','max_left_deviation_m','min_speed_before_cross_mps','first_decel_y_m','arrival_s','raw_slsqp_success_fraction','angular_velocity_rms','acceleration_jitter_rms','posthoc_risk_integral'):
  d['mean_'+k]=calc(rr,k)
 d['worst_min_circle_gap_m']=calc(rr,'min_circle_gap_m',min)
 d['worst_min_wall_gap_m']=calc(rr,'min_wall_gap_m',min)
 d['qualifies']=(name!='C1_ref' and len(rr)==2 and d['safe_count']==2 and d['worst_min_circle_gap_m'] is not None and d['worst_min_circle_gap_m']>=.35 and d['mean_raw_slsqp_success_fraction'] is not None and d['mean_raw_slsqp_success_fraction']>=.98 and d['mean_arrival_s'] is not None and d['mean_arrival_s']<=26 and d['mean_max_left_yaw_excursion_deg'] is not None and d['mean_max_left_deviation_m'] is not None)
 summ.append(d)
write('part_a_summary.csv',summ)
q=[d for d in summ if d['qualifies']]
# Predeclared operationalization of the two-objective rank: lexicographic mean yaw,
# then mean lateral deviation, then larger worst clearance, then mean arrival.
q.sort(key=lambda d:(d['mean_max_left_yaw_excursion_deg'],d['mean_max_left_deviation_m'],-d['worst_min_circle_gap_m'],d['mean_arrival_s']))
winners=[q[0]['variant']] if q else []
if q:
 second=next((d for d in q[1:] if d['variant'].split('_')[0]!=winners[0].split('_')[0]), q[1] if len(q)>1 else None)
 if second: winners.append(second['variant'])
selection={'winners':winners,'part_a_complete':len(cross)==12 and all(sum(r['variant']==n for r in cross)==2 for n in names),'rule':'2/2 safe, worst circle gap >=0.35 m, mean SLSQP success >=0.98, mean arrival <=26.0 s; rank lexicographically by mean yaw excursion then mean left deviation, then descending worst circle gap then ascending arrival','winner':q[0]['variant'] if q else None,'qualifying_candidates':[d['variant'] for d in q]}
(P/'selection.json').write_text(json.dumps(selection,indent=2)+'\n')
print(json.dumps(selection))
other=[r for r in rows if r['scenario']!='crossing']
if other:write('part_b_cross_scene_metrics.csv',other)
if selection['winner']:
 winner=[r for r in rows if r['variant']==selection['winner']]
 with (P.parent/'81_weight_tuning_r3_cross_scene/summary_by_config.csv').open() as f:
  comp=[x for x in csv.DictReader(f) if x['variant'] in ('C0_base','C1_g3','C5_g6_s2000')]
 d={'variant':selection['winner'],'runs':len(winner),'safe_count':sum(r['safe_arrival'] is True for r in winner),'nominal_safe_count':sum(r['safe_arrival'] is True and r['condition']=='nominal' for r in winner),'impaired_safe_count':sum(r['safe_arrival'] is True and r['condition']=='impaired' for r in winner)}
 for k in ('min_circle_gap_m','min_wall_gap_m'):
  d['mean_'+k]=calc(winner,k);d['worst_'+k]=calc(winner,k,min)
 for k in ('arrival_s','low_speed_duration_s','raw_slsqp_success_fraction','worker_p95_ms','posthoc_risk_integral'):d['mean_'+k]=calc(winner,k)
 comp.append(d);write('full_8cell_comparison.csv',comp)
