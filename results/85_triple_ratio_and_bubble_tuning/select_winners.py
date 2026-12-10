from pathlib import Path
import csv,json,math,statistics
P=Path(__file__).resolve().parent
rows=json.loads((P/'trial_metrics.json').read_text());names=[e['variant'] for e in json.loads((P/'preflight.json').read_text())]
def calc(rr,k,fn=statistics.mean):
 v=[r.get(k) for r in rr]
 return fn(v) if v and all(isinstance(x,(int,float)) and math.isfinite(x) for x in v) else None
summ=[]
for name in names:
 rr=[r for r in rows if r['variant']==name and (r['scenario']=='crossing' or (r['scenario']=='dual' and r['condition']=='nominal'))]; cr=[r for r in rr if r['scenario']=='crossing'];du=[r for r in rr if r['scenario']=='dual']
 d=dict(variant=name,runs=len(rr),safe_count=sum(r['safe_arrival'] is True for r in rr),worst_circle_gap_m=calc(rr,'min_circle_gap_m',min),mean_raw_slsqp_success_fraction=calc(rr,'raw_slsqp_success_fraction'),mean_crossing_arrival_s=calc(cr,'arrival_s'),dual_nominal_arrival_s=calc(du,'arrival_s'),mean_crossing_left_yaw_deg=calc(cr,'max_left_yaw_excursion_deg'),mean_crossing_left_deviation_m=calc(cr,'max_left_deviation_m'),mean_crossing_min_speed_mps=calc(cr,'min_speed_before_cross_mps'),mean_crossing_first_decel_y_m=calc(cr,'first_decel_y_m'),mean_worker_p95_ms=calc(rr,'worker_p95_ms'),worst_wall_gap_m=calc(rr,'min_wall_gap_m',min),crossing_sides=';'.join(str(r['cross_side']) for r in cr),cpa_sides=';'.join(str(r['cpa_side']) for r in cr))
 d['eligible']=bool(len(rr)==3 and len(cr)==2 and len(du)==1 and d['safe_count']==3 and d['worst_circle_gap_m'] is not None and d['worst_circle_gap_m']>=.25 and d['mean_raw_slsqp_success_fraction'] is not None and d['mean_raw_slsqp_success_fraction']>=.95 and d['mean_crossing_arrival_s'] is not None and d['mean_crossing_arrival_s']<=23 and d['dual_nominal_arrival_s'] is not None and d['dual_nominal_arrival_s']<=45 and d['mean_crossing_left_yaw_deg'] is not None)
 d['tier']=0 if d['eligible'] and d['mean_crossing_left_yaw_deg']<=15 and all(r['cross_side']=='rear' or r['cpa_side']=='rear' for r in cr) else (1 if d['eligible'] else None)
 summ.append(d)
with (P/'part_a_summary.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(summ[0]));w.writeheader();w.writerows(summ)
complete=all(d['runs']==3 for d in summ) and len(summ)==8
if not complete:raise RuntimeError('Part A incomplete')
q=sorted((d for d in summ if d['eligible']),key=lambda d:(d['tier'],d['mean_crossing_left_yaw_deg'],d['dual_nominal_arrival_s'],-d['worst_circle_gap_m'],d['mean_crossing_arrival_s']))
fallback=False
if not q and not any(d['dual_nominal_arrival_s'] is not None and d['dual_nominal_arrival_s']<=45 for d in summ):
 q=sorted((d for d in summ if d['safe_count']==3 and d['runs']==3 and d['mean_crossing_left_yaw_deg'] is not None and d['dual_nominal_arrival_s'] is not None),key=lambda d:(d['mean_crossing_left_yaw_deg'],d['dual_nominal_arrival_s']));fallback=True
# At each selection choose a new family only among same-tier candidates within 2 degrees of the strict next rank.
selected=[];limit=2 if fallback else 3
while q and len(selected)<limit:
 best=q[0];same=[x for x in q if x['tier']==best['tier'] and x['mean_crossing_left_yaw_deg']<=best['mean_crossing_left_yaw_deg']+2]
 unused=[x for x in same if x['variant'].split('_')[0].rstrip('0123456789') not in {a['variant'].split('_')[0].rstrip('0123456789') for a in selected}]
 chosen=unused[0] if selected and unused else best;selected.append(chosen);q.remove(chosen)
selection=dict(part_a_complete=complete,winners=[d['variant'] for d in selected],fallback=fallback,eligible_candidates=[d['variant'] for d in summ if d['eligible']],rule='Eligibility and tier per Round 6 specification; strict lexicographic rank, prefer unused family within 2 degrees and same tier; fallback only when no dual nominal arrival <=45s.')
(P/'selection.json').write_text(json.dumps(selection,indent=2)+'\n');print(json.dumps(selection))
