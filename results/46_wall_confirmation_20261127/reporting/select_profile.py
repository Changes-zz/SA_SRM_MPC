#!/usr/bin/env python3
"""Select before motion trials, subject to capture/recovery and false-return counts."""
from pathlib import Path
import json,shutil
r=Path(__file__).resolve().parents[1];repo=r.parents[1];a=json.loads((r/'assessment.json').read_text());candidates=[];details={}
for n in (5,4):
 runs=a['comparison'][str(n)]
 if len(runs)!=2:raise SystemExit('Both shadow trials are required for each point threshold')
 summaries=[v['summary'] for v in runs.values()];false=sum(s['perception_counts'].get('unmatched_dynamic_samples',0) for s in summaries)
 near=sum(s['perception_counts'].get('unmatched_dynamic_near_wall_samples',0) for s in summaries)
 static=sum(s['classification_matches'].get('r3_static',{}).get('active_static_as_dynamic',0) for s in summaries)
 splits=sum(s['perception_counts'].get('visible_raw_split',0) for s in summaries)
 repeats=[e for e in runs['restored_occlusion_shadow']['occlusion_responses'] if e['is_reappearance'] and e['had_prior_active']]
 cap=max(e['active_latency_s'] for e in repeats if e['active_latency_s'] is not None)
 # Lowest false dynamics first. When equal, fewer splits, then the stricter
 # five-point fit; partial-visibility misses remain disclosed separately.
 score=(near,false,static,splits,-n)
 details[str(n)]={'hard_pass':all(v['hard_pass'] for v in runs.values()),'maximum_capture_s':cap,'maximum_recovery_s':max(e['cap_recovery_latency_s'] for e in repeats if e['cap_recovery_latency_s'] is not None),'near_wall_unmatched':near,'unmatched_dynamic':false,'static_as_dynamic':static,'raw_splits':splits,'score':score}
 if details[str(n)]['hard_pass']:candidates.append((score,n))
if not candidates:raise SystemExit('Neither profile satisfies shadow hard gates')
_,n=min(candidates);source=r/'shadow_configs'/f'fit{n}.yaml';target=repo/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml';shutil.copy2(source,target)
(r/'selection.json').write_text(json.dumps({'selected_min_circle_fit_points':n,'candidates':details,'selection_rule':'enforce both capture and actual cap recovery <=1 s, including a second reduction after reveal; then minimize false dynamics/splits, with a stricter fit as tie-break'},indent=2)+'\n');print(n)
