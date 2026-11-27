#!/usr/bin/env python3
"""Assess this round against CRITERIA.md; retain diagnostic counts separately."""
import json,sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
repo=root.parents[1]
sys.path.insert(0,str(repo/'sa_srm_mpc_ros/tools'))
from assess_wall_suite import audit, response

def read(p): return json.loads(p.read_text())

def assess(p):
 s=read(p/'summary.json'); a=audit(p,s)
 gaps=list(s['dynamic_gap_estimate_m'].values())+[s['minimum_wall_gap_estimate_m']]
 failures=[]
 if s['mode']=='motion' and not s['goal_reached']:failures.append('arrival')
 if not gaps or any(v is None or v<.02 for v in gaps):failures.append('clearance')
 if s['solve_p95_s'] is None or s['solve_p95_s']>=.15:failures.append('p95')
 if s['matched_nees_95_coverage'] is None or s['matched_nees_95_coverage']<.9:failures.append('nees')
 responses=a['occlusion_responses']; repeats=[r for r in responses if r['is_reappearance'] and r['had_prior_active']]
 for r in repeats:
  if r['active_latency_s'] is None or r['active_latency_s']>1.+1e-9:failures.append('repeated_capture')
  if r['cap_recovery_latency_s'] is None or r['cap_recovery_latency_s']>1.+1e-9:failures.append('repeated_cap')
 counts=s['perception_counts']
 perception_failures=[k for k in ('static_capacity_omitted','dynamic_capacity_omitted','unmatched_dynamic_near_wall_samples','visible_raw_split') if counts.get(k,0)]
 if 'noise_transport_unverified' in a['failed_gates']:perception_failures.append('noise_transport_unverified')
 return dict(outcome=s.get('outcome'),arrival=s['goal_reached'],acceptance=s['acceptance_fraction'],
   acceptance_target_met=s['acceptance_fraction'] is not None and s['acceptance_fraction']>=.9,
   needs_acceptance_review=s['acceptance_fraction'] is None or s['acceptance_fraction']<.95,
   dynamic_gaps=s['dynamic_gap_estimate_m'],wall_gap=s['minimum_wall_gap_estimate_m'],p95=s['solve_p95_s'],nees=s['matched_nees_95_coverage'],
   counts=counts,classification=s['classification_matches'],radii=[s['fitted_radius_p50_m'],s['fitted_radius_p95_m']],
   raw_missing_approx=counts.get('visible_truth_samples',0)-counts.get('visible_raw_single',0)-counts.get('visible_raw_split',0),
   reappearances=responses,lost_counts=a['lost_counts'],scan_transport=a['scan_transport'],
   hard_failures=sorted(set(failures)),perception_failures=perception_failures,rejections=s['rejection_reasons'])

out={}
for group in ('mixed_shadow','restored_occlusion_shadow','noisy_shadow','final','impaired'):
 p=root/group
 trials=[p] if (p/'summary.json').exists() else sorted(x.parent for x in p.glob('*/summary.json'))
 runs={str(t.relative_to(root)):assess(t) for t in trials}
 hashes=[read(t/'source_sha256.json') for t in trials];configs=[(t/'lidar_config.yaml').read_bytes() for t in trials]
 out[group]=dict(count=len(trials),source_consistent=bool(hashes) and all(h==hashes[0] for h in hashes),
   config_consistent=bool(configs) and len(set(configs))==1,runs=runs)
(root/'assessment.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(out,ensure_ascii=False,indent=2))
