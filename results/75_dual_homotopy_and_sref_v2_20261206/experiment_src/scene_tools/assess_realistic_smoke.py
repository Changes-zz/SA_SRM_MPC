#!/usr/bin/env python3
"""Separate deployment interface health from physical-world closed-loop success."""
import argparse
import json
from pathlib import Path
from collections import Counter
import numpy as np


def evaluate(directory):
    root=Path(directory)
    rows=[json.loads(x) for x in (root/'recording.jsonl').read_text().splitlines()]
    trace=[json.loads(x) for x in (root/'controller.jsonl').read_text().splitlines()]
    summary=json.loads((root/'summary.json').read_text())
    gt=[r for r in rows if r['type']=='odom'];enc=[r for r in rows if r['type']=='encoder_odom']
    times=np.array([r['stamp'] for r in gt]);et=np.array([r['stamp'] for r in enc])
    encoded=np.array([r['position'] for r in enc]);world=np.c_[-encoded[:,1],encoded[:,0]-1.]
    projected=np.c_[np.interp(times,et,world[:,0]),np.interp(times,et,world[:,1])]
    actual=np.array([r['position'] for r in gt]);errors=np.linalg.norm(projected-actual,axis=1)
    results=[r for r in trace if r['event']=='result'];states=[r for r in trace if r['event']=='state']
    split={}
    for label,parked in (('stationary',True),('moving',False)):
        subset=[]
        for r in results:
            prior=[s for s in states if s['stamp']<=r['state_stamp']+1e-9]
            if prior and (abs(prior[-1]['v'])<.05)==parked:subset.append(r)
        split[label]={'count':len(subset),'control_acceptance':sum(bool(r['accepted']) for r in subset)/len(subset) if subset else None,
            'solver_acceptance':sum(bool(r['solver_accepted']) for r in subset)/len(subset) if subset else None,
            'safe_hold':sum(bool(r.get('held_zero')) for r in subset)}
    gaps=[*summary['dynamic_gap_estimate_m'].values(),summary['minimum_wall_gap_estimate_m']]
    goal_distance=float(np.linalg.norm(actual[-1]-[0.,4.]))
    value={'controller_goal_latched':summary['goal_reached'],
        'physical_goal_distance_m':goal_distance,'physical_goal_within_0_1m':goal_distance<=.1,
        'minimum_dynamic_gap_m':min(summary['dynamic_gap_estimate_m'].values()),
        'minimum_wall_gap_m':summary['minimum_wall_gap_estimate_m'],
        'all_physical_gaps_at_least_0_02m':all(g is not None and g>=.02 for g in gaps),
        'physical_closed_loop_pass':bool(summary['goal_reached'] and goal_distance<=.1 and all(g is not None and g>=.02 for g in gaps)),
        'localization_error_p50_m':float(np.percentile(errors,50)),
        'localization_error_p95_m':float(np.percentile(errors,95)),
        'localization_error_max_m':float(max(errors)),
        'physical_final_position_world':actual[-1].tolist(),
        'encoder_final_position_odom':encoded[-1].tolist(),
        'solve_p95_s':summary['solve_p95_s'],
        'command_speed_max_mps':summary['commanded_speed_max_mps'],
        'measured_body_speed_max_mps':summary['measured_speed_max_mps'],
        'state_invalid_reasons':dict(Counter(r['reason'] for r in trace if r['event']=='state_invalid')),
        'scene_frames':sorted({r['frame'] for r in rows if r['type']=='scene'}),
        'odom_frames':sorted({(r['frame'],r['child']) for r in enc}),
        'capacity_omissions':{k:summary['perception_counts'].get(k,0) for k in ('static_capacity_omitted','dynamic_capacity_omitted')},
        'acceptance_split_at_abs_v_0_05':split,
        'safe_hold_is_solver_convergence':False,
        'limitations':['Encoder pose is mapped by the initial known fixture transform only. Drift is intentionally not corrected with ground truth.',
            'A goal event in encoder odom does not establish physical arrival. Physics truth is used only for this offline audit.',
            'Command application feedback acknowledges published Twist, not motor execution.']}
    (root/'deployment_audit.json').write_text(json.dumps(value,indent=2)+'\n')
    return value


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);args=p.parse_args()
    print(json.dumps(evaluate(args.directory),indent=2))


if __name__=='__main__':main()
