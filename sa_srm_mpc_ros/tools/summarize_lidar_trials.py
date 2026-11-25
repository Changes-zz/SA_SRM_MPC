#!/usr/bin/env python3
"""Aggregate three scenes with three trials, retaining missing values."""
import argparse,json,statistics
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('root');p.add_argument('--output',required=True);a=p.parse_args()
root=Path(a.root); rows=[]
for scene in ('crossing','dual','mixed'):
    for trial in (1,2,3):
        path=root/f'trial_{trial}'/scene/'summary.json'
        if not path.exists(): rows.append({'scene':scene,'trial':trial,'missing':True});continue
        d=json.loads(path.read_text());p=d.get('perception',{});m=p.get('visible_or_coasting',{});record=path.with_name('recording.jsonl');all_scenes=[json.loads(line) for line in record.open() if '"type": "scene"' in line] if record.exists() else [];whole_valid=sum(row.get('valid') is True for row in all_scenes);g=[v for v in d.get('min_surface_gap_m',{}).values() if v is not None];cls=p.get('classification_matches',{});correct=total=0
        for name,v in cls.items():
            expected='static' if 'static' in name else 'dynamic'
            correct+=v.get(expected,0);total+=v.get('static',0)+v.get('dynamic',0)
        rows.append(dict(scene=scene,trial=trial,missing=False,goal_reached=d.get('goal_reached'),motion_duration_s=p.get('motion_duration_s'),min_gap_estimate_m=min(g) if g else None,accepted_fraction=d.get('acceptance_fraction'),solve_p95_s=d.get('solve_elapsed_p95_s'),scene_valid_fraction=p.get('valid_fraction'),scene_valid_fraction_recorded=whole_valid/len(all_scenes) if all_scenes else None,scene_recorded_count=len(all_scenes),nees_95_coverage=m.get('nees_95_coverage'),matched_samples=m.get('matched'),expected_samples=m.get('expected'),classification_correct_matched=correct,classification_matched=total,classification_fraction_matched=correct/total if total else None,worker_recovery_started=d.get('trace_events',{}).get('worker_recovery_started',0),solver_failure_stop=d.get('trace_events',{}).get('solver_failure_stop',0)))
summary={}
for scene in ('crossing','dual','mixed'):
    group=[x for x in rows if x['scene']==scene and not x['missing']];summary[scene]={'completed':len(group),'goal_count':sum(bool(x['goal_reached']) for x in group)}
    for field in ('motion_duration_s','min_gap_estimate_m','accepted_fraction','solve_p95_s','scene_valid_fraction','scene_valid_fraction_recorded','nees_95_coverage','classification_fraction_matched'):
        values=[x[field] for x in group if x.get(field) is not None]
        summary[scene][field]={'mean':statistics.mean(values),'worst':max(values) if field in ('motion_duration_s','solve_p95_s') else min(values)} if values else None
Path(a.output).write_text(json.dumps({'runs':rows,'by_scene':summary,'caveats':['gap is sampled piecewise-linear truth interpolation with assumed radii','NEES and classification cover matched samples only','worst P95 is not the pooled P95']},indent=2)+'\n')
