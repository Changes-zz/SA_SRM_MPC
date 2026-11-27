#!/usr/bin/env python3
"""Replay classification on recorded posteriors; does not rerun detection or KF."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import numpy as np
from lidar_evaluate import matches, truth_at
from sa_srm_mpc_ros.lidar_scene_policy import StaticClassifier


def evaluate(rows):
    truth = defaultdict(list); odom = []
    for row in rows:
        if row['type'] == 'truth' and row.get('frame') == 'world':
            truth[row['id']].append((row['stamp'], row['position']))
        elif row['type'] == 'odom': odom.append(row)
    indexed = {}
    for name, values in truth.items():
        values.sort(key=lambda x:x[0]); ts = np.asarray([v[0] for v in values]); keep = np.r_[True, np.diff(ts)>0]
        indexed[name] = (ts[keep], np.asarray([v[1] for v in values])[keep])
    moving = [x for x in odom if np.linalg.norm(x['velocity']) > .025]
    if not moving: raise ValueError('no measured motion')
    start, end = min(x['stamp'] for x in moving), max(x['stamp'] for x in moving)
    classifier = StaticClassifier(); counts = defaultdict(Counter); radius = defaultdict(list)
    for scene in rows:
        if scene['type'] != 'scene': continue
        if not scene.get('valid'):
            classifier.reset(); continue
        allobs = scene.get('obstacles', []) + scene.get('static_track_estimates', [])
        dynamic, statics = classifier.update(allobs)
        dynamic_ids = {o['id'] for o in dynamic}
        # StaticClassifier outputs static rows in obstacle input order.
        static_ids = [o['id'] for o in allobs if o['id'] not in dynamic_ids]
        static_map = dict(zip(static_ids, statics))
        if not start <= scene['stamp'] <= end: continue
        names, states = [], []
        for name, values in indexed.items():
            state = truth_at(values, scene['stamp'])
            if state is not None: names.append(name); states.append(state)
        for i,j in matches(states, [x['mean'] for x in allobs], .6):
            obs = allobs[j]; label = 'dynamic' if obs['id'] in dynamic_ids else 'static'
            counts[names[i]][label] += 1
            if scene['stamp'] >= start+3: counts[names[i]]['after3_'+label] += 1
            if label == 'static': radius[names[i]].append(static_map[obs['id']][2])
    return {'motion_start': start, 'motion_end': end,
            'classification': {k:dict(v) for k,v in counts.items()},
            'static_effective_radius': {k:{'samples':len(v), 'mean_m':float(np.mean(v)), 'max_m':float(np.max(v))} for k,v in radius.items()},
            'limitations':['posteriors were recorded under the previous classifier; this only replays classification',
                           'truth association uses nearest positions and a 0.6 m gate',
                           'unmatched or unobserved obstacles are absent from classification counts',
                           'static truth is stamped at model-state receipt']}


def main():
    p=argparse.ArgumentParser();p.add_argument('input');p.add_argument('--output',required=True);a=p.parse_args()
    result=evaluate([json.loads(x) for x in Path(a.input).read_text().splitlines()])
    Path(a.output).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
