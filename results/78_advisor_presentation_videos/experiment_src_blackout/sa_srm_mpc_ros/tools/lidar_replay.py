#!/usr/bin/env python3
"""Replay scan-stamped circles; report missing targets separately from NEES."""
import argparse
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from lidar_evaluate import truth_at, matches
from sa_srm_mpc_ros.lidar_tracks import LidarTracks


def replay(rows):
    truth = defaultdict(list)
    for row in rows:
        if row['type'] == 'truth' and row.get('frame') == 'world': truth[row['id']].append((row['stamp'], row['position']))
    indexed = {}
    for ident, values in truth.items():
        values.sort(key=lambda x:x[0]); stamps = np.array([v[0] for v in values]); keep = np.r_[True, np.diff(stamps)>0]
        indexed[ident] = (stamps[keep], np.array([v[1] for v in values])[keep])
    tracker = LidarTracks(measurement_std=.08, acceleration_std=.4, max_coast_age=.7)
    samples = expected = covered = missing = coasting = observed = resets = 0
    scores = []
    for row in rows:
        if row['type'] != 'raw': continue
        stamp = row['stamp']
        try:
            scene = tracker.update(stamp, [(x,y,max(r,tr)) for x,y,r,tr in row['circles']])
        except ValueError:
            resets += 1; tracker.reset(); continue
        truth_states = []
        for values in indexed.values():
            state = truth_at(values, stamp)
            if state is not None and .4 <= np.linalg.norm(state[:2]-row['sensor_world']) <= 8.:
                truth_states.append(state)
        obstacles = scene['obstacles']; pairs = matches(truth_states, [o['mean'] for o in obstacles], .6)
        expected += len(truth_states); missing += len(truth_states)-len(pairs)
        for i,j in pairs:
            o=obstacles[j]; err=np.asarray(o['mean'])-truth_states[i]; cov=np.asarray(o['covariance'])
            try: score=float(err @ np.linalg.solve(cov,err))
            except np.linalg.LinAlgError: continue
            if np.isfinite(score) and score >= 0:
                samples += 1; scores.append(score); covered += int(score <= chi2.ppf(.95,4))
                if o['status']=='coasting': coasting += 1
                else: observed += 1
    return {'expected_target_frames':expected,'matched_samples':samples,'missing_target_frames':missing,
            'observed_samples':observed,'coasting_samples':coasting,'resets':resets,
            'nees_mean_matched':float(np.mean(scores)) if scores else None,
            'nees_95_coverage_matched':covered/samples if samples else None,
            'nees_95_coverage_all_expected_missing_as_failure':covered/expected if expected else None,
            'limitations':'Offline replay uses recorded circles only; missing targets do not have a computable NEES and count as failures in the all-expected metric. UID hints and segments are not replayed.'}


def main():
    p=argparse.ArgumentParser(); p.add_argument('input'); p.add_argument('--output',required=True); a=p.parse_args()
    rows=[json.loads(x) for x in Path(a.input).read_text().splitlines()]; result=replay(rows)
    Path(a.output).write_text(json.dumps(result,indent=2)+'\n'); print(json.dumps(result,indent=2))


if __name__=='__main__': main()
