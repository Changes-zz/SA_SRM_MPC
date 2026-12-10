#!/usr/bin/env python3
"""Replay single-target raw scan data and compare KF consistency on held-out time."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from lidar_evaluate import truth_at, matches
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking


def replay(rows, name, std, accel):
    values = sorted((r['stamp'], r['position']) for r in rows if r['type']=='truth' and r['id']==name and r.get('frame')=='world')
    times = np.array([v[0] for v in values])
    if len(times)<2: raise ValueError('not enough truth')
    keep = np.r_[True, np.diff(times)>0]
    samples = (times[keep], np.asarray([v[1] for v in values])[keep])
    tracker = ObstacleTracking(measurement_std=std, acceleration_std=accel, max_gap=.3)
    out = []
    for row in sorted((r for r in rows if r['type']=='raw'), key=lambda r:r['stamp']):
        t = row['stamp']; truth = truth_at(samples, t)
        if truth is None: continue
        pairs = matches([truth], row['circles'], .6)
        if not pairs: continue
        observation = row['circles'][pairs[0][1]][:2]
        result = tracker.step(t, observation)
        if result is None: continue
        mean, cov, _ = result
        err = mean-truth
        try: score = float(err @ np.linalg.solve(cov, err))
        except np.linalg.LinAlgError: continue
        if np.isfinite(score): out.append((t, score, float(np.linalg.norm(err[:2]))))
    return np.asarray(out)


def main():
    p=argparse.ArgumentParser(); p.add_argument('input'); p.add_argument('--output',required=True); p.add_argument('--name',default='r3_a'); args=p.parse_args()
    rows=[json.loads(s) for s in Path(args.input).read_text().splitlines()]
    candidates=[]
    for std in (.04,.06,.08,.10,.15,.20):
        for accel in (.05,.10,.20,.40,.80):
            data=replay(rows,args.name,std,accel)
            if len(data)<40: continue
            # exclude first second so initialization does not flatter coverage
            data=data[data[:,0] >= data[0,0]+1.]
            split=len(data)//2; train,test=data[:split],data[split:]
            def metrics(part):
                return {'samples':len(part), 'nees_mean':float(part[:,1].mean()),
                        'coverage_95':float(np.mean(part[:,1] <= chi2.ppf(.95,4))),
                        'position_rmse_m':float(np.sqrt(np.mean(part[:,2]**2)))}
            candidates.append({'measurement_std':std,'acceleration_std':accel,'train':metrics(train),'test':metrics(test)})
    if not candidates: raise RuntimeError('insufficient samples')
    candidates.sort(key=lambda c: (c['train']['coverage_95']<.95, abs(c['train']['nees_mean']-4.)))
    out={'selected_by_train':candidates[0], 'candidates':candidates,
         'limitations':['single scene and a single realization','time-adjacent NEES samples are correlated',
                        'associations use Gazebo truth and are optimistic',
                        'parameters are candidates only; require independent scenes and fault tests']}
    Path(args.output).write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out['selected_by_train'],indent=2))


if __name__=='__main__': main()
