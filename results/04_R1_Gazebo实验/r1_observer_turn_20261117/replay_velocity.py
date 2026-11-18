"""Compare interval-average position velocity to P3D world-velocity projections."""
from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sources={'recent90':ROOT/'results/r1_boundary_braking_20261117/turn90',
         'old90':ROOT/'results/r1_state_timing_20261117/round3_turn90',
         'old180':ROOT/'results/r1_state_timing_20261117/round3_turn180'}

def run(path):
    rows=list(csv.DictReader((path/'odom.csv').open()))
    counts=Counter(); diff_values=[]; direct_values=[]; mismatch=[]; samples=[]
    for a,b in zip(rows,rows[1:]):
        dt=float(b['stamp'])-float(a['stamp'])
        if not 0 < dt <= .2:
            counts['bad_dt']+=1;continue
        yaw=float(b['yaw']); ca,sa=math.cos(yaw),math.sin(yaw)
        diff=(ca*(float(b['x'])-float(a['x']))+sa*(float(b['y'])-float(a['y'])))/dt
        direct=ca*float(b['vx'])+sa*float(b['vy'])
        avg=ca*(float(a['vx'])+float(b['vx']))/2+sa*(float(a['vy'])+float(b['vy']))/2
        d=diff < -.0005; v=direct < -.0005; t=avg < -.0005
        counts['samples']+=1;counts['diff_reverse']+=d;counts['direct_reverse']+=v
        counts['both_reverse']+=d and v;counts['diff_only']+=d and not v
        counts['interval_twist_reverse']+=t;counts['both_interval_reverse']+=d and t
        counts['near_zero_diff']+= -.0005 <= diff < 0
        diff_values.append(diff);direct_values.append(direct);mismatch.append(diff-avg)
        if d:
            samples.append({'stamp':float(b['stamp']),'difference':diff,'direct':direct,'interval_twist':avg,
                            'omega':float(b['omega'])})
    return {'counts':dict(counts),'difference_min':min(diff_values),'direct_min':min(direct_values),
            'difference_vs_avg_twist_abs_p95':float(np.percentile(np.abs(mismatch),95)),
            'reverse_samples':samples,
            'note':'Difference is an interval average; instantaneous velocity and endpoint trapezoid are not identical time quantities.'}
if __name__=='__main__':
    result={k:run(v) for k,v in sources.items()}
    Path(__file__).with_name('velocity_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    for k,v in result.items(): print(k,v['counts'],'min diff',v['difference_min'],'min direct',v['direct_min'])
