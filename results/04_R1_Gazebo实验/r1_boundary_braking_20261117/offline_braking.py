"""Correlate existing recorded 20 Hz control, state and 30 Hz odometry."""
import bisect
import csv
import json
import math
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent
SOURCE = OUT.parent / 'r1_schedule_20261117/straight_02'
odom = list(csv.DictReader((SOURCE/'odom.csv').open()))
trace = [json.loads(s) for s in (SOURCE/'controller.jsonl').open()]
states = [r for r in trace if r['event'] == 'state']
stamps = [r['ros'] for r in states]
results = {r['plan_id']:r for r in trace if r['event']=='result' and r['accepted']}
rows = []
for tick in (r for r in trace if r['event']=='tick' and r.get('plan_id') in results):
    k = bisect.bisect_right(stamps, tick['ros'])-1
    if k < 0:
        continue
    state = states[k]
    if not .1 <= state['x'] <= .245:
        continue
    plan = results[tick['plan_id']]
    prediction = plan.get('predicted', [])
    rows.append(dict(ros=tick['ros'], x=state['x'], position_error=.2-state['x'],
                     state_v=state['v'], a=tick['a'], cmd_v=tick['v'],
                     plan_id=tick['plan_id'], state_stamp=plan['state_stamp'],
                     predicted_x_1=prediction[1][0] if len(prediction)>1 else None,
                     predicted_v_1=prediction[1][3] if len(prediction)>1 else None))
with (OUT/'near_goal.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

samples=[]
for a,b in zip(odom,odom[1:]):
    ta,tb=float(a['stamp']),float(b['stamp']);dt=tb-ta
    if not 0<dt<=.05: continue
    def forward(r):
        yaw=float(r['yaw']);return math.cos(yaw)*float(r['vx'])+math.sin(yaw)*float(r['vy'])
    va,vb=forward(a),forward(b)
    if .1<=float(b['x'])<=.25:
        samples.append((tb,float(b['x']),va,vb,(vb-va)/dt))

indices=[min(range(len(rows)),key=lambda i:abs(rows[i]['x']-x)) for x in (.1,.14,.18,.2,.22,.24)]
report={'target_samples':[rows[i] for i in indices],
        'negative_acceleration_ticks':sum(r['a'] < -1e-5 for r in rows),
        'positive_acceleration_ticks':sum(r['a'] > 1e-5 for r in rows),
        'ticks':len(rows),
        'actual_odom_finite_difference_accel_mps2':{'min':min(x[4] for x in samples),
          'p05':float(np.percentile([x[4] for x in samples],5)),
          'median':float(np.median([x[4] for x in samples]))},
        'note':'Instantaneous differences are observational and include physics noise; not a calibrated maximum braking test.'}
(OUT/'offline_braking.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
