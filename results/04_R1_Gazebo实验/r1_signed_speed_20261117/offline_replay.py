"""Test feasible recovery on recorded Gazebo world-velocity measurements."""
import csv
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from settings import Config
from mpc.analytic_solver import AnalyticMPCSolver

cfg=Config.load(ROOT/'config.yaml')
out={}
for name in ('turn90','turn180'):
    source=ROOT/'results/r1_observer_turn_20261117'/name/'odom.csv'
    rows=list(csv.DictReader(source.open()))
    negative=[]
    for r in rows:
        yaw=float(r['yaw'])
        v=math.cos(yaw)*float(r['vx'])+math.sin(yaw)*float(r['vy'])
        if v<0:
            negative.append((r,v))
    selected=[negative[i] for i in np.linspace(0,len(negative)-1,min(25,len(negative)),dtype=int)]
    cases=[]
    for row,v in selected:
        state=[float(row['x']),float(row['y']),float(row['yaw']),v]
        try:
            z=AnalyticMPCSolver(cfg).solve(state,[.5,0.],[0.,0.],allow_negative_initial=True)
            cases.append(dict(stamp=float(row['stamp']),initial_v=v,accepted=z.accepted,
                              first_a=float(z.controls[0,0]),min_future_v=float(np.min(z.predicted_states[1:,3])),
                              max_abs_a=float(np.max(np.abs(z.controls[:,0]))),elapsed_ms=z.solve_seconds*1000))
        except ValueError as e:
            cases.append(dict(stamp=float(row['stamp']),initial_v=v,accepted=False,error=str(e)))
    out[name]=dict(samples=len(rows),negative_count=len(negative),infeasible_count=sum(v<-.1-1e-12 for _,v in negative),
                   selected=len(cases),accepted=sum(c['accepted'] for c in cases),cases=cases)
Path(__file__).with_name('offline_replay.json').write_text(json.dumps(out,indent=2)+'\n')
for n,r in out.items():print(n,{k:v for k,v in r.items() if k!='cases'})
