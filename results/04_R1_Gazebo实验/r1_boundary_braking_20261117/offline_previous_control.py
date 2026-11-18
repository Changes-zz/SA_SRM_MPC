"""Compare SLSQP on recorded states with observed and tick-aligned previous input."""
import bisect
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from settings import Config
from mpc.analytic_solver import AnalyticMPCSolver

events=[json.loads(line) for line in (ROOT/'results/r1_schedule_20261117/straight_02/controller.jsonl').open()]
states={r['stamp']:r for r in events if r['event']=='state'}
ticks=[r for r in events if r['event']=='tick']
times=[r['steady'] for r in ticks]
requests=[r for r in events if r['event']=='request' and r['state_stamp'] in states]
solver=AnalyticMPCSolver(Config.load(ROOT/'config.yaml'))
out=[]
for target in (.10,.14,.18,.20,.22):
    req=min(requests,key=lambda r:abs(states[r['state_stamp']]['x']-target))
    state=states[req['state_stamp']]; idx=bisect.bisect_right(times,req['steady'])-1
    a,b=ticks[idx-1],ticks[idx]
    dt=b['ros']-a['ros']
    aligned=((b['v']-a['v'])/dt,b['omega'])
    current=req['previous']
    vector=(state['x'],state['y'],state['yaw'],state['v'])
    old=solver.solve(vector,req['goal'],current)
    new=solver.solve(vector,req['goal'],aligned)
    out.append(dict(x=state['x'],v=state['v'],previous_recorded=current,
                    previous_tick_interval=aligned,first_accel_recorded=float(old.controls[0,0]),
                    first_accel_tick_aligned=float(new.controls[0,0]),
                    both_accepted=old.accepted and new.accepted))
path=Path(__file__).with_name('offline_previous_control.json')
path.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
