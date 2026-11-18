"""Offline repeat of the unmodified Stage 1 solver; no ROS or robot commands."""
import json, math, time
from pathlib import Path
from mpc.mpc_solver import MPCSolver
from settings import Config

root=Path(__file__).resolve().parents[2]
cfg=Config.load(root/'config.yaml')
cases=[('exact_straight',[0.,0.,0.,0.],[.2,0.]),
       ('observed_small_offset',[.00072,-.00022,.00087,.00008],[.2,0.]),
       ('turn_90',[0.,0.,math.pi/2,0.],[.2,0.]),
       ('turn_180',[0.,0.,math.pi,0.],[.2,0.]),
       ('near_target',[.15,0.,0.,0.],[.2,0.])]
rows=[]
for name,state,goal in cases:
    for trial in range(3):
        start=time.perf_counter()
        res=MPCSolver(cfg).solve(state,goal,[0.,0.])
        rows.append({'case':name,'trial':trial,'solver_s':res.solve_seconds,'total_s':time.perf_counter()-start,
                     'success':res.solver_success,'accepted':res.accepted,'iterations':res.iterations})
(root/'results/r1_20261113/offline_benchmark.json').write_text(json.dumps(rows,indent=2))
for r in rows:print(r)
