"""Compare independently evolved cold-then-warm offline Stage 1 trajectories."""
import json,math,time
from pathlib import Path
import numpy as np
from settings import Config
from mpc.mpc_solver import MPCSolver
from mpc.analytic_solver import AnalyticMPCSolver
from mpc.robot_dynamics import step
from environment.simulation import goal_reached

cfg=Config.load();out=Path(__file__).resolve().parents[1]/'candidate';out.mkdir(exist_ok=True)
cases=[('straight',[0,0,0,0],[1,0]),('turn90',[0,0,math.pi/2,0],[1,0]),
       ('turn180',[0,0,math.pi,0],[1,0]),('near_moving',[0,0,0,.5],[0,0])]
def run(cls, initial, goal):
    state=np.array(initial,dtype=float); prev=np.zeros(2); solver=cls(cfg)
    states=[state.copy()];controls=[];dur=[];failure=0;max_v=0
    for i in range(cfg.simulation['max_steps']):
        if goal_reached(state,goal,cfg.simulation['position_tolerance'],cfg.simulation['speed_tolerance']):break
        r=solver.solve(state,goal,prev)
        failure += not r.accepted; max_v=max(max_v,r.constraint_violation)
        u=r.controls[0].copy();state=step(state,u,cfg.model['dt']);prev=u
        states.append(state.copy());controls.append(u);dur.append(r.solve_seconds)
    return {'states':np.array(states),'controls':np.array(controls),'times':np.array(dur),
            'failures':failure,'violation':max_v,'reached':goal_reached(state,goal,cfg.simulation['position_tolerance'],cfg.simulation['speed_tolerance'])}
rows=[]
for name,initial,goal in cases:
    a=run(MPCSolver,initial,goal);b=run(AnalyticMPCSolver,initial,goal)
    n=min(len(a['states']),len(b['states']));diff=np.abs(a['states'][:n]-b['states'][:n])
    maxxy=float(np.linalg.norm(diff[:,:2],axis=1).max())
    row={'case':name,'old_reached':a['reached'],'new_reached':b['reached'],'old_steps':len(a['controls']),
         'new_steps':len(b['controls']),'old_failures':a['failures'],'new_failures':b['failures'],
         'old_violation':a['violation'],'new_violation':b['violation'],
         'max_xy_difference':maxxy,'max_yaw_difference':float(diff[:,2].max()),'max_speed_difference':float(diff[:,3].max()),
         'old_final_distance':float(np.linalg.norm(a['states'][-1,:2]-goal)),'new_final_distance':float(np.linalg.norm(b['states'][-1,:2]-goal)),
         'old_mean_s':float(a['times'].mean()),'new_mean_s':float(b['times'].mean())}
    row['pass']=(row['old_reached'] and row['new_reached'] and row['old_failures']==row['new_failures']==0 and
                 max(row['old_violation'],row['new_violation'])<=1e-7 and maxxy<=.10 and
                 row['max_yaw_difference']<=.15 and row['max_speed_difference']<=.10 and
                 abs(row['old_steps']-row['new_steps'])<=5)
    np.savez_compressed(out/f'closed_{name}.npz',old_states=a['states'],new_states=b['states'],old_controls=a['controls'],new_controls=b['controls'])
    rows.append(row);print(json.dumps(row),flush=True)
(out/'closed_comparison.json').write_text(json.dumps(rows,indent=2))
