"""Profile frozen Stage 1 numerical differences; nested times overlap."""
import cProfile, json, math, pstats, time
from pathlib import Path
import numpy as np
import mpc.mpc_solver as solver_mod
import mpc.mpc_objective as obj_mod
from mpc.mpc_solver import MPCSolver
from mpc.robot_dynamics import step
from settings import Config

out=Path(__file__).resolve().parents[1]/'baseline'
cfg=Config.load(); times={}; calls={}; raw_info=[]
def wrap(name, fn):
    def f(*a,**kw):
        start=time.perf_counter()
        try: return fn(*a,**kw)
        finally:
            times[name]=times.get(name,0.)+time.perf_counter()-start
            calls[name]=calls.get(name,0)+1
    return f
for mod, name in [(obj_mod,'goal_cost'),(obj_mod,'control_cost'),(obj_mod,'rollout'),
                  (solver_mod,'objective'),(solver_mod,'input_bounds'),(solver_mod,'velocity_constraint')]:
    setattr(mod,name,wrap(name,getattr(mod,name)))
real_minimize=solver_mod.minimize
def minimize(*args,**kwargs):
    start=time.perf_counter(); result=real_minimize(*args,**kwargs)
    times['SLSQP']=times.get('SLSQP',0)+time.perf_counter()-start
    raw_info.append(dict(nit=int(result.nit),nfev=int(result.nfev),njev=int(result.njev),success=bool(result.success),fun=float(result.fun)))
    return result
solver_mod.minimize=minimize
original_guess=MPCSolver._initial_guess
MPCSolver._initial_guess=wrap('initial_guess',original_guess)
cases=[('straight',[0.,0.,0.,0.],[.2,0.]),('90',[0.,0.,math.pi/2,0.],[.2,0.]),
       ('180',[0.,0.,math.pi,0.],[.2,0.]),('near',[.15,0.,0.,0.],[.2,0.])]
rows=[]
for name,initial,goal in cases:
    for mode in ('cold','warm'):
        solver=MPCSolver(cfg); state=np.array(initial); previous=np.zeros(2)
        for i in range(3):
            if mode=='cold': solver=MPCSolver(cfg);state=np.array(initial);previous=np.zeros(2)
            times.clear();calls.clear();raw_info.clear();start=time.perf_counter()
            result=solver.solve(state,goal,previous); wall=time.perf_counter()-start
            rows.append(dict(case=name,mode=mode,trial=i,warm_started=result.warm_started,total_s=wall,
                reported_s=result.solve_seconds,violation=result.constraint_violation,raw=raw_info[-1],nested_seconds=dict(times),calls=dict(calls)))
            previous=result.controls[0].copy();state=step(state,previous,cfg.model['dt'])
(out/'profile.json').write_text(json.dumps(rows,indent=2))
prof=cProfile.Profile();prof.enable();MPCSolver(cfg).solve([0.,0.,0.,0.],[.2,0.],[0.,0.]);prof.disable()
with (out/'cprofile.txt').open('w') as f:pstats.Stats(prof,stream=f).strip_dirs().sort_stats('cumulative').print_stats(40)
print('cases',len(rows)); print('straight cold',next(x for x in rows if x['case']=='straight' and x['mode']=='cold'))
