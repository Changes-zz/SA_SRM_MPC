"""Pre-registered cold and same-seed warm comparisons on identical inputs."""
import json, math, time
from pathlib import Path
import numpy as np
from mpc.mpc_solver import MPCSolver
from mpc.analytic_solver import AnalyticMPCSolver
from settings import Config

cfg=Config.load(); root=Path(__file__).resolve().parents[1]
cases=[('straight',[0,0,0,0],[.2,0],[0,0]),('turn90',[0,0,math.pi/2,0],[.2,0],[0,0]),
       ('turn180',[0,0,math.pi,0],[.2,0],[0,0]),('near',[.15,0,0,0],[.2,0],[0,0]),
       ('offset',[.3,-.2,.6,.3],[2.,1.],[.1,-.1]),('moving',[0,0,-.8,.7],[2.,0.],[-.2,.3])]
rows=[]; failures=[]
for name,s,g,p in cases:
    # Produce one feasible last accepted plan for a common warm-start seed.
    warm_plan=MPCSolver(cfg).solve(s,g,p)
    for mode in ('cold','warm'):
        for repeat in range(3):
            base,fast=MPCSolver(cfg),AnalyticMPCSolver(cfg)
            if mode=='warm':
                base._last_controls=warm_plan.controls.copy();fast._last_controls=warm_plan.controls.copy()
            before=time.perf_counter(); old=base.solve(s,g,p); old_wall=time.perf_counter()-before
            before=time.perf_counter(); new=fast.solve(s,g,p); new_wall=time.perf_counter()-before
            delta=np.abs(old.predicted_states-new.predicted_states)
            row={'case':name,'mode':mode,'repeat':repeat,'old_s':old.solve_seconds,'new_s':new.solve_seconds,
                 'old_wall_s':old_wall,'new_wall_s':new_wall,'old_accepted':old.accepted,'new_accepted':new.accepted,
                 'old_obj':old.objective,'new_obj':new.objective,'old_violation':old.constraint_violation,'new_violation':new.constraint_violation,
                 'first_control_abs':np.abs(old.controls[0]-new.controls[0]).tolist(),
                 'trajectory_max':np.max(delta,axis=0).tolist(),'old_iterations':old.iterations,'new_iterations':new.iterations,
                 'new_nfev':new.nfev,'new_njev':new.njev,'old_warm':old.warm_started,'new_warm':new.warm_started}
            rows.append(row)
            if old.accepted and not new.accepted:failures.append((name,mode,'success'))
            if new.constraint_violation > cfg.solver['constraint_tolerance']:failures.append((name,mode,'constraint'))
            if abs(old.objective-new.objective)>1e-5+1e-4*abs(old.objective):failures.append((name,mode,'objective'))
            if np.any(np.abs(old.controls[0]-new.controls[0])>np.array([.02,.03])):failures.append((name,mode,'first_control'))
            if np.any(np.linalg.norm((old.predicted_states-new.predicted_states)[:,:2],axis=1)>.04) or np.max(delta[:,2])>.08 or np.max(delta[:,3])>.03:
                failures.append((name,mode,'predictions'))
summary={}
for name,*_ in cases:
    a=[r['old_s'] for r in rows if r['case']==name]; b=[r['new_s'] for r in rows if r['case']==name]
    summary[name]={'old_mean':float(np.mean(a)),'new_mean':float(np.mean(b)),'new_p95':float(np.percentile(b,95)),
                   'reduction':float(1-np.mean(b)/np.mean(a))}
    if np.mean(b)>np.mean(a):failures.append((name,'both','performance_regression'))
a=np.array([r['old_s'] for r in rows]); b=np.array([r['new_s'] for r in rows])
if np.mean(b)>.8*np.mean(a):failures.append(('all','both','insufficient_speedup'))
report={'rows':rows,'summary':summary,'old_mean':float(a.mean()),'new_mean':float(b.mean()),
        'old_p95':float(np.percentile(a,95)),'new_p95':float(np.percentile(b,95)),
        'new_p99':float(np.percentile(b,99)),'failures':failures}
(root/'candidate').mkdir(exist_ok=True)
(root/'candidate'/'fixed_comparison.json').write_text(json.dumps(report,indent=2))
print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
