import json
from pathlib import Path
import numpy as np
from mpc.analytic_solver import Stage1Evaluation
from mpc.constraints import velocity_constraint
from mpc.mpc_objective import objective
from settings import Config

cfg=Config.load();out=Path(__file__).resolve().parents[1]/'candidate'; rows=[];h=1e-6
for seed in range(24):
    rng=np.random.default_rng(seed);s=np.r_[rng.uniform(-3,3,2),rng.uniform(-4,4),(0.,1.,rng.uniform(0,1))[seed%3]]
    g=rng.uniform(-3,3,2);prev=rng.uniform(-.5,.5,2);u=rng.uniform(-1,1,(20,2))
    if seed%2==0:u[0]=[1-1e-8,-1.5+1e-8]
    x=u.ravel();p=Stage1Evaluation(s,g,prev,cfg);analytic=p.jac(x);con=velocity_constraint(s,cfg);gn=[];jn=[]
    for i in range(len(x)):
        d=np.zeros_like(x);d[i]=h
        gn.append((objective(x+d,s,g,prev,cfg)-objective(x-d,s,g,prev,cfg))/(2*h))
        jn.append(((s[3]+con.A@(x+d))-(s[3]+con.A@(x-d)))/(2*h))
    gerr=np.abs(analytic-np.array(gn));jerr=np.abs(con.A-np.array(jn).T)
    rows.append(dict(seed=seed,gradient_max_abs=float(gerr.max()),constraint_jac_max_abs=float(jerr.max()),
                     gradient_pass=bool(np.allclose(analytic,gn,atol=1e-6,rtol=1e-5)),
                     jacobian_pass=bool(np.allclose(con.A,np.array(jn).T,atol=1e-6,rtol=1e-5))))
report={'step':h,'samples':rows,'max_gradient_abs':max(x['gradient_max_abs'] for x in rows),
        'max_jacobian_abs':max(x['constraint_jac_max_abs'] for x in rows),'pass':all(x['gradient_pass'] and x['jacobian_pass'] for x in rows)}
(out/'derivative_report.json').write_text(json.dumps(report,indent=2)); print(json.dumps({k:v for k,v in report.items() if k!='samples'}))
