import numpy as np
from scipy.optimize import Bounds
from integration.evaluation import CycleProblem
from integration.settings import load_config
from integration.slack_elimination import SlackElimination
from integration.solver import IntegratedSolver


def test_reduced_objective_and_constraint_derivatives_match_finite_differences():
    cfg=load_config();n=cfg['model']['horizon']
    # Include both active/inactive static and dynamic slacks.
    solver=IntegratedSolver(cfg)
    pred={'mean_states':np.tile([.7,.3,0.,0.],(n,1)), 'cov_states':np.tile(np.eye(4)*.001,(n,1,1))}
    ctx=solver.prepare_context([pred],np.random.default_rng(3))
    p=CycleProblem([0.,0.,.2,.2],[2.,1.],[0.,0.],ctx,cfg,static_obstacles=[[.4,.5,.2],[3.,2.,.3]])
    k=2*n;size=k+(p.no+p.nstatic)*n
    bounds=Bounds(np.r_[np.full(k,-1.5),np.zeros(size-k)],np.r_[np.full(k,1.5),np.full(size-k,.5)])
    e=SlackElimination(p,bounds);u=np.tile([.03,.1],n)
    x=e.expand(u);value=p.evaluate(x)
    assert np.all(value['constraint'] >= -1e-12)
    assert np.all(x[k:] >= 0.)
    grad=value['gradient'] @ e.chain(u)
    jac=e.upper_jac(u)
    numeric=[];numeric_jac=[]
    for i in range(k):
        delta=np.eye(k)[i]*1e-6
        numeric.append((p.evaluate(e.expand(u+delta))['objective']-p.evaluate(e.expand(u-delta))['objective'])/2e-6)
        numeric_jac.append((e.upper_constraint(u+delta)-e.upper_constraint(u-delta))/2e-6)
    np.testing.assert_allclose(grad,numeric,rtol=2e-5,atol=2e-5)
    np.testing.assert_allclose(jac,np.array(numeric_jac).T,rtol=2e-5,atol=2e-6)
    # Finite upper feasibility has exactly the original interpretation.
    np.testing.assert_array_equal(e.upper_constraint(u)>=0.,x[k:]<=bounds.ub[k:])
