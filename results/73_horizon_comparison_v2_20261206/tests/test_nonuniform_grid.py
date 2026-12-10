"""The five mandatory stage-three mathematical gates, before any simulation."""
from pathlib import Path
import copy,importlib.util,json
import numpy as np
import pytest
from scipy.optimize._numdiff import approx_derivative
from integration.settings import load_config
from integration.solver import IntegratedSolver, dynamic_escape_floors, terminal_alignment_seed
from integration.evaluation import CycleProblem,rollout_sensitivities
from mpc.robot_dynamics import step_schedule,shift_indices,shift_warm_start,rollout
from mpc.constraints import project_controls,velocity_constraint
from mpc.mpc_solver import MPCSolver
from sa_srm_mpc_ros.srm_shadow import align_prediction
OUT=Path(__file__).resolve().parents[1];ROOT=OUT.parents[1]

def original(path,name):
 spec=importlib.util.spec_from_file_location(name,ROOT/path);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod
REF_EVAL=original('integration/evaluation.py','reference_evaluation')
REF_DYN=original('mpc/robot_dynamics.py','reference_dynamics')
REF_CON=original('mpc/constraints.py','reference_constraints')

def cfg(profile):return load_config(OUT/'configs'/profile/'integration_config.yaml')

def inputs(profile,condensed):
 c=cfg(profile);c['base'].limits['speed'][1]=.28
 h=step_schedule(c['base'].model);ts=np.cumsum(h)
 pred=[dict(mean_states=np.column_stack((.9-.08*ts,.35+.015*ts,np.full(20,-.08),np.full(20,.015))),
   cov_states=np.tile(np.diag([.002,.002,.004,.004]),(20,1,1)))]
 ctx=IntegratedSolver(c).prepare_context(pred,np.random.default_rng(9))
 p=CycleProblem([0.,0.,.12,.18],[2.,.5],[.01,.02],ctx,c,static_obstacles=[[1.,.9,.2],[2.,-.8,.2]],
   condense_static=condensed,condense_dynamic=condensed)
 if condensed:
  p.configure_dynamic_floor(np.full((1,20),.3));p.configure_static_floor(np.full((2,20),.2),.02)
 u=np.column_stack((np.linspace(.005,.015,20),np.linspace(.04,-.015,20)))
 x=p.pack(u,np.full((1,20),.08),np.full((2,20),.07))
 return c,p,x,u

@pytest.mark.parametrize('profile',['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu'])
@pytest.mark.parametrize('condensed',[False,True])
def test_analytic_objective_and_all_constraint_jacobians(profile,condensed):
 c,p,x,u=inputs(profile,condensed);h=step_schedule(c['base'].model)
 states,jac=rollout_sensitivities(p.state,u,h)
 numeric=approx_derivative(lambda z:rollout(p.state,z.reshape(20,2),h).ravel(),u.ravel(),method='3-point',abs_step=1e-6)
 assert np.max(np.abs(jac.reshape(84,40)-numeric))<1e-5
 v=p.evaluate(x)
 ng=approx_derivative(lambda z:p.evaluate(z)['objective'],x,method='3-point',abs_step=1e-6).ravel()
 nc=approx_derivative(lambda z:p.evaluate(z)['constraint'],x,method='3-point',abs_step=1e-6)
 assert np.max(np.abs(v['gradient']-ng))<1e-5
 assert np.max(np.abs(v['constraint_jac']-nc))<1e-5
 np.testing.assert_allclose(states,rollout(p.state,u,h),atol=1e-12,rtol=0)

@pytest.mark.parametrize('condensed',[False,True])
def test_uniform_grid_matches_58_all_numerical_outputs(condensed):
 c,p,x,u=inputs('T2.0_u010',condensed)
 ref=REF_EVAL.CycleProblem(p.state,p.goal,p.previous,p.context,c,static_obstacles=p.static_obstacles,
   condense_static=condensed,condense_dynamic=condensed)
 if condensed:
  ref.configure_dynamic_floor(np.full((1,20),.3));ref.configure_static_floor(np.full((2,20),.2),.02)
 got=p.evaluate(x);expected=ref.evaluate(x)
 for k in ('objective','gradient','states','controls','slack','static_slack','losses','risks','constraint','constraint_jac'):
  np.testing.assert_allclose(got[k],expected[k],atol=1e-12,rtol=0,err_msg=k)
 np.testing.assert_array_equal(velocity_constraint(p.state,c['base']).A,REF_CON.velocity_constraint(p.state,c['base']).A)
 np.testing.assert_array_equal(project_controls(u,p.state[3],c['base']),REF_CON.project_controls(u,p.state[3],c['base']))
 np.testing.assert_array_equal(rollout(p.state,u,step_schedule(c['base'].model)),REF_DYN.rollout(p.state,u,.1))
 solver=MPCSolver(c['base']);solver._last_controls=u.copy()
 actual,warm=solver._initial_guess(p.state,p.goal)
 np.testing.assert_array_equal(actual,REF_CON.project_controls(np.vstack((u[1:],u[-1])),p.state[3],c['base']));assert warm

@pytest.mark.parametrize('profile',['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu'])
def test_cv_substeps_match_uniform_01_at_same_physical_times(profile):
 c=cfg(profile)
 d=dict(stamp=1.,valid_until=1.3,valid=True,frame='world',forecast_dt=.1,acceleration_std=.4,
    mean=[1.,2.,-.2,.1],covariance=np.diag([.01,.02,.03,.04]).tolist())
 got=align_prediction(d,1.037,c,.4)
 # Use the unmodified 58 alignment implementation at 34 fine steps.
 shadow=original('sa_srm_mpc_ros/sa_srm_mpc_ros/srm_shadow.py','reference_shadow')
 fine=copy.deepcopy(c);fine['model']['horizon']=40;fine['model'].pop('dt_schedule',None)
 expected=shadow.align_prediction(d,1.037,fine,.4)
 indices=np.rint(np.cumsum(step_schedule(c['base'].model))/.1).astype(int)-1
 for k in ('mean_states','cov_states'):
  np.testing.assert_allclose(got[k],expected[k][indices],atol=1e-12,rtol=0)

@pytest.mark.parametrize('profile',['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu'])
def test_speed_projection_warm_mapping_and_time_recovery_envelope(profile):
 c=cfg(profile);base=c['base'];base.limits['speed'][1]=.28;h=step_schedule(base.model)
 u=np.column_stack((np.linspace(-2,2,20),np.linspace(-3,3,20)))
 projected=project_controls(u,.12,base);path=rollout([0,0,.1,.12],projected,h)
 assert path[1:,3].min()>=-1e-12 and path[1:,3].max()<=.28+1e-12
 a=velocity_constraint([0,0,.1,.12],base).A
 np.testing.assert_allclose(a@projected.ravel()+.12,path[1:,3],atol=1e-12,rtol=0)
 assert np.all(h[:3]==.1) and abs(sum(h[:3])-.3)<1e-12
 old=np.column_stack((np.linspace(.001,.020,20),np.linspace(-.02,.02,20)))
 solver=MPCSolver(base);solver._last_controls=old.copy();got,warm=solver._initial_guess(np.array([0,0,0,.1]),np.array([2,0]))
 mid=np.r_[0.,np.cumsum(h[:-1])]+.5*h
 expected=np.column_stack([np.interp(mid+.1,mid,old[:,j]) for j in range(2)])
 np.testing.assert_allclose(got,project_controls(expected,.1,base),atol=1e-12,rtol=0);assert warm
 ramp=mid[:,None]
 np.testing.assert_allclose(shift_warm_start(ramp,base.model)[:,0],np.minimum(mid+.1,mid[-1]),atol=1e-12,rtol=0)
 floors,_=dynamic_escape_floors([.1],[.25],.02,20,h)
 expected=.02+(.25-.02)*np.clip((np.cumsum(h)-.5)/3.5,0,1)
 np.testing.assert_allclose(floors[0],expected,atol=1e-12,rtol=0)
 terminal=terminal_alignment_seed([0,0,.4,.15],[.25,.1],base)
 tp=rollout([0,0,.4,.15],terminal,h);assert tp[1:,3].min()>=-1e-12

@pytest.mark.parametrize('bad',[[.1]*19,[.2]*20,[.1]*3+[0.]*17,[.1]*3+[.15]*17,[.1]*3+[float('nan')]*17])
def test_invalid_grid_is_rejected(bad):
 with pytest.raises(ValueError):step_schedule({'dt':.1,'horizon':20,'dt_schedule':bad})
