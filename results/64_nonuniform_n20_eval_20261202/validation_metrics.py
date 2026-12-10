"""Save measured errors behind the pre-simulation mathematical assertions."""
from pathlib import Path
import importlib.util,sys,copy,json
import numpy as np
from scipy.optimize._numdiff import approx_derivative
from prepare import OUT,ROOT,SRC,PROFILES,save
sys.path.insert(0,str(SRC))
spec=importlib.util.spec_from_file_location('nonuniform_test_cases',OUT/'tests/test_nonuniform_grid.py');test=importlib.util.module_from_spec(spec);spec.loader.exec_module(test)
from integration.evaluation import rollout_sensitivities
from mpc.robot_dynamics import step_schedule,rollout
from sa_srm_mpc_ros.srm_shadow import align_prediction
checks=[]
for profile in list(PROFILES)[1:]:
 for condensed in (False,True):
  cfg,p,x,u=test.inputs(profile,condensed);h=step_schedule(cfg['base'].model)
  state,sensitivity=rollout_sensitivities(p.state,u,h)
  numeric=approx_derivative(lambda z:rollout(p.state,z.reshape(20,2),h).ravel(),u.ravel(),method='3-point',abs_step=1e-6)
  value=p.evaluate(x)
  gradient=approx_derivative(lambda z:p.evaluate(z)['objective'],x,method='3-point',abs_step=1e-6).ravel()
  constraint=approx_derivative(lambda z:p.evaluate(z)['constraint'],x,method='3-point',abs_step=1e-6)
  row=dict(profile=profile,condensed=condensed,rollout_jac_max_abs=float(np.abs(sensitivity.reshape(84,40)-numeric).max()),
   objective_gradient_max_abs=float(np.abs(value['gradient']-gradient).max()),constraint_jac_max_abs=float(np.abs(value['constraint_jac']-constraint).max()))
  assert max(row[k] for k in ('rollout_jac_max_abs','objective_gradient_max_abs','constraint_jac_max_abs'))<1e-5
  checks.append(row)
uniform=[]
for condensed in (False,True):
 cfg,p,x,u=test.inputs('uniform_2.0s',condensed)
 ref=test.REF_EVAL.CycleProblem(p.state,p.goal,p.previous,p.context,cfg,static_obstacles=p.static_obstacles,condense_static=condensed,condense_dynamic=condensed)
 if condensed:ref.configure_dynamic_floor(np.full((1,20),.3));ref.configure_static_floor(np.full((2,20),.2),.02)
 got=p.evaluate(x);expected=ref.evaluate(x)
 errors={k:float(np.max(np.abs(np.asarray(got[k])-np.asarray(expected[k])))) for k in ('objective','gradient','states','controls','slack','static_slack','losses','risks','constraint','constraint_jac')}
 assert max(errors.values())<=1e-12
 uniform.append(dict(condensed=condensed,max_abs_errors=errors))
cv=[]
for profile in list(PROFILES)[1:]:
 cfg=test.cfg(profile)
 posterior=dict(stamp=1.,valid_until=1.3,valid=True,frame='world',forecast_dt=.1,acceleration_std=.4,
   mean=[1.,2.,-.2,.1],covariance=np.diag([.01,.02,.03,.04]).tolist())
 got=align_prediction(posterior,1.037,cfg,.4)
 original=test.original('sa_srm_mpc_ros/sa_srm_mpc_ros/srm_shadow.py','original_shadow_check')
 fine=copy.deepcopy(cfg);fine['model']['horizon']=34;fine['model'].pop('dt_schedule',None)
 expected=original.align_prediction(posterior,1.037,fine,.4)
 idx=np.rint(np.cumsum(step_schedule(cfg['base'].model))/.1).astype(int)-1
 errors={k:float(np.abs(got[k]-expected[k][idx]).max()) for k in ('mean_states','cov_states')}
 assert max(errors.values())<=1e-12
 cv.append(dict(profile=profile,max_abs_errors=errors))
save(OUT/'mathematical_validation.json',dict(gradient_checks=checks,uniform_equivalence=uniform,cv_equivalence=cv,
 prescribed_bounds=dict(gradient=1e-5,uniform=1e-12,cv=1e-12),passed=True))
print('Saved quantified mathematical validation errors')
