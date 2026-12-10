"""Independent per-frame dynamics/cost identities and fixed-base CV endpoint check."""
from pathlib import Path
import json,sys,math
import numpy as np
import yaml
from prepare import OUT,ROOT,PROFILES,save
# Use protected formulas as independent reference; never import experimental evaluation.
sys.path.insert(0,str(ROOT))
from mpc.mpc_objective import goal_cost,control_cost
from prediction.kalman_filter import transition_matrix,acceleration_process_covariance
from risk.adaptive_theta import compute_prediction_uncertainty,adaptive_theta
TOL=dict(total_identity=1e-8,weighted_risk=1e-8,slack_split=1e-8,goal_recalculation=1e-6,control_recalculation=1e-6,
        trajectory_dynamics=1e-10,prefix_controls=1e-10,cv_sigma_end=1e-12,theta_end=1e-12)
def audit():
 reports=[];all_errors=[]
 for d in sorted((OUT/'nominal').glob('*/*_01')):
  if not (d/'summary.json').exists():continue
  cfg=yaml.safe_load((d/'mpc_config.yaml').read_text());integ=yaml.safe_load((d/'mpc_integration_config.yaml').read_text())
  h=np.asarray(cfg['model']['dt_schedule']);events=[json.loads(s) for s in (d/'controller.jsonl').read_text().splitlines()]
  req={r['plan_id']:r for r in events if r['event']=='request'};results=[r for r in events if r['event']=='result']
  maximum=dict.fromkeys(TOL,0.);bad=[];checked=0
  for r in results:
   q=req[r['plan_id']];states=np.asarray(r.get('predicted',()),dtype=float)
   if states.shape!=(21,4) or not r.get('costs'):
    bad.append(dict(plan_id=r['plan_id'],error='missing full prediction or costs',status=r.get('status')));continue
   try:
    u=np.diff(states[:,[3,2]],axis=0)/h[:,None]
    prefix=np.asarray(r['controls']);costs=r['costs']
    expected=np.empty_like(states);expected[0]=q['state']
    for k in range(20):
     x,y,psi,v=expected[k];a,omega=u[k]
     expected[k+1]=[x+v*np.cos(psi)*h[k],y+v*np.sin(psi)*h[k],psi+omega*h[k],v+a*h[k]]
    jg=goal_cost(states,q['goal'],cfg['cost']['goal_weight'])
    jc=control_cost(u,q['previous'],cfg['cost']['control_diagonal'],cfg['cost']['change_diagonal'])
    errors=dict(total_identity=abs(sum(costs[k] for k in ('goal','control','risk','slack'))-costs['total']),
     weighted_risk=abs(integ['risk']['weight']*r['risk_cost']-costs['risk']),
     slack_split=abs(r['dynamic_slack_cost']+r['static_slack_cost']-costs['slack']),
     goal_recalculation=abs(jg-costs['goal']),control_recalculation=abs(jc-costs['control']),
     trajectory_dynamics=float(np.max(np.abs(states-expected))),
     prefix_controls=float(np.max(np.abs(u[:len(prefix)]-prefix))),cv_sigma_end=0.,theta_end=0.)
    for i,o in enumerate(q['obstacles']):
     assert o['forecast_dt']==.1
     covariance=np.array(o['covariance']);elapsed=q['state_stamp']-o['stamp']
     if elapsed>0:
      a=transition_matrix(elapsed);covariance=a@covariance@a.T+acceleration_process_covariance(elapsed,o['acceleration_std'])
     a=transition_matrix(.1);noise=acceleration_process_covariance(.1,o['acceleration_std'])
     # Independently use a fine 0.10 grid up to the last physical time.
     for _ in range(int(round(float(h.sum())/.1))):
      covariance=a@covariance@a.T+noise;covariance=(covariance+covariance.T)/2
     sigma=float(np.sqrt(np.linalg.eigvalsh(covariance[:2,:2])[-1]));theta=float(adaptive_theta([sigma],**{k:integ['risk'][k] for k in ('theta_min','theta_max','sigma_ref')})[0])
     errors['cv_sigma_end']=max(errors['cv_sigma_end'],abs(sigma-r['sigma_end'][i]))
     errors['theta_end']=max(errors['theta_end'],abs(theta-r['theta_end'][i]))
    for key,value in errors.items():
     maximum[key]=max(maximum[key],value)
     if not math.isfinite(value) or value>TOL[key]:bad.append(dict(plan_id=r['plan_id'],check=key,error=value))
    checked+=1
   except (KeyError,ValueError,IndexError,TypeError) as exc:bad.append(dict(plan_id=r['plan_id'],error=str(exc)))
  report=dict(trial=str(d.relative_to(OUT)),result_frames=len(results),checked_frames=checked,maximum_errors=maximum,errors=bad,passed=not bad)
  reports.append(report);all_errors.extend(bad)
 output=dict(trials=len(reports),result_frames=sum(r['result_frames'] for r in reports),checked_frames=sum(r['checked_frames'] for r in reports),
  tolerances=TOL,passed=not all_errors,reports=reports)
 save(OUT/'cost_recomputation.json',output)
 print('Cost/CV audit',output['checked_frames'],'frames; errors',len(all_errors))
 return output
if __name__=='__main__':
 result=audit();sys.exit(0 if result['passed'] else 1)
