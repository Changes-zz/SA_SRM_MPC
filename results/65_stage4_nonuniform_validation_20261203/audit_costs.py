"""Rebuild all five costs from raw inputs, fine CV steps and original scalar risk formulas.
No experimental solver, evaluator or prediction adapter is imported.
"""
from pathlib import Path
import csv,json,math,sys
import numpy as np
import yaml
from scipy.stats import chi2
from prepare import OUT,ROOT,save,SCENES
sys.path.insert(0,str(ROOT))
from mpc.mpc_objective import goal_cost,control_cost
from prediction.kalman_filter import transition_matrix,acceleration_process_covariance
from risk.monte_carlo import prepare_risk_context,FrozenRiskContext,evaluate_candidate
ABS_TOL={'goal':1e-6,'control':1e-6,'risk':1e-8,'slack':1e-5,'total':1e-5,
 'dynamic_slack':1e-5,'static_slack':1e-5,'dynamics':1e-10,'prefix':1e-10,'sigma_end':1e-12,'theta_end':1e-12,'sum_identity':1e-8}

def fine_prediction(o,stamp,h):
 mean=np.array(o['mean'],dtype=float);cov=np.array(o['covariance'],dtype=float);elapsed=stamp-o['stamp'];q=o['acceleration_std']
 assert elapsed>=-1e-12 and o['forecast_dt']==.1
 if elapsed>0:
  a=transition_matrix(elapsed);mean=a@mean;cov=a@cov@a.T+acceleration_process_covariance(elapsed,q)
 a=transition_matrix(.1);noise=acceleration_process_covariance(.1,q);means=[];covs=[]
 for _ in range(int(round(sum(h)/.1))):
  mean=a@mean;cov=a@cov@a.T+noise;cov=(cov+cov.T)/2;means.append(mean.copy());covs.append(cov.copy())
 idx=np.rint(np.cumsum(h)/.1).astype(int)-1
 return dict(mean_states=np.asarray(means)[idx],cov_states=np.asarray(covs)[idx])

def audit(d):
 base=yaml.safe_load((d/'mpc_config.yaml').read_text());cfg=yaml.safe_load((d/'mpc_integration_config.yaml').read_text());h=np.asarray(base['model']['dt_schedule'])
 ev=[json.loads(x) for x in (d/'controller.jsonl').open()];requests={x['plan_id']:x for x in ev if x['event']=='request'};results=[x for x in ev if x['event']=='result']
 rows=[];bad=[];maximum={k:0. for k in ABS_TOL}
 for r in results:
  q=requests[r['plan_id']];key=dict(trial=str(d.relative_to(OUT)),plan_id=r['plan_id'],accepted=r['accepted'],status=r['status'])
  try:
   states=np.asarray(r['predicted']);assert states.shape==(21,4),'missing full trajectory'
   assert 'static_obstacles' in q,'missing logged static inputs'
   u=np.diff(states[:,[3,2]],axis=0)/h[:,None];vel=states[1:,3,None]*np.column_stack((np.cos(states[1:,2]),np.sin(states[1:,2])))
   preds=[fine_prediction(o,q['state_stamp'],h) for o in q['obstacles']]
   risk=cfg['risk'];context=prepare_risk_context(preds,cfg['model']['sample_count'],np.random.default_rng(cfg['simulation']['sampling_seed']+r['plan_id']),
    fixed_theta=risk.get('fixed_theta'),**{k:risk[k] for k in ('theta_min','theta_max','sigma_ref')}) if preds else None
   jr=0.;jd=0.;sigerr=0.;thetaerr=0.
   for i,o in enumerate(q['obstacles']):
    # Original scalar implementation per obstacle/time, with actual fitted radius.
    single=FrozenRiskContext(*(getattr(context,k)[i:i+1] for k in ('mean_states','cov_states','samples','sigma','theta','weights')))
    pars=dict(cfg['loss'],obstacle_radius=o['radius'])
    jr+=evaluate_candidate(states[1:,:2],vel,single,pars)['total_risk']
    clearance=cfg['loss']['robot_radius']+o['radius']+cfg['safety']['d_min']+np.sqrt(chi2.ppf(1-cfg['safety']['delta'],2))*context.sigma[i]
    slack=np.maximum(clearance-np.linalg.norm(states[1:,:2]-context.mean_states[i,:,:2],axis=1),0.)
    jd+=cfg['safety']['slack_weight']*float(np.sum(slack**2))
    sigerr=max(sigerr,abs(context.sigma[i,-1]-r['sigma_end'][i]));thetaerr=max(thetaerr,abs(context.theta[i,-1]-r['theta_end'][i]))
   static=np.asarray(q['static_obstacles'],dtype=float).reshape(-1,3)
   dist=np.linalg.norm(states[None,1:,:2]-static[:,None,:2],axis=-1)
   static_depth=np.maximum(cfg['loss']['robot_radius']+static[:,None,2]+cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin',.005)-dist,0.)
   js=cfg['safety']['slack_weight']*float(np.sum(static_depth**2))
   rebuilt=dict(goal=goal_cost(states,q['goal'],base['cost']['goal_weight']),control=control_cost(u,q['previous'],base['cost']['control_diagonal'],base['cost']['change_diagonal']),risk=risk['weight']*jr,slack=jd+js)
   rebuilt['total']=sum(rebuilt.values());logged=r['costs']
   errors={k:abs(rebuilt[k]-logged[k]) for k in rebuilt}
   errors.update(dynamic_slack=abs(jd-r['dynamic_slack_cost']),static_slack=abs(js-r['static_slack_cost']),sigma_end=sigerr,theta_end=thetaerr,
     sum_identity=abs(sum(logged[k] for k in ('goal','control','risk','slack'))-logged['total']))
   predicted=np.empty_like(states);predicted[0]=q['state']
   for i in range(20):
    x,y,psi,v=predicted[i];a,w=u[i];dt=h[i];predicted[i+1]=[x+v*np.cos(psi)*dt,y+v*np.sin(psi)*dt,psi+w*dt,v+a*dt]
   errors['dynamics']=float(np.max(np.abs(predicted-states)))
   errors['prefix']=float(np.max(np.abs(u[:len(r['controls'])]-r['controls'])))
   for k,v in errors.items():
    maximum[k]=max(maximum[k],v)
    if not math.isfinite(v) or v>ABS_TOL[k]:bad.append(dict(**key,check=k,abs_error=v,tolerance=ABS_TOL[k]))
   rows.append(dict(**key,**{'recomputed_'+k:v for k,v in rebuilt.items()},**{'abs_error_'+k:v for k,v in errors.items()},passed=all(math.isfinite(v) and v<=ABS_TOL[k] for k,v in errors.items())))
  except (KeyError,AssertionError,ValueError,IndexError,TypeError) as exc:
   bad.append(dict(**key,error=str(exc)))
 return dict(trial=str(d.relative_to(OUT)),result_frames=len(results),checked_frames=len(rows),passed=not bad,maximum_abs_errors=maximum,errors=bad),rows

def main():
 reports=[];allrows=[]
 for group in ('nominal','impaired'):
  for d in sorted((OUT/group).glob('*')):
   if not (d/'summary.json').exists():continue
   report,rows=audit(d);reports.append(report);allrows+=rows;print(report['trial'],report['checked_frames'],'frames, errors',len(report['errors']),flush=True)
 result=dict(trials=len(reports),expected_trials=16,result_frames=sum(x['result_frames'] for x in reports),checked_frames=len(allrows),
  absolute_tolerances=ABS_TOL,passed=len(reports)==16 and all(x['passed'] for x in reports),reports=reports,
  method='Original protected goal/control, original scalar random_loss and spectral_risk on reconstructed seeded samples, original A(.1)/Q(.1) substeps, eliminated slack depths from logged dynamic/static inputs. No optimizer rerun.',
  interrupted_attempt='User-paused mixed_03 retained separately, excluded from complete 16-cell acceptance and cost audit; not a selected retry.')
 save(OUT/'cost_recomputation.json',result)
 if allrows:
  with (OUT/'cost_recomputation_frames.csv').open('w',newline='') as f:
   writer=csv.DictWriter(f,fieldnames=list(allrows[0]));writer.writeheader();writer.writerows(allrows)
 print('All costs:',result['passed'],'frames',len(allrows));return result
if __name__=='__main__':sys.exit(0 if main()['passed'] else 1)
