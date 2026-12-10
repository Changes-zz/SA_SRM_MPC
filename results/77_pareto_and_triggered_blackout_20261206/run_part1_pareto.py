#!/usr/bin/env python3
"""Frozen-solver matched-seed uncertainty-contrast trials; one JSON receipt per trial."""
import os
for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'): os.environ[k]='1'
from pathlib import Path
import sys,json,argparse,multiprocessing as mp
import numpy as np
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
sys.path.insert(0,str(OUT/'experiment_src'))
from integration.settings import load_config
from integration.solver import IntegratedSolver
from integration.simulation import segment_surface_gaps
from prediction.kalman_filter import KalmanFilter,acceleration_process_covariance
from mpc.robot_dynamics import step
from risk.random_loss import random_loss

VARIANTS=('adaptive','theta0','theta5','no_srm')
SCENARIOS=('occlusion_recapture_close','heterogeneous_dual')
DT=.1

def trial(job):
 scenario,weight,seed,variant=job
 name=f'{scenario}_lambda{int(weight)}_seed{seed:02d}_{variant}'
 dest=OUT/'part1_trials'/f'{name}.json'
 if dest.exists(): return name+' existing'
 rng=np.random.default_rng(np.random.SeedSequence([seed, 112, SCENARIOS.index(scenario)]))
 nobs=1 if scenario==SCENARIOS[0] else 2
 # Generate all exogenous randomness ahead of time; common across variants and weights.
 speed=rng.uniform(.25,.38,nobs)
 phase=rng.uniform(-.12,.12,nobs)
 noise=rng.normal(size=(250,nobs,2)); dropout=rng.random((250,nobs))<.4
 perturb=rng.uniform(-1,1,(250,nobs))
 # Preserve the Round 5 first 250 exogenous samples exactly, then extend.
 noise=np.concatenate((noise,rng.normal(size=(200,nobs,2))))
 dropout=np.concatenate((dropout,rng.random((200,nobs))<.4))
 perturb=np.concatenate((perturb,rng.uniform(-1,1,(200,nobs))))
 if nobs==1:
  truth=np.array([[-speed[0]*7.1+phase[0],1.2,speed[0],0.]])
  std=np.array([.05])
 else:
  truth=np.array([[-speed[0]*6.7+phase[0],.8,speed[0],0.],[speed[1]*11.7+phase[1],2.2,-speed[1],0.]])
  std=np.array([.02,.14])
 cfg=load_config(ROOT/'integration_config.yaml');cfg['base'].limits['speed']=[0.,.28]
 cfg['filter']['acceleration_std']=.4; cfg['risk']['weight']=0. if variant=='no_srm' else weight
 if variant in ('theta0','theta5'):cfg['risk']['fixed_theta']=0. if variant=='theta0' else 5.
 solver=IntegratedSolver(cfg)
 filters=[KalmanFilter([0.,0.,0.,0.],np.diag([.25,.25,1.,1.]),acceleration_process_covariance(DT,.4),np.eye(2)*s*s,DT) for s in std]
 sampling=np.random.default_rng(np.random.SeedSequence([seed, 941, SCENARIOS.index(scenario)]))
 robot=np.array([0.,-1.,np.pi/2,0.]); goal=np.array([0.,4.]); previous=np.zeros(2)
 min_gap=float('inf'); path=0.; risks=[]; times=[]; successes=[]; slacks=[]; traces=[]; arrival=None
 for k in range(450):
  predictions=[]
  for j,f in enumerate(filters):
   if k: f.predict()
   observed=not (scenario==SCENARIOS[0] and 45<=k<60) and not (scenario==SCENARIOS[1] and j==1 and dropout[k,j])
   if observed:f.update(truth[j,:2]+std[j]*noise[k,j])
   mean,cov=f.mean,f.cov;means=[];covs=[]
   for _ in range(20):
    mean=f.A@mean;cov=f.A@cov@f.A.T+f.Q
    means.append(mean);covs.append((cov+cov.T)/2)
   predictions.append({'mean_states':np.array(means),'cov_states':np.array(covs)})
  result=solver.solve(robot,goal,previous,predictions,sampling)
  theta=result.context.theta; sigma=result.context.sigma
  traces.append({'t':k*DT,'theta_first':theta[:,0].tolist(),'theta_terminal':theta[:,-1].tolist(),'sigma_first':sigma[:,0].tolist(),'sigma_terminal':sigma[:,-1].tolist()})
  rv=robot[3]*np.array([np.cos(robot[2]),np.sin(robot[2])])
  risks.append(float(np.sum(random_loss(robot[:2],rv,truth[:,:2],truth[:,2:],**cfg['loss']))))
  newrobot=step(robot,result.controls[0],DT)
  # Euler integration may produce 0.2800000000000001 at the hard speed
  # limit. Remove only floating-point drift; a real violation is an error.
  if newrobot[3] < -1e-9 or newrobot[3] > .28+1e-9:
   raise ValueError(f'plant speed outside limit: {newrobot[3]}')
  newrobot[3]=np.clip(newrobot[3],0.,.28)
  newtruth=truth.copy();newtruth[:,:2]+=truth[:,2:]*DT
  if scenario==SCENARIOS[0] and 45<=k<60:newtruth[0,2]+=.15*perturb[k,0]*DT
  if scenario==SCENARIOS[1]:newtruth[1,2]+=.20*perturb[k,1]*DT
  gaps=segment_surface_gaps(robot[:2],newrobot[:2],truth[:,:2],newtruth[:,:2],.5)
  min_gap=min(min_gap,float(np.min(gaps)));path+=float(np.linalg.norm(newrobot[:2]-robot[:2]))
  times.append(result.solve_seconds*1000);successes.append(result.solver_success);slacks.append(float(np.mean(result.slack)))
  previous=result.controls[0].copy(); robot=newrobot;truth=newtruth
  if np.linalg.norm(robot[:2]-goal)<=.1:
   arrival=(k+1)*DT;break
 theta_all=np.array([x['theta_first']+x['theta_terminal'] for x in traces]);
 contrast=float(np.median([x['theta_terminal'][1]-x['theta_terminal'][0] for x in traces])) if nobs==2 else None
 safe=arrival is not None and min_gap>=.02
 row=dict(trial_id=name,scenario=scenario,lambda_r=weight,seed=seed,variant=variant,safe_arrival=int(safe),arrived=int(arrival is not None),collision_free=int(min_gap>=.02),min_circle_gap_m=min_gap,arrival_s=arrival,time_penalized_s=arrival if safe else 50.,path_length_m=path,posthoc_risk_peak=max(risks),posthoc_risk_integral=sum(risks)*DT,posthoc_risk_mean=float(np.mean(risks)),raw_slsqp_success_fraction=float(np.mean(successes)),mean_solve_ms=float(np.mean(times)),theta_min=float(np.min(theta_all)),theta_median=float(np.median(theta_all)),theta_max=float(np.max(theta_all)),theta_dynamic_range=float(np.max(theta_all)-np.min(theta_all)),theta_obs_contrast=contrast,mean_slack_per_step=float(np.mean(slacks)),steps=len(times))
 row['theta_dynamic_range']=float(np.max(np.ptp(np.array([t['theta_terminal'] for t in traces]),axis=0)))
 dest.parent.mkdir(exist_ok=True);temp=dest.with_suffix('.tmp');temp.write_text(json.dumps({'metrics':row,'trace':traces},allow_nan=False)+'\n');os.replace(temp,dest)
 return name+' completed'

def main():
 p=argparse.ArgumentParser();p.add_argument('--smoke',action='store_true');p.add_argument('--workers',type=int,default=8);args=p.parse_args()
 jobs=[(s,w,i,v) for s in SCENARIOS for w in (2.,5.,10.) for i in range(20) for v in VARIANTS]
 if args.smoke: jobs=[(SCENARIOS[0],2.,0,'adaptive')]
 with mp.Pool(args.workers) as pool:
  for status in pool.imap_unordered(trial,jobs,chunksize=1): print(status,flush=True)
if __name__=='__main__':main()
