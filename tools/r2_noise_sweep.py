"""Repeat the same seeded observations with several Stage 2 Q parameters."""
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros'),str(ROOT/'tools')]
from r2_seed_validation import T, DT, truth, metrics, SEEDS
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking

out={}
for sigma in (0., .05, .2, .5):
    values={name:[] for name in ('cv_pos','cv_2s','step_pos','step_2s','brake_pos','brake_2s')}
    for seed in SEEDS:
        for kind,sections in [('cv',[('cv',3,6)]),('vary',[('step',8,12),('brake',14,18)])]:
            xy=truth(kind);obs=xy+np.random.default_rng(seed).normal(0,.15,xy.shape)
            tr=ObstacleTracking(acceleration_std=sigma);states=[];forecast=[]
            for t,z in zip(T,obs):
                m,_,f=tr.step(float(t+1),z);states.append(m);forecast.append(f['mean_positions'][-1])
            for name,lo,hi in sections:
                result=metrics(np.array(states),np.array(forecast),obs,xy,lo,hi)
                values[name+'_pos'].append(result['position_rmse']);values[name+'_2s'].append(result['forecast_2s_rmse'])
    out[str(sigma)]={k:float(np.mean(v)) for k,v in values.items()}
p=ROOT/'results/07_R1_R2_acceptance_20261118/r2_offline/noise_sweep.json'
with p.open('x') as f:json.dump(out,f,indent=2);f.write('\n')
print(json.dumps(out,indent=2))
