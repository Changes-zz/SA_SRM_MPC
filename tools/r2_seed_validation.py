"""Reproducible position-only Stage 2/R2 replay, known IDs, no ROS or motion."""
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'sa_srm_mpc_ros')]
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking
from prediction.obstacle_predictor import ObstaclePredictor
from prediction.kalman_filter import acceleration_process_covariance

DT=.1
T=np.arange(301)*DT
SEEDS=range(20)
# Trial gates chosen before the sweep; Euclidean RMSE in metres per seed.
GATES={'cv_position':.12,'cv_forecast_2s':.30,'step_position':.35,'step_forecast_2s':1.0,
       'deceleration_position':.35,'deceleration_forecast_2s':1.0,
       'short_loss_position':.35,'long_recovery_position':.40,'multi_position':.15}


def rmse(a): return float(np.sqrt(np.mean(np.square(a))))


def truth(kind):
    if kind=='cv': return np.column_stack((-.8+.4*T, .5-.1*T))
    x=np.empty_like(T)
    for i,t in enumerate(T):
        if t<=8: x[i]=.4*t
        elif t<=14: x[i]=3.2+.8*(t-8)
        elif t<=18: x[i]=8.+.8*(t-14)-.075*(t-14)**2
        else: x[i]=10.+.2*(t-18)
    return np.column_stack((x, .1*T))


def run(seed, kind, loss=None, xy=None):
    target=truth(kind) if xy is None else xy
    rng=np.random.default_rng(seed); obs=target+rng.normal(0,.15,target.shape)
    tracker=ObstacleTracking(); direct=ObstaclePredictor([0,0,0,0],np.diag([4,4,1,1]),
        acceleration_process_covariance(DT,.05),np.eye(2)*.15**2,DT,20)
    means=[]; forecasts=[]; matches=[]; last=None
    for i,t in enumerate(T):
        missing=loss is not None and loss[0] <= t < loss[1]
        result=tracker.step(float(t+1),None if missing else obs[i])
        means.append(np.full(4,np.nan) if result is None else result[0])
        forecasts.append(np.full(2,np.nan) if result is None else result[2]['mean_positions'][-1])
        if loss is None:
            direct.update(obs[i]); matches.append(np.max(np.abs(direct.filter.mean-result[0])))
    return np.array(means),np.array(forecasts),obs,max(matches,default=0.)


def metrics(m,f,obs,xy,lo,hi):
    ids=np.flatnonzero((T>=lo)&(T<hi)&(np.arange(len(T))+20<len(T)))
    valid=ids[np.isfinite(m[ids,0])]
    if len(valid)!=len(ids): raise RuntimeError('missing expected estimates')
    return {'samples':len(ids),'obs_rmse':rmse(np.linalg.norm(obs[ids]-xy[ids],axis=1)),
            'position_rmse':rmse(np.linalg.norm(m[ids,:2]-xy[ids],axis=1)),
            'forecast_2s_rmse':rmse(np.linalg.norm(f[ids]-xy[ids+20],axis=1))}


def main():
    per=[]
    for seed in SEEDS:
        cv=truth('cv'); m,f,o,delta=run(seed,'cv')
        item={'seed':seed,'stage2_max_difference':delta,'cv':metrics(m,f,o,cv,3,6)}
        motion=truth('vary'); m,f,o,_=run(seed,'vary')
        item['step']=metrics(m,f,o,motion,8,12); item['deceleration']=metrics(m,f,o,motion,14,18)
        m,f,o,_=run(seed,'cv',(12.,13.)); item['short_loss']=metrics(m,f,o,cv,12,13)
        m,f,o,_=run(seed,'cv',(12.,15.)); item['long_recovery']=metrics(m,f,o,cv,15,18)
        # Ground-truth IDs are supplied; paths cross. No data association is tested.
        second=np.column_stack((9.6-.4*T, -.5+.1*T))
        m,f,o,_=run(seed+100,'cv',xy=second)
        item['multi_b']=metrics(m,f,o,second,3,20)
        per.append(item)
    extract=lambda section,key: [x[section][key] for x in per]
    fields={'cv_position':('cv','position_rmse'),'cv_forecast_2s':('cv','forecast_2s_rmse'),
            'step_position':('step','position_rmse'),'step_forecast_2s':('step','forecast_2s_rmse'),
            'deceleration_position':('deceleration','position_rmse'), 'deceleration_forecast_2s':('deceleration','forecast_2s_rmse'),
            'short_loss_position':('short_loss','position_rmse'),'long_recovery_position':('long_recovery','position_rmse'),
            'multi_position':('multi_b','position_rmse')}
    summary={}
    for name,(section,key) in fields.items():
        vals=np.array(extract(section,key)); summary[name]={'mean_m':float(vals.mean()),'max_m':float(vals.max()),
             'limit_m':GATES[name], 'seeds_passing':int(np.sum(vals<=GATES[name])), 'seed_count':len(vals)}
    output={'parameters':{'dt':DT,'horizon_seconds':2.,'noise_std':.15,'acceleration_std':.05,'seeds':list(SEEDS),
                            'short_loss':[12,13],'long_loss':[12,15], 'max_gap':2.,'timestamps':'exact simulated'},
            'summary':summary,'stage2_max_abs_difference':max(x['stage2_max_difference'] for x in per),'runs':per}
    out=ROOT/'results/07_R1_R2_acceptance_20261118/r2_offline/seed_metrics.json'
    with out.open('x') as stream: json.dump(output,stream,indent=2); stream.write('\n')
    print(json.dumps(summary,indent=2));print('Stage 2 max abs difference',output['stage2_max_abs_difference'])

if __name__=='__main__':main()
