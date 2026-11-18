"""Paired CV-only Q scan and optional normalized-innovation Q experiment.

All filters reuse Stage 2 through ObstacleTracking. Candidate choice uses train
seeds; the same fixed criteria are evaluated on untouched held-out seeds.
"""
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros'),str(ROOT/'tools')]
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking
from prediction.kalman_filter import acceleration_process_covariance
from r2_horizon_analysis import T,scene

FIXED=(.02,.05,.1,.2,.4)
ADAPT=((.2,3.5),(.2,5.),(.4,3.5),(.4,5.))
TRAIN=range(10); TEST=range(100,120)
HORIZONS=(5,10,15,20)


def run(name,seed,base,adaptive=None):
    truth,velocity,window,recovery=scene(name)
    observations=truth+np.random.default_rng(seed).normal(0,.15,truth.shape)
    tracker=ObstacleTracking(acceleration_std=base);ema=2.;hold=0;boost_count=0
    states=[];forecasts=[]
    for t,z in zip(T,observations):
        state,_,forecast=tracker.step(float(t+1),z)
        if adaptive:
            high,threshold=adaptive;f=tracker.predictor.filter
            nis=float(f.innovation @ np.linalg.solve(f.innovation_covariance,f.innovation))
            ema=.2*nis+.8*ema
            if t>=2. and ema>threshold:hold=10
            elif hold:hold-=1
            sigma=high if hold else base
            if sigma!=tracker.acceleration_std:
                tracker.acceleration_std=sigma
                f.Q=acceleration_process_covariance(tracker.dt,sigma)
                forecast=tracker.predictor.predict_horizon()
            boost_count+=int(bool(hold))
        states.append(state);forecasts.append(forecast['mean_positions'][[4,9,14,19]])
    states=np.array(states);forecasts=np.array(forecasts)
    ids=np.flatnonzero((T>=window[0])&(T<window[1]));vec=lambda x:np.linalg.norm(x,axis=1)
    rms=lambda x:float(np.sqrt(np.mean(np.square(x))))
    pos=vec(states[ids,:2]-truth[ids]);vel=vec(states[ids,2:]-velocity[ids])
    row={'position_rmse':rms(pos),'velocity_rmse':rms(vel),'position_p95':float(np.quantile(pos,.95)),
         'velocity_p95':float(np.quantile(vel,.95)),'forecast_rmse':{},'forecast_p95':{},'boost_samples':boost_count}
    for j,h in enumerate(HORIZONS):
        err=vec(forecasts[ids,j]-truth[ids+h]); row['forecast_rmse'][str(h/10)]=rms(err);row['forecast_p95'][str(h/10)]=float(np.quantile(err,.95))
    if recovery:
        start,target=recovery;ok=np.abs(states[:,2]-target)<=.08
        next_change=14. if name=='step' else 30.
        hit=next((i for i in np.flatnonzero((T>=start)&(T<=next_change-1.)) if i+10<len(T) and ok[i:i+11].all()),None)
        row['settling_s']=None if hit is None else float(T[hit]-start)
    return row


def summary(rows):
    out={}
    for scenario,values in rows.items():
        out[scenario]={k:float(np.mean([v[k] for v in values])) for k in ('position_rmse','velocity_rmse','position_p95','velocity_p95')}
        for field in ('forecast_rmse','forecast_p95'):
            out[scenario][field]={h:float(np.mean([v[field][h] for v in values])) for h in ('0.5','1.0','1.5','2.0')}
        settle=[v['settling_s'] for v in values if v.get('settling_s') is not None]
        if scenario!='cv':out[scenario].update(settled=len(settle),mean_settling_s=float(np.mean(settle)) if settle else None,max_settling_s=float(np.max(settle)) if settle else None)
    return out


def evaluate(seeds,configs):
    out={}
    for name,(base,adaptive) in configs.items():
        out[name]={scenario:[run(scenario,seed,base,adaptive) for seed in seeds] for scenario in ('cv','step','accel','decel')}
        print('finished',name,'seeds',len(seeds),flush=True)
    return out


def main():
    config={f'fixed_{v:g}':(v,None) for v in FIXED}
    config.update({f'adaptive_{high:g}_{threshold:g}':(.05,(high,threshold)) for high,threshold in ADAPT})
    train=evaluate(TRAIN,config);train_s={k:summary(v) for k,v in train.items()}
    # Reference: among fixed Q within 10% of Q=.05 CV 2s RMSE, minimize average maneuver 2s RMSE.
    baseline=train_s['fixed_0.05']['cv']['forecast_rmse']['2.0']
    eligible=[k for k in train if k.startswith('fixed_') and train_s[k]['cv']['forecast_rmse']['2.0'] <= baseline*1.10]
    fixed=min(eligible,key=lambda k:np.mean([train_s[k][s]['forecast_rmse']['2.0'] for s in ('step','accel','decel')]))
    reference=train_s[fixed]
    # Candidate retains CV error to 10%, reduces each maneuver 2s RMSE >=10%, and
    # has at least 75% of paired seeds improved in each maneuver. Test repeats these gates.
    def gate(candidate,data,summ):
        ref=summ[fixed];cur=summ[candidate]
        cv_ok=cur['cv']['forecast_rmse']['2.0']<=1.1*ref['cv']['forecast_rmse']['2.0'] and cur['cv']['position_rmse']<=1.1*ref['cv']['position_rmse']
        detail={}
        for s in ('step','accel','decel'):
            wins=sum(a['forecast_rmse']['2.0'] < b['forecast_rmse']['2.0'] for a,b in zip(data[candidate][s],data[fixed][s]))
            detail[s]={'mean_improvement':1-cur[s]['forecast_rmse']['2.0']/ref[s]['forecast_rmse']['2.0'],'wins':wins,'seeds':len(data[fixed][s]),
                       'p95_ratio':cur[s]['forecast_p95']['2.0']/ref[s]['forecast_p95']['2.0']}
        ok=cv_ok and all(d['mean_improvement']>=.10 and d['wins']/d['seeds']>=.75 and d['p95_ratio']<=1.1 for d in detail.values())
        return {'pass':bool(ok),'cv_pass':bool(cv_ok),'maneuvers':detail}
    candidates=[k for k in config if k.startswith('adaptive_')]
    gates={k:gate(k,train,train_s) for k in candidates};passing=[k for k in candidates if gates[k]['pass']]
    selected=min(passing,key=lambda k:np.mean([train_s[k][s]['forecast_rmse']['2.0'] for s in ('step','accel','decel')])) if passing else None
    # Evaluate every candidate on the held-out seeds for transparent reporting; only selected can be retained.
    test=evaluate(TEST,config);test_s={k:summary(v) for k,v in test.items()};test_gates={k:gate(k,test,test_s) for k in candidates}
    output={'criteria':'CV position and 2s forecast no worse than 10%; each maneuver 2s >=10% improvement, >=75% paired seed wins, 2s P95 no worse than 10%',
            'noise_std':.15,'dt':.1,'train_seeds':list(TRAIN),'test_seeds':list(TEST),'reference_fixed':fixed,'selected_on_train':selected,
            'retained':selected if selected and test_gates[selected]['pass'] else None,'train_summary':train_s,'test_summary':test_s,
            'train_gates':gates,'test_gates':test_gates,'train_rows':train,'test_rows':test}
    out=ROOT/'results/11_r2_q_optimization_20261118/q_comparison_checked.json'
    with out.open('x') as f:json.dump(output,f,indent=2);f.write('\n')
    print(json.dumps({'reference_fixed':fixed,'selected':selected,'retained':output['retained'],'test_gates':test_gates},indent=2))
if __name__=='__main__':main()
