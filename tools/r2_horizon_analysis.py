"""Stage 2/R2 seeded horizon, velocity and settling analysis with known synthetic truth."""
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros'),str(ROOT/'tools')]
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking
from r2_seed_validation import T,SEEDS,truth


def scene(name):
    if name=='cv': return truth('cv'), np.tile([.4,-.1],(len(T),1)),(3.,6.),None
    if name=='accel':
        x=np.where(T<=8,.4*T,np.where(T<=12,3.2+.4*(T-8)+.05*(T-8)**2,5.6+.8*(T-12)))
        vx=np.where(T<8,.4,np.where(T<12,.4+.1*(T-8),.8));return np.column_stack((x,.1*T)),np.column_stack((vx,np.full_like(T,.1))),(8.,12.),(12.,.8)
    xy=truth('vary');v=np.where(T<8,.4,np.where(T<14,.8,np.where(T<18,.8-.15*(T-14),.2)))
    return xy,np.column_stack((v,np.full_like(T,.1))),(8.,12.) if name=='step' else (14.,18.),(8.,.8) if name=='step' else (18.,.2)


def main():
    report={}
    for noise in (.05,.2):
        report[str(noise)]={}
        for name in ('cv','step','accel','decel'):
            xy,v,window,recovery=scene(name); rows=[]
            for seed in SEEDS:
                obs=xy+np.random.default_rng(seed).normal(0,.15,xy.shape);tr=ObstacleTracking(acceleration_std=noise)
                mean=[]; forecasts=[]
                for t,z in zip(T,obs):
                    m,_,f=tr.step(float(t+1),z);mean.append(m); forecasts.append(f['mean_positions'][[4,9,14,19]])
                mean=np.array(mean);forecasts=np.array(forecasts);ids=np.flatnonzero((T>=window[0])&(T<window[1]));
                rms=lambda a:float(np.sqrt(np.mean(np.sum(a*a,axis=-1))))
                row={'position':rms(mean[ids,:2]-xy[ids]),'velocity':rms(mean[ids,2:]-v[ids])}
                for j,h in enumerate((5,10,15,20)):
                    error=forecasts[ids,j]-xy[ids+h]
                    row[str(h/10)]=rms(error)
                    row['p95_'+str(h/10)]=float(np.quantile(np.linalg.norm(error,axis=1),.95))
                if recovery:
                    start,target=recovery; eligible=np.flatnonzero((T>=start)&(T<=29))
                    # Recovery = first 1-second block in which |vx-target| <= 0.08 m/s.
                    good=np.abs(mean[:,2]-target)<=.08;hit=next((i for i in eligible if i+10<len(T) and good[i:i+11].all()),None)
                    row['settling_s']=None if hit is None else float(T[hit]-start)
                rows.append(row)
            keys=['position','velocity','0.5','1.0','1.5','2.0']; summary={key:float(np.mean([r[key] for r in rows])) for key in keys}
            for h in ('0.5','1.0','1.5','2.0'):
                summary['p95_'+h+'_worst_seed']=max(r['p95_'+h] for r in rows)
            if recovery:
                settled=[r['settling_s'] for r in rows if r['settling_s'] is not None];summary.update(settled=len(settled),total=len(rows),mean_settling_s=float(np.mean(settled)) if settled else None,max_settling_s=float(np.max(settled)) if settled else None)
            report[str(noise)][name]={'summary':summary,'seeds':rows}
    out=ROOT/'results/08_R1_R2_completion_20261118/r2_horizons_tail.json'
    with out.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
    print(json.dumps({q:{k:v['summary'] for k,v in cases.items()} for q,cases in report.items()},indent=2))
if __name__=='__main__':main()
