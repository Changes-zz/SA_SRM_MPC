"""Twenty-seed bounded acceleration/deceleration validation; exact synthetic timestamps."""
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros'),str(ROOT/'tools')]
from r2_seed_validation import T, SEEDS, run, metrics, truth

# Trial thresholds fixed before execution: mean per-run position <= .35 m and
# 2-second position forecast <= 1.0 m for every seed in each maneuver window.
x=np.where(T<=8,.4*T,np.where(T<=12,3.2+.4*(T-8)+.05*(T-8)**2,5.6+.8*(T-12)))
xy=np.column_stack((x,.1*T)); velocity=np.column_stack((np.where(T<8,.4,np.where(T<12,.4+.1*(T-8),.8)),np.full_like(T,.1)))
records=[]
for seed in SEEDS:
    m,f,o,_=run(seed,'cv',xy=xy); result=metrics(m,f,o,xy,8,12)
    ids=(T>=8)&(T<12); result['velocity_rmse_mps']=float(np.sqrt(np.mean(np.sum((m[ids,2:]-velocity[ids])**2,axis=1))))
    records.append(result)
summary={}
for field,limit in [('position_rmse',.35),('forecast_2s_rmse',1.)]:
    a=np.array([x[field] for x in records]);summary[field]={'mean_m':float(a.mean()),'max_m':float(a.max()),'limit_m':limit,'seeds_passing':int(np.sum(a<=limit)),'total':len(a)}
summary['velocity_rmse_mean_mps']=float(np.mean([x['velocity_rmse_mps'] for x in records]))
out={'scenario':'0.1 m/s^2 acceleration from 0.4 to 0.8 m/s over 8-12 s','summary':summary,'seeds':list(SEEDS),'runs':records}
p=ROOT/'results/07_R1_R2_acceptance_20261118/r2_offline/acceleration_metrics.json'
with p.open('x') as f:json.dump(out,f,indent=2);f.write('\n')
print(json.dumps(summary,indent=2))
