"""Independent witness for negative truth gaps; no causal claim from one trace."""
import json
from pathlib import Path
import numpy as np
from prepare import OUT,save

def witness(d,name):
 rows=[json.loads(s) for s in (d/'recording.jsonl').read_text().splitlines()]
 def series(kind):
  a=sorted((r['stamp'],r['position']) for r in rows if r['type']==kind and (kind=='odom' or r['id']==name))
  ts=np.array([p[0] for p in a]);ps=np.array([p[1] for p in a]);unique=np.r_[True,np.diff(ts)>1e-9]
  return ts[unique],ps[unique]
 ot,op=series('odom');tt,tp=series('truth');lo=max(ot[0],tt[0]);hi=min(ot[-1],tt[-1])
 grid=np.unique(np.r_[ot[(ot>=lo)&(ot<=hi)],tt[(tt>=lo)&(tt<=hi)]])
 interp=lambda ts,ps:np.column_stack([np.interp(grid,ts,ps[:,k]) for k in range(2)])
 robot=interp(ot,op);obstacle=interp(tt,tp);rel=robot-obstacle;delta=np.diff(rel,axis=0);den=np.sum(delta*delta,axis=1)
 alpha=np.clip(np.divide(-np.sum(rel[:-1]*delta,axis=1),den,out=np.zeros_like(den),where=den>0),0,1)
 gaps=np.linalg.norm(rel[:-1]+alpha[:,None]*delta,axis=1)-.5;i=int(np.argmin(gaps));a=alpha[i]
 t=float(grid[i]+a*(grid[i+1]-grid[i]));xy=lambda p:(p[i]+a*(p[i+1]-p[i])).tolist()
 ev=[json.loads(s) for s in (d/'controller.jsonl').read_text().splitlines()]
 before=[e for e in ev if e.get('ros',-1)<=t and e['event']=='result']
 r=before[-1] if before else {}
 return dict(obstacle=name,stamp_sim=t,gap_m=float(gaps[i]),minimum_on_union_sample_grid_m=float((np.linalg.norm(rel,axis=1)-.5).min()),
   interpolation_interval_s=[float(grid[i]),float(grid[i+1])],robot_xy=xy(robot),obstacle_xy=xy(obstacle),
   radius_sum_m=.5,latest_result={k:r.get(k) for k in ['ros','plan_id','accepted','reason','fallback_reason','raw_violation','elapsed']},
   limitation='Truth surface-gap estimate, piecewise-linear interpolation. Does not alone identify perception vs discretization vs control cause.')

def main():
 for d in (OUT/'nominal').glob('*/*_01'):
  if not (d/'summary.json').exists():continue
  s=json.loads((d/'summary.json').read_text())
  bad=[name for name,gap in s['dynamic_gap_estimate_m'].items() if gap is not None and gap<.02]
  if bad:save(d/'collision_witness.json',[witness(d,name) for name in bad])
if __name__=='__main__':main()
