import json,math
from pathlib import Path
import numpy as np
B=Path(__file__).resolve().parents[1]/'67_statistical_eval_framework_20261204'; out=[]
for scenario,seed in [('crossing',3),('dual',2),('dual',6),('mixed',8)]:
 p=B/'trials'/f'{scenario}_seed{seed:02d}_nominal';rec=[json.loads(l) for l in (p/'recording.jsonl').open()]; trace=[json.loads(l) for l in (p/'controller.jsonl').open()];spec=json.loads((p/'trial_spec.json').read_text()); metric=json.loads((p/'posthoc_metrics.json').read_text()); start=metric['first_request_ros'];end=metric['goal_stamp_ros'] or 1e6
 od=[x for x in rec if x['type']=='odom' and start<=x['stamp']<=end]; truth={}
 for x in rec:
  if x['type']=='truth':truth.setdefault(x['id'],[]).append(x)
 closest=None
 for k,seq in truth.items():
  seq.sort(key=lambda x:x['stamp']); ts=np.array([x['stamp'] for x in seq]); pos=np.array([x['position'][:2] for x in seq]);
  if len(ts)<2:continue
  for x in od:
   t=x['stamp']; i=np.searchsorted(ts,t)
   if i==0 or i==len(ts) or ts[i]-ts[i-1]>.25:continue
   pp=pos[i-1]+(pos[i]-pos[i-1])*((t-ts[i-1])/(ts[i]-ts[i-1]));gap=float(np.linalg.norm(np.array(x['position'][:2])-pp)-.5)
   if closest is None or gap<closest['sampled_gap']:
    closest={'stamp':t,'id':k,'sampled_gap':gap,'robot_speed':float(np.linalg.norm(x['velocity'][:2]))}
 t=closest['stamp']; near=[x for x in trace if x.get('event') in ('result','solver_failure_stop','safety_guard_stop','tick') and abs(x.get('ros',-1e9)-t)<=1]
 ev=[{k:x.get(k) for k in ('event','ros','plan_id','status','accepted','fallback_reason','v','reason','first_step_slack')} for x in near if x['event']!='tick']
 ticks=[x for x in near if x['event']=='tick'];closest['ticks_count']=len(ticks);closest['ticks_zero_fraction']=sum(abs(x.get('v',0))<.01 for x in ticks)/len(ticks) if ticks else None
 out.append(dict(scenario=scenario,seed=seed,closest=closest,metric_min_gap=metric['min_circle_gap_m'],delay=spec['variation']['start_delay_s'],window_events=ev))
(Path(__file__).parent/'incidents.json').write_text(json.dumps(out,indent=2,ensure_ascii=False));
for x in out:print(x['scenario'],x['seed'],x['closest'], 'events',len(x['window_events']))
