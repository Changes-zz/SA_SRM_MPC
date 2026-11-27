#!/usr/bin/env python3
"""Locate estimated closest approaches and preserve nearby recorded decisions."""
import json
from pathlib import Path
from collections import Counter
import numpy as np
r=Path(__file__).resolve().parents[1]
output={}
for group in ('final','impaired'):
 for p in sorted((r/group).glob('*')):
  if not (p/'summary.json').exists():continue
  summary=json.loads((p/'summary.json').read_text())
  rows=[json.loads(l) for l in (p/'recording.jsonl').read_text().splitlines()]
  trace=[json.loads(l) for l in (p/'controller.jsonl').read_text().splitlines()]
  requests={x['plan_id']:x for x in trace if x.get('event')=='request'}
  rejected=[x for x in trace if x.get('event')=='result' and not x.get('accepted')]
  fallback=Counter(x.get('fallback_reason') for x in rejected)
  rejected_states=[requests[x['plan_id']]['state'] for x in rejected if x.get('plan_id') in requests]
  d={'fallback_reasons':dict(fallback),'rejected_with_abs_speed_below_005':sum(abs(s[3])<.05 for s in rejected_states),
     'rejected_state_xy_range':None if not rejected_states else {'min':np.min(np.asarray(rejected_states)[:,:2],axis=0).tolist(),'max':np.max(np.asarray(rejected_states)[:,:2],axis=0).tolist()},'closest':{}}
  odom=sorted((x['stamp'],x['position']) for x in rows if x['type']=='odom')
  ot=np.array([x[0] for x in odom]);op=np.array([x[1] for x in odom])
  for name,gap in summary['dynamic_gap_estimate_m'].items():
   truth=sorted((x['stamp'],x['position']) for x in rows if x['type']=='truth' and x['id']==name and x.get('frame')=='world' and x.get('stamp_basis')!='clock_at_model_states_receipt')
   tt=np.array([x[0] for x in truth]);tp=np.array([x[1] for x in truth])
   ts=np.unique(np.r_[ot,tt]);ts=ts[(ts>=max(ot[0],tt[0]))&(ts<=min(ot[-1],tt[-1]))]
   robot=np.column_stack([np.interp(ts,ot,op[:,k]) for k in range(2)])
   target=np.column_stack([np.interp(ts,tt,tp[:,k]) for k in range(2)])
   rel=robot-target;delta=np.diff(rel,axis=0);den=np.sum(delta*delta,axis=1)
   frac=np.clip(np.divide(-np.sum(rel[:-1]*delta,axis=1),den,out=np.zeros_like(den),where=den>0),0,1)
   ds=np.linalg.norm(rel[:-1]+frac[:,None]*delta,axis=1)-.5;i=int(np.argmin(ds));stamp=float(ts[i]+frac[i]*(ts[i+1]-ts[i]))
   pos=(robot[i]+frac[i]*(robot[i+1]-robot[i])).tolist();obj=(target[i]+frac[i]*(target[i+1]-target[i])).tolist()
   scenes=[x for x in rows if x['type']=='scene' and x.get('valid') and abs(x['stamp']-stamp)<1.]
   around=[]
   for s in scenes:
    xy=np.array([np.interp(s['stamp'],tt,tp[:,k]) for k in range(2)])
    nearest=[]
    for label,key in [('dynamic','obstacles'),('static','static_track_estimates')]:
     for o in s.get(key,[]):
      dist=float(np.linalg.norm(np.array(o['mean'][:2])-xy))
      if dist<.6:nearest.append({'class':label,'id':o.get('id'),'status':o.get('status'),'mean':o['mean'],'distance':dist})
    around.append({'stamp':s['stamp'],'matches':nearest,'occlusion_count':s.get('occlusion_count')})
   events=[x for x in trace if x.get('event') in ('result','request','lidar_speed_limit','drive_event') and abs(x.get('ros',-100)-stamp)<1.]
   d['closest'][name]={'stamp':stamp,'gap':float(ds[i]),'summary_gap':gap,'robot':pos,'target':obj,'scene_neighborhood':around,'trace_neighborhood':events}
  output[str(p.relative_to(r))]=d
(r/'diagnostics.json').write_text(json.dumps(output,indent=2)+'\n')
print(json.dumps({k:{'fallback':v['fallback_reasons'],'stationary_rejected':v['rejected_with_abs_speed_below_005'],'closest':{n:{k:x[k] for k in ['stamp','gap','robot','target']} for n,x in v['closest'].items()}} for k,v in output.items()},indent=2))
