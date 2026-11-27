#!/usr/bin/env python3
"""Separate truth-matched track histories from never-matched dynamic IDs."""
from pathlib import Path
import json,sys
from collections import defaultdict,Counter
import numpy as np
r=Path(__file__).resolve().parents[1];repo=r.parents[1];sys.path.insert(0,str(repo/'sa_srm_mpc_ros/tools'))
from lidar_evaluate import truth_at,matches
out={}
for group in ('final','impaired'):
 for p in sorted((r/group).glob('*')):
  if not (p/'summary.json').exists():continue
  rows=[json.loads(l) for l in (p/'recording.jsonl').read_text().splitlines()]
  raw={round(x['stamp'],6) for x in rows if x['type']=='raw'}
  truth=defaultdict(list)
  for x in rows:
   if x['type']=='truth' and x.get('frame')=='world' and x.get('stamp_basis')!='clock_at_model_states_receipt':truth[x['id']].append((x['stamp'],x['position']))
  indexed={}
  for name,values in truth.items():
   values.sort(key=lambda v:v[0]);ts=np.array([v[0] for v in values]);xy=np.array([v[1] for v in values]);u=np.r_[True,np.diff(ts)>1e-9];indexed[name]=(ts[u],xy[u])
  origins=defaultdict(Counter);unmatched=defaultdict(Counter)
  for scene in rows:
   if scene['type']!='scene' or not scene.get('valid') or round(scene['stamp'],6) not in raw:continue
   obs=scene.get('obstacles',[])+scene.get('static_track_estimates',[]);labels=['dynamic']*len(scene.get('obstacles',[]))+['static']*len(scene.get('static_track_estimates',[]))
   states=[];names=[]
   for name,data in indexed.items():
    state=truth_at(data,scene['stamp'])
    if state is not None:states.append(state);names.append(name)
   matched=set()
   for i,j in matches(states,[o['mean'] for o in obs],.6):
    origins[obs[j]['id']][names[i]]+=1;matched.add(j)
   if scene['stamp']>=4 and len(states)==len(indexed):
    for j,o in enumerate(obs):
     if labels[j]=='dynamic' and j not in matched:unmatched[o['id']][o.get('status','unknown')]+=1
  out[str(p.relative_to(r))]={'unmatched_track_ids':{uid:{'samples':dict(counts),'truth_matched_history':dict(origins[uid])} for uid,counts in unmatched.items()},
    'never_truth_matched_unmatched_ids':[uid for uid in unmatched if not origins[uid]],
    'limitation':'History is a .6 m gated association, not an identity ground truth. A previously matched ID may still later be misassociated.'}
(r/'unmatched_origins.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
