"""Compare independent monotonic timestamps after every diagnostic channel is ready."""
import json
from pathlib import Path
import sys
import numpy as np

p=Path(sys.argv[1])
def read(name):
    with (p/name).open() as f:return [json.loads(x) for x in f]
w=read('world.jsonl');native=read('native.jsonl');pub=read('rcl_publish.jsonl');sub=read('ros_received.jsonl')
streams={'gazebo_updates':[x['steady'] for x in w], 'gazebo_native_stats':[x['steady'] for x in native]}
for topic in ('/clock','/ground_truth/odom','/sa_srm_mpc/lease_events'):
    for phase in ('enter','return'):
        streams['publish_'+phase+'_'+topic]=[x['steady'] for x in pub if x['topic']==topic and x['phase']==phase]
for topic in ('clock','odom','boundary'):
    streams['receive_'+topic]=[x['received'] for x in sub if x['topic']==topic]
if any(not x for x in streams.values()):raise RuntimeError('missing diagnostic stream: '+str([k for k,v in streams.items() if not v]))
start=max(v[0] for v in streams.values())+1;end=min(v[-1] for v in streams.values())-1
if end<=start:raise RuntimeError('no common steady-state interval')
out={'start':start,'end':end,'duration':end-start,'streams':{},'wheel_enabled_count':sum(x.get('enabled') is True for x in sub),
     'wrong_dry_run_count':sum(x.get('dry') is False for x in sub if x['topic']=='boundary'),
     'publish_failures':sum(x['result']!=0 for x in pub if x['phase']=='return')}
for name,vals in streams.items():
    ts=np.array([v for v in vals if start<=v<=end]);d=np.diff(ts)
    if len(d)==0:raise RuntimeError('insufficient samples '+name)
    i=int(np.argmax(d));out['streams'][name]={'samples':len(ts),'max_gap_s':float(d[i]),'max_gap_start':float(ts[i]),
        'gaps_over_025':int(np.count_nonzero(d>.25)), 'gaps_over_035':int(np.count_nonzero(d>.35))}
lat=[x['received']-x['source'] for x in sub if x['topic']=='boundary' and x.get('source') is not None and start<=x['received']<=end]
out['boundary_source_receive_max_s']=max(lat) if lat else None
pending={};durations={};unmatched=0
for x in pub:
    key=(x['tid'],x['topic'])
    if x['phase']=='enter':
        pending[key]=x['steady']
    else:
        begin=pending.pop(key,None)
        if begin is None:
            unmatched+=1
        elif start<=begin<=end:
            durations.setdefault(x['topic'],[]).append(x['steady']-begin)
out['publish_call_max_s']={key:max(values) for key,values in durations.items()}
out['unmatched_publish_returns']=unmatched
out['native_paused_samples']=sum(x['paused'] for x in native if start<=x['steady']<=end)
out['world_sim_start_end']=[next(x['sim'] for x in w if x['steady']>=start),next(x['sim'] for x in reversed(w) if x['steady']<=end)]
(p/'analysis.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps(out,indent=2))
