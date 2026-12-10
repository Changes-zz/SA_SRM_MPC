#!/usr/bin/env python3
"""Evaluate visibility-qualified recovery using truth only for scoring."""
import argparse,json,math
from collections import defaultdict
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from lidar_evaluate import truth_at,matches


def evaluate(rows):
    truth=defaultdict(list)
    for r in rows:
        if r['type']=='truth': truth[r['id']].append((r['stamp'],r['position']))
    indexed={}
    for name,v in truth.items():
        v.sort(key=lambda x:x[0]); ts=np.array([x[0] for x in v]); keep=np.r_[True,np.diff(ts)>0]
        indexed[name]=(ts[keep],np.asarray([x[1] for x in v])[keep])
    raw={round(r['stamp'],6):r for r in rows if r['type']=='raw'}
    records=[]
    for s in rows:
        if s['type']!='scene': continue
        scan=raw.get(round(s['stamp'],6))
        if scan is None: continue
        names=[];states=[]
        for name in ('r3_a','r3_b'):
            if name not in indexed: continue
            x=truth_at(indexed[name],s['stamp'])
            if x is not None:names.append(name);states.append(x)
        if len(states)!=2:continue
        vec=[x[:2]-scan['sensor_world'] for x in states];d=[np.linalg.norm(x) for x in vec]
        angles=[math.atan2(x[1],x[0]) for x in vec]; delta=abs(math.atan2(math.sin(angles[0]-angles[1]),math.cos(angles[0]-angles[1])))
        half=[math.asin(min(1.,.2/x)) for x in d]; overlap=delta < sum(half)
        full=delta+half[1]<=half[0] and d[0]<d[1]
        obs=s.get('obstacles',[])+s.get('static_track_estimates',[])
        pairs=matches(states,[o['mean'] for o in obs],.6); matched={i:j for i,j in pairs}
        raw_pairs=matches(states,scan['circles'],.6); raw_match={i:j for i,j in raw_pairs}
        for i,name in enumerate(names):
            o=obs[matched[i]] if i in matched else None
            score=None;velerr=None
            if o is not None:
                e=np.asarray(o['mean'])-states[i]; velerr=float(np.linalg.norm(e[2:])); score=float(e@np.linalg.solve(np.asarray(o['covariance']),e))
            records.append({'stamp':s['stamp'],'id':name,'visibility': ('fully_occluded' if full and i==1 else 'partially_occluded' if overlap and i==1 else 'clear'),
                            'raw':i in raw_match,'tracked':o is not None,'status':o.get('status') if o else None,
                            'track_id':o.get('id') if o else None,'uid':o.get('upstream_uid') if o else None,
                            'pos_error':float(np.linalg.norm(np.asarray(o['mean'])[:2]-states[i][:2])) if o else None,
                            'velocity_error':velerr,'nees':score,'visibility_complete':s.get('visibility_complete')})
    rear=[r for r in records if r['id']=='r3_b']
    hidden=[r for r in rear if r['visibility']!='clear']
    out={'target_frames':len(records),'rear_occlusion_start':hidden[0]['stamp'] if hidden else None,
         'rear_occlusion_end':hidden[-1]['stamp'] if hidden else None}
    short=[r for r in records if r['visibility']=='clear' or r['status']=='coasting']
    scored=[r for r in short if r['nees'] is not None];
    out['visible_or_coasting']={'expected':len(short),'matched':len(scored),'match_rate':len(scored)/len(short) if short else None,
        'position_rmse_m':float(np.sqrt(np.mean([r['pos_error']**2 for r in scored]))) if scored else None,
        'nees_95_coverage_matched':float(np.mean([r['nees']<=chi2.ppf(.95,4) for r in scored])) if scored else None,
        'coasting_samples':sum(r['status']=='coasting' for r in scored)}
    if hidden:
        visible=[r for r in rear if r['stamp']>hidden[-1]['stamp'] and r['visibility']=='clear']
        baseline=visible[0]['stamp'] if visible else None
        detection=next((r for r in visible if r['raw']),None)
        tracked=next((r for r in visible if r['tracked'] and r['status']=='active'),None)
        stable=None
        for i in range(max(0,len(visible)-2)):
            segment=visible[i:i+3]
            if all(x['tracked'] and x['status']=='active' and x['velocity_error'] is not None and x['velocity_error']<.15 for x in segment) and len({x['track_id'] for x in segment})==1:
                stable=segment[-1];break
        out['recovery']={'clear_start':baseline,'raw_detection_delay_s':detection['stamp']-baseline if detection and baseline else None,
            'active_track_delay_s':tracked['stamp']-baseline if tracked and baseline else None,
            'stable_velocity_delay_s':stable['stamp']-baseline if stable and baseline else None,
            'criterion':'3 consecutive active frames, same local ID, velocity error < 0.15 m/s; truth velocity uses central 0.3 s',
            'before_ids':sorted({str((r['track_id'],r['uid'])) for r in rear if r['stamp']<hidden[0]['stamp'] and r['tracked']}),
            'after_ids':sorted({str((r['track_id'],r['uid'])) for r in visible if r['tracked']}),
            'occlusion_incomplete_fraction':float(np.mean([not r['visibility_complete'] for r in hidden]))}
    return out


def main():
    p=argparse.ArgumentParser();p.add_argument('input');p.add_argument('--output',required=True);a=p.parse_args()
    out=evaluate([json.loads(x) for x in Path(a.input).read_text().splitlines()]);Path(a.output).write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))

if __name__=='__main__':main()
