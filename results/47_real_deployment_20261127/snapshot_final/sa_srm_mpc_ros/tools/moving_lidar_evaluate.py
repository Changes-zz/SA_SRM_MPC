#!/usr/bin/env python3
"""Evaluate a moving truth-control/lidar-shadow trial against aligned Gazebo truth."""
import json,math,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np
from scipy.stats import chi2
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lidar_evaluate import truth_at,matches


def evaluate(path):
    rows=[json.loads(x) for x in Path(path).read_text().splitlines()]; types=Counter(r['type'] for r in rows)
    truth=defaultdict(list); odom=[]
    for r in rows:
        if r['type']=='truth' and r.get('frame')=='world': truth[r['id']].append((r['stamp'],r['position']))
        if r['type']=='odom': odom.append(r)
    idx={}
    for name,v in truth.items():
        v.sort(key=lambda x:x[0]);ts=np.array([x[0] for x in v]);keep=np.r_[True,np.diff(ts)>0];idx[name]=(ts[keep],np.array([x[1] for x in v])[keep])
    odom.sort(key=lambda r:r['stamp'])
    moving=[r for r in odom if np.linalg.norm(r['velocity'])>.025]
    if not moving:return {'error':'no measured robot motion','record_counts':dict(types)}
    start,end=moving[0]['stamp'],moving[-1]['stamp']; raw={round(r['stamp'],6):r for r in rows if r['type']=='raw'}
    stats=Counter();classification=defaultdict(Counter);err=[];nees=[];coast=0;uid=defaultdict(Counter); dist=defaultdict(list);diag=Counter(); diag_first=None; scene_times=[]; pose=[]
    for o in odom:
        if start<=o['stamp']<=end:
            pose.append(o['position'])
            for name,v in idx.items():
                gt=truth_at(v,o['stamp'])
                if gt is not None:dist[name].append(float(np.linalg.norm(np.array(o['position'])-gt[:2])))
    for s in rows:
        if s['type']!='scene' or not start<=s.get('stamp',-1)<=end:continue
        stats['scenes']+=1;stats['valid']+=bool(s.get('valid'));stats['incomplete']+=not s.get('visibility_complete',False)
        scene_times.append(s['stamp'])
        if diag_first is None: diag_first = {k:s.get('diagnostics',{}).get(k,0) for k in ('tf_timeout','queue_overflow','clock_reset')}
        for key in ('tf_timeout','queue_overflow','clock_reset'): diag[key]=max(diag[key],s.get('diagnostics',{}).get(key,0))
        stats['truncated']+=bool(s.get('diagnostics',{}).get('truncated'))
        scan=raw.get(round(s['stamp'],6))
        if scan is None:stats['no_raw_alignment']+=1;continue
        names=[];states=[]
        for name,v in idx.items():
            gt=truth_at(v,s['stamp'])
            if gt is not None and .4<=np.linalg.norm(gt[:2]-scan['sensor_world'])<=6.:names.append(name);states.append(gt)
        obs=s.get('obstacles',[])+s.get('static_track_estimates',[]);labels=['dynamic']*len(s.get('obstacles',[]))+['static']*len(s.get('static_track_estimates',[]))
        paired={i:j for i,j in matches(states,[o['mean'] for o in obs],.6)}
        for i,name in enumerate(names):
            sensor=np.array(scan['sensor_world']); u=states[i][:2]-sensor; d=np.linalg.norm(u); bearing=math.atan2(u[1],u[0]);half=math.asin(min(1.,.2/d));occluded=False
            for j,other in enumerate(states):
                if i==j:continue
                v=other[:2]-sensor;dd=np.linalg.norm(v)
                if dd>=d:continue
                delta=abs(math.atan2(math.sin(bearing-math.atan2(v[1],v[0])),math.cos(bearing-math.atan2(v[1],v[0]))))
                if delta < half+math.asin(min(1.,.2/dd)):occluded=True
            matched=i in paired; o=obs[paired[i]] if matched else None
            eligible=not occluded or (matched and o.get('status')=='coasting')
            if eligible:
                stats['eligible']+=1
                if matched:
                    stats['eligible_matched']+=1; e=np.array(o['mean'])-states[i]; cov=np.array(o['covariance']);err.append(float(np.linalg.norm(e[:2])))
                    try:
                        z=float(e@np.linalg.solve(cov,e))
                        if math.isfinite(z) and z>=0:nees.append(z)
                    except np.linalg.LinAlgError:pass
                    coast+=int(o.get('status')=='coasting')
            if matched:
                classification[name][labels[paired[i]]]+=1
                if s['stamp']>=start+3:classification[name]['after3_'+labels[paired[i]]]+=1
                uid[name][str((o.get('id'),o.get('upstream_uid')))]+=1
    a=np.array(pose); displacement=float(np.linalg.norm(a[-1]-a[0])) if len(a)>1 else 0.
    return {'record_counts':dict(types),'motion_span_s':[start,end],'motion_duration_s':end-start,'net_displacement_m':displacement,
            'scene_frames':stats['scenes'],'valid_scene_frames':stats['valid'],'valid_fraction':stats['valid']/stats['scenes'] if stats['scenes'] else None,
            'visibility_incomplete_frames':stats['incomplete'],'raw_alignment_missing':stats['no_raw_alignment'],'truncated_frames':stats['truncated'],
            'bridge_diagnostic_max':dict(diag), 'bridge_diagnostic_delta_motion':{k:diag[k]-(diag_first or {}).get(k,0) for k in ('tf_timeout','queue_overflow','clock_reset')},
            'max_scene_stamp_gap_s':float(max(np.diff(scene_times))) if len(scene_times)>1 else None, 'visible_or_coasting':{'expected':stats['eligible'],'matched':stats['eligible_matched'],
            'matching_fraction':stats['eligible_matched']/stats['eligible'] if stats['eligible'] else None,
            'position_rmse_m':float(np.sqrt(np.mean(np.square(err)))) if err else None,'nees_samples':len(nees),
            'nees_95_coverage':float(np.mean(np.array(nees)<=chi2.ppf(.95,4))) if nees else None,'coasting_samples':coast},
            'classification_matches':{k:dict(v) for k,v in classification.items()},'identity_matches':{k:dict(v) for k,v in uid.items()},
            'min_truth_center_distance_m':{k:min(v) for k,v in dist.items() if v},
            'assumptions':{'truth_velocity':'central 0.3 s difference; static ModelStates uses receipt clock','visibility':'ideal circular projection only',
            'classification':'matching detections only, first 3 s also reported separately','nees':'matched samples only; missing targets separately counted',
            'tf_timeout_counter':'bridge counter includes stale scan/source and TF timeout, not TF failures alone',
            'ttc_topk':'three-object scenes do not force Top-K truncation; absence of truncation is not a stress test'}}

if __name__=='__main__':
    r=evaluate(sys.argv[1]);Path(sys.argv[2]).write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
