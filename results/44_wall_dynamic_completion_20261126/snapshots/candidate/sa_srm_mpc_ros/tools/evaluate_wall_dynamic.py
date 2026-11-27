#!/usr/bin/env python3
"""Offline wall/cylinder audit; truth is never used by the controller."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from lidar_evaluate import truth_at, matches
from evaluate_wall_smoke import evaluate as wall_audit, occupied_boxes
from evaluate_lidar_closed_loop import minimum_linear_gap


def wall_blocks(sensor, target, boxes):
    """Vectorized segment/AABB intersection, including closed wall faces."""
    sensor,target=np.asarray(sensor),np.asarray(target)
    delta=target-sensor;parallel=np.abs(delta)<1e-12
    safe=np.where(parallel,1.,delta)
    t0=(boxes[:,:2]-sensor)/safe;t1=(boxes[:,2:]-sensor)/safe
    near=np.minimum(t0,t1);far=np.maximum(t0,t1)
    near[:,parallel]=-np.inf;far[:,parallel]=np.inf
    outside=np.any(parallel & ((sensor<boxes[:,:2])|(sensor>boxes[:,2:])),axis=1)
    hit=(np.maximum(np.max(near,axis=1),0.)<=np.minimum(np.min(far,axis=1),1.)) & ~outside
    return bool(np.any(hit))


def visible(sensor, state, states, boxes):
    delta=state[:2]-sensor;distance=np.linalg.norm(delta)
    if distance<.4 or distance>6.:return False
    perpendicular=np.array([-delta[1],delta[0]])/distance
    for offset in (-.18,0.,.18):
        target=state[:2]+offset*perpendicular
        if wall_blocks(sensor,target,boxes):continue
        ray=target-sensor;den=ray@ray;blocked=False
        for other in states:
            if other is state:continue
            fraction=float((other[:2]-sensor)@ray/den)
            if 0<fraction<1 and np.linalg.norm(other[:2]-(sensor+fraction*ray))<.2:
                blocked=True;break
        if not blocked:return True
    return False


def evaluate(directory):
    root=Path(directory);summary=wall_audit(root)
    rows=[json.loads(x) for x in (root/'recording.jsonl').read_text().splitlines()]
    trial=json.loads((root/'trial.json').read_text());truth=defaultdict(list)
    # Prefer source-stamped plugin observations over ModelStates receipt time.
    for r in rows:
        if r['type']=='truth' and r.get('frame')=='world' and r.get('stamp_basis')!='clock_at_model_states_receipt':
            truth[r['id']].append((r['stamp'],r['position']))
    indexed={}
    for name,values in truth.items():
        values.sort(key=lambda x:x[0]);ts=np.array([v[0] for v in values]);xy=np.array([v[1] for v in values]);unique=np.r_[True,np.diff(ts)>1e-9]
        indexed[name]=(ts[unique],xy[unique])
    boxes=occupied_boxes(np.loadtxt(root/'map.txt',dtype=int))
    raw={round(r['stamp'],6):r for r in rows if r['type']=='raw'}
    frames=[r for r in rows if r['type']=='scene' and r.get('valid')]
    stats=Counter();classification=defaultdict(Counter);radii=[];errors=[];nees=[];timeline=[]
    for scene in frames:
        scan=raw.get(round(scene['stamp'],6))
        if scan is None:continue
        names=[];states=[]
        for name,values in indexed.items():
            state=truth_at(values,scene['stamp'])
            if state is not None:names.append(name);states.append(state)
        sensor=np.asarray(scan['sensor_world']);obs=scene.get('obstacles',[])+scene.get('static_track_estimates',[])
        labels=['dynamic']*len(scene.get('obstacles',[]))+['static']*len(scene.get('static_track_estimates',[]))
        paired={i:j for i,j in matches(states,[o['mean'] for o in obs],.6)}
        paired_raw={i:j for i,j in matches(states,scan['circles'],.6)}
        eligible=[visible(sensor,state,states,boxes) for state in states]
        settled=scene['stamp']>=4.
        if settled and len(names)==len(indexed):
            stats['settled_frames']+=1
            matched_dynamic={j for i,j in paired.items() if labels[j]=='dynamic'}
            unmatched=[j for j in range(len(obs)) if labels[j]=='dynamic' and j not in matched_dynamic]
            false=len(unmatched)
            stats['unmatched_dynamic_samples']+=false;stats['frames_with_unmatched_dynamic']+=bool(false)
            for j in unmatched:
                center=np.asarray(obs[j]['mean'][:2]);radius=float(obs[j]['radius'])
                distance=float(np.min(np.linalg.norm(np.maximum(np.maximum(boxes[:,:2]-center,center-boxes[:,2:]),0.),axis=1)))
                stats['unmatched_dynamic_near_wall_samples']+=distance<=radius+.1
            stats['static_capacity_omitted']+=scene.get('diagnostics',{}).get('static_capacity_omitted',0)
            stats['dynamic_capacity_omitted']+=scene.get('diagnostics',{}).get('dynamic_capacity_omitted',0)
        elif settled:
            stats['truth_incomplete_frames']+=1
        for i,name in enumerate(names):
            o=obs[paired[i]] if i in paired else None
            if settled and o is not None:
                classification[name][labels[paired[i]]]+=1
                if o.get('status')=='coasting':classification[name]['coasting']+=1
                if name=='r3_static' and labels[paired[i]]=='dynamic' and o.get('status')=='active':
                    classification[name]['active_static_as_dynamic']+=1
                if name!='r3_static' and labels[paired[i]]=='static':classification[name]['moving_as_static']+=1
            if settled and eligible[i]:
                stats['visible_truth_samples']+=1;stats['visible_matched']+=o is not None
                near=sum(np.linalg.norm(np.asarray(c[:2])-states[i][:2])<=.6 for c in scan['circles'])
                stats['visible_raw_single']+=near==1;stats['visible_raw_split']+=near>1
                if i in paired_raw:radii.append(scan['circles'][paired_raw[i]][2])
                if o is not None:
                    error=np.asarray(o['mean'])-states[i];errors.append(float(np.linalg.norm(error[:2])))
                    try:
                        value=float(error@np.linalg.solve(np.asarray(o['covariance']),error))
                        if np.isfinite(value) and value>=0:nees.append(value)
                    except np.linalg.LinAlgError:pass
            if name=='r3_a':
                timeline.append({'stamp':scene['stamp'],'wall_visible':not wall_blocks(sensor,states[i][:2],boxes),
                    'visible_approx':eligible[i], 'matched':o is not None,
                    'status':o.get('status') if o else None,'track_id':o.get('id') if o else None,
                    'visibility_complete':scene['visibility_complete'],
                    'coasting_count':scene.get('diagnostics',{}).get('coasting_count',0),
                    'occlusion_count':scene.get('occlusion_count',0)})
    odom=[(r['stamp'],r['position']) for r in rows if r['type']=='odom']
    gaps={name:minimum_linear_gap(odom,values,.5) for name,values in truth.items()}
    trace=[json.loads(x) for x in (root/'controller.jsonl').read_text().splitlines()] if (root/'controller.jsonl').exists() else []
    rejected=[r for r in trace if r.get('event')=='result' and not r.get('accepted')]
    limits=[r for r in trace if r.get('event')=='lidar_speed_limit']
    leases=[r['data'][7] for r in rows if r['type']=='lease' and len(r.get('data',[]))>=9]
    speeds=[float(np.linalg.norm(r['velocity'])) for r in rows if r['type']=='odom']
    transitions=[]
    for a,b in zip(timeline,timeline[1:]):
        if a['wall_visible']!=b['wall_visible']:transitions.append({'stamp':b['stamp'],'visible':b['wall_visible']})
    summary.update(scenario=trial.get('scenario'),speed_limit_mps=trial['speed_limit_mps'],
        dynamic_gap_estimate_m=gaps,perception_counts={k:int(v) for k,v in stats.items()},
        classification_matches={k:dict(v) for k,v in classification.items()},
        fitted_radius_p50_m=float(np.median(radii)) if radii else None,
        fitted_radius_p95_m=float(np.percentile(radii,95)) if radii else None,
        matched_position_rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
        matched_nees_samples=len(nees),matched_nees_95_coverage=float(np.mean(np.array(nees)<=chi2.ppf(.95,4))) if nees else None,
        wall_visibility_transitions=transitions, speed_limit_events=limits,
        first_dynamic_match_stamp=next((r['stamp'] for r in timeline if r['matched']),None),
        coasting_frames=sum(r['status']=='coasting' for r in timeline),
        active_after_coast=sum(a['status']=='coasting' and b['status']=='active' for a,b in zip(timeline,timeline[1:])),
        reacquired_after_missing=sum(not a['matched'] and b['status']=='active' for a,b in zip(timeline,timeline[1:])),
        commanded_speed_max_mps=max(leases,default=None), measured_speed_max_mps=max(speeds,default=None))
    summary['rejection_reasons']=dict(Counter(r.get('reason','unspecified') for r in rejected))
    summary['successful_status_rejected_with_raw_violation']=sum(
        r.get('status')==0 and isinstance(r.get('raw_violation'),(float,int)) and r['raw_violation']>1e-6 for r in rejected)
    summary['truth_position_ranges']={name:{'min_xy':values[1].min(axis=0).tolist(),
        'max_xy':values[1].max(axis=0).tolist()} for name,values in indexed.items()}
    summary['last_target_speed_limit_mps']=limits[-1]['target_limit'] if limits else trial['speed_limit_mps']
    summary['speed_limit_recovery_events']=sum(r['target_limit']>=trial['speed_limit_mps']-1e-9 for r in limits)
    summary['limitations']=[v for v in summary['limitations']
                            if not v.startswith(('Static wall-only','Visibility stays incomplete'))]
    summary['limitations'].extend([
        'Visibility eligibility approximates 2D walls and other 0.2 m discs with three target rays; partial visibility can still prevent a circle fit.',
        'NEES and classification proportions apply only to gated matched samples; misses, splits and unmatched dynamics are reported separately.',
        'A matched radius includes the extractor enlargement; true cylinder radius is 0.2 m.',
        'Capacity sums count obstacle-frame omissions, not unique objects.',
        'Normal static ROI exclusion does not set the visibility flag; complete means no known local omission/coasting, not omniscient visibility behind walls.',
    ])
    (root/'occlusion_timeline.json').write_text(json.dumps(timeline,indent=2)+'\n')
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory',type=Path);args=p.parse_args()
    result=evaluate(args.directory);(args.directory/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
