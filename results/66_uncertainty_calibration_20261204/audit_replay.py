#!/usr/bin/env python3
"""Independent bookkeeping audit of replay fidelity and online classifications."""
import sys
sys.dont_write_bytecode=True
from analyze import *
def audit():
 audits=[];timeline=[]
 for e in manifest():
  if e['split']=='diagnostic_only':continue
  d=load(e);tr=d['truth'];recorded={round(r['stamp'],6):r for r in d['rows'] if r['type']=='scene' and r.get('valid')}
  tracker=LidarTracks(dt=.1,horizon=1,measurement_std=.1,acceleration_std=.4,max_age=.3,gate=.35,min_radius=.2,max_coast_age=.7,max_lost_age=2.5,v_turn_allowance=.5)
  classifier=StaticClassifier(radius_sigma=.3);poserrors=[];coverrors=[];counts=defaultdict(int)
  for t,cs,sensor in d['prep']:
   out=tracker.update(t,cs,sensor_xy=sensor,roi_radius=6.);classifier.update(out['obstacles']);r=recorded.get(round(t,6))
   counts['replay_frames']+=1
   available=[n for n in tr.names if tr.at(n,np.array([t]))[2][0]]
   roi=[n for n in available if np.linalg.norm(tr.at(n,np.array([t]))[0][0]-np.array(sensor))<=6.]
   opairs,ofp,ofn=tr.match(t,[o['mean'][:2] for o in out['obstacles']]);onames={n for _,n,_ in opairs}
   counts['supported_truth_object_frames']+=len(available);counts['truth_in_6m_roi_object_frames']+=len(roi)
   counts['replay_unmatched_posterior_object_frames']+=ofp;counts['truth_without_replay_confirmed_track_object_frames']+=ofn
   counts['roi_truth_without_replay_confirmed_track_object_frames']+=sum(n not in onames for n in roi)
   counts['replay_zero_confirmed_frames']+=not bool(out['obstacles'])
   if r is None:counts['no_valid_online_scene_same_stamp']+=1;continue
   online=r.get('obstacles',[])+r.get('static_track_estimates',[]);offline=out['obstacles'];counts['online_tracks']+=len(online);counts['replay_tracks']+=len(offline)
   if online and offline:
    cost=np.array([[np.linalg.norm(np.array(a['mean'])[:2]-np.array(b['mean'])[:2]) for b in online] for a in offline])
    for i,j in zip(*linear_sum_assignment(cost)):
     if cost[i,j]>.35:continue
     poserrors.append(float(cost[i,j]));coverrors.append(float(np.max(np.abs(np.array(offline[i]['covariance'])-online[j]['covariance']))))
   pairs,fp,fn=tr.match(t,[o['mean'][:2] for o in online]);static_ids={o['id'] for o in r.get('static_track_estimates',[])}
   for i,n,err in pairs:
    if n=='r3_static':continue
    _,v,ok=tr.at(n,np.array([t]));speed=float(np.linalg.norm(v[0]));o=online[i]
    timeline.append(dict(trial_id=e['id'],scene=e['scene'],regime=e['regime'],stamp=t,truth_id=n,truth_speed_mps=speed,moving_as_static=o['id'] in static_ids,coasting=o.get('status')=='coasting',low_speed=speed<.07,cruise=speed>=.12))
  audits.append(dict(trial_id=e['id'],**counts,matched_online_replay=len(poserrors),position_error_rmse_m=float(np.sqrt(np.mean(np.square(poserrors)))) if poserrors else None,position_error_max_m=max(poserrors) if poserrors else None,covariance_max_abs_error=max(coverrors) if coverrors else None,exact_posterior_matches=sum(a<1e-12 and b<1e-12 for a,b in zip(poserrors,coverrors))))
 fields=list(dict.fromkeys(k for r in audits for k in r));csvwrite('replay_fidelity_audit.csv',[{k:r.get(k) for k in fields} for r in audits]);csvwrite('online_classification_timeline.csv',timeline)
 summaries=[]
 for scene in ['crossing','mixed','dual','occlusion']:
  for regime in ['nominal','impaired']:
   for speedgroup in ['all','low_speed','cruise']:
    rows=[r for r in timeline if r['scene']==scene and r['regime']==regime and (speedgroup=='all' or r[speedgroup])]
    summaries.append(dict(scene=scene,regime=regime,speedgroup=speedgroup,n=len(rows),moving_as_static_fraction=float(np.mean([r['moving_as_static'] for r in rows])) if rows else None,coasting_fraction=float(np.mean([r['coasting'] for r in rows])) if rows else None))
 csvwrite('online_classification_summary.csv',summaries)
 dump('replay_fidelity_summary.json',dict(total_matched_posteriors=sum(r['matched_online_replay'] for r in audits),exact_matches=sum(r['exact_posterior_matches'] for r in audits),max_mean_position_difference_m=max(r['position_error_max_m'] or 0 for r in audits),max_covariance_abs_difference=max(r['covariance_max_abs_error'] or 0 for r in audits),missing_online_scan_frames=sum(r.get('no_valid_online_scene_same_stamp',0) for r in audits),bitwise_online_equivalent=False,missing_inputs=['upstream UID hints','scan-based clear-region evidence','receipt/TF scheduling and rejected-frame trace']))
 print('AUDIT',json.loads((D/'replay_fidelity_summary.json').read_text()))
if __name__=='__main__':audit()
