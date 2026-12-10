#!/usr/bin/env python3
"""Pure offline uncertainty calibration. No ROS, Gazebo, or main-source writes."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json,sys,csv,hashlib,time,math
sys.dont_write_bytecode=True
from pathlib import Path
from collections import defaultdict
import numpy as np
from scipy.optimize import linear_sum_assignment
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent; ROOT=D.parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros')]
from sa_srm_mpc_ros.lidar_tracks import LidarTracks
from sa_srm_mpc_ros.lidar_scene_policy import wall_supported_circle_indices,refine_fragmented_circles,StaticClassifier
from prediction.kalman_filter import transition_matrix,acceleration_process_covariance
from risk.adaptive_theta import adaptive_theta
TAU=np.arange(1,33)*.1; C90=-2*np.log(.1); K90=np.sqrt(C90)

def dump(name,x): (D/name).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False))
def csvwrite(name,rows):
 rows=list(rows)
 if not rows:return
 with (D/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def readlines(p):
 with p.open() as f:return [json.loads(l) for l in f if l.strip()]
def manifest():
 out=[]
 for family in ['58_fragmented_lidar_geometry_20261129','65_stage4_nonuniform_validation_20261203']:
  for regime in ['nominal','impaired']:
   for p in sorted((ROOT/'results'/family/regime).glob('*/recording.jsonl')):
    scene=p.parent.name.rsplit('_',1)[0]
    split='train' if regime=='nominal' and scene in ('crossing','mixed') else 'heldout'
    out.append(dict(id=f'{family[:2]}_{regime}_{p.parent.name}',family=family[:2],regime=regime,scene=scene,split=split,path=str(p.relative_to(ROOT))))
 for family in ['63_realtime_n20_horizon_eval_20261202','64_nonuniform_n20_eval_20261202']:
  for p in sorted((ROOT/'results'/family).rglob('recording.jsonl')):
   trial=json.loads(p.with_name('trial.json').read_text());scene=trial.get('scenario',p.parent.name)
   out.append(dict(id=f'{family[:2]}_{p.parent.parent.name}_{p.parent.name}',family=family[:2],regime='additional',scene=scene,split='diagnostic_only',path=str(p.relative_to(ROOT))))
 assert sum(x['split']=='train' for x in out)==12
 assert sum(x['split']=='heldout' for x in out)==20
 return out

class Truth:
 def __init__(self,rows):
  self.arr={};self.receipt=[]
  for name in sorted({r['id'] for r in rows if r['type']=='truth'}):
   rec={float(r['stamp']):r['position'] for r in rows if r['type']=='truth' and r['id']==name}
   t=np.array(sorted(rec));p=np.array([rec[x] for x in t]);v=np.gradient(p,t,axis=0) if len(t)>1 else p*0
   self.arr[name]=(t,p,v)
  self.names=list(self.arr)
 def at(self,name,ts):
  t,p,v=self.arr[name];ts=np.asarray(ts);valid=(ts>=t[0])&(ts<=t[-1]);j=np.clip(np.searchsorted(t,ts),1,len(t)-1);valid &= (t[j]-t[j-1])<=.25
  # interp values outside support are deliberately masked; never scored.
  pos=np.stack([np.interp(ts,t,p[:,k]) for k in range(2)],axis=-1)
  vel=np.stack([np.interp(ts,t,v[:,k]) for k in range(2)],axis=-1)
  return pos,vel,valid
 def match(self,ts,points,gate=.35):
  if len(points)==0:return [],0,sum(bool(self.at(n,np.array([ts]))[2][0]) for n in self.names)
  pp=[];names=[]
  for n in self.names:
   p,v,ok=self.at(n,np.array([ts]))
   if ok[0]:pp.append(p[0]);names.append(n)
  if not pp:return [],len(points),0
  cost=np.linalg.norm(np.array(points)[:,None,:]-np.array(pp)[None,:,:],axis=-1)
  pairs=[(i,names[j],float(cost[i,j])) for i,j in zip(*linear_sum_assignment(cost)) if cost[i,j]<=gate]
  return pairs,len(points)-len(pairs),len(names)-len(pairs)

def load(entry):
 rows=readlines(ROOT/entry['path']);tr=Truth(rows);raw=sorted((r for r in rows if r['type']=='raw'),key=lambda r:r['stamp']);seen=set();prep=[]
 stats=dict(raw_frames=len(raw),raw_tf_failure=sum(r['type']=='raw_tf_failure' for r in rows),duplicate_raw_stamps=0,raw_circles=0,processed_circles=0,wall_removed=0,refined=0,raw_unmatched=0,truth_without_raw=0,truth_frames_evaluable=0)
 rawerr=[];posterr=[]
 for r in raw:
  stamp=r['stamp']
  if stamp<=0 or stamp in seen:stats['duplicate_raw_stamps']+=1;continue
  seen.add(stamp);orig=r['circles'];circles=[(c[0],c[1],max(c[2:])) for c in orig];enlarge=[max(0.,c[2]-c[3]) if len(c)>3 else 0.05 for c in orig];segs=r.get('segment_endpoints',[]);sensor=r.get('sensor_world',[0.,-1.])
  idx=set(wall_supported_circle_indices(circles,segs,sensor));filtered=[c for i,c in enumerate(circles) if i not in idx];pads=[c for i,c in enumerate(enlarge) if i not in idx]
  refined=refine_fragmented_circles(filtered,segs,pads,.2)
  stats['raw_circles']+=len(orig);stats['wall_removed']+=len(idx);stats['processed_circles']+=len(refined);stats['refined']+=sum(np.linalg.norm(np.array(a[:2])-b[:2])>1e-9 for a,b in zip(refined,filtered))
  pairs,fp,fn=tr.match(stamp,[c[:2] for c in circles]);stats['raw_unmatched']+=fp;stats['truth_without_raw']+=fn;stats['truth_frames_evaluable']+=1
  for i,n,e in pairs:rawerr.append((e,n))
  prep.append((stamp,refined,sensor))
 return dict(meta=entry,rows=rows,truth=tr,prep=prep,stats=stats,rawerr=rawerr)

# Same 0.1s CV prediction algebra, vectorized only for offline evaluation.
def forecast(means,covs,q):
 n=len(means);A=np.array([transition_matrix(t) for t in TAU]);Q=acceleration_process_covariance(.1,q);base=np.zeros((4,4));F=transition_matrix(.1);Qs=[]
 for _ in TAU:base=F@base@F.T+Q;Qs.append(base.copy())
 mu=np.einsum('tij,nj->nti',A,means)
 cov=np.einsum('tij,njk,tlk->ntil',A,covs,A)+np.array(Qs)[None]
 return mu[:,:,:2],cov[:,:,:2,:2]

def replay(data,R,q,offset=None):
 tracks=LidarTracks(dt=.1,horizon=1,measurement_std=R,acceleration_std=q,max_age=.3,gate=.35,min_radius=.2,max_coast_age=.7,max_lost_age=2.5,v_turn_allowance=.5)
 classifier=StaticClassifier(radius_sigma=.3);post=[];counts=defaultdict(int)
 for k,(stamp,circles,sensor) in enumerate(data['prep']):
  shift=np.zeros(2) if offset is None else offset(stamp,k)
  circles=[(c[0]+shift[0],c[1]+shift[1],c[2]) for c in circles]
  scene=tracks.update(stamp,circles,sensor_xy=np.asarray(sensor)+shift,roi_radius=6.)
  dynamic,_=classifier.update(scene['obstacles']);dyn={o['id'] for o in dynamic}
  for o in scene['obstacles']:
   post.append((stamp,np.array(o['mean']),np.array(o['covariance']),o['id'] not in dyn,o['status']=='coasting',o['radius']))
  counts['tentative_sum']+=scene['tentative_count'];counts['lost_sum']+=scene['occlusion_count']
 return evaluate(data,post,q,counts)

def actual(data):
 p=ROOT/data['meta']['path'];requests=[r for r in readlines(p.with_name('controller.jsonl')) if r.get('event')=='request']
 posts=[]
 for req in requests:
  # Align posterior to actual decision time exactly as online: one elapsed CV step.
  for o in req.get('obstacles',[]):
   if 'mean' not in o or not o.get('valid',True):continue
   t=float(req.get('state_stamp',req['ros']));elapsed=t-float(o['stamp']);m=np.array(o['mean']);P=np.array(o['covariance'])
   if elapsed<0:continue
   if elapsed>1e-12:F=transition_matrix(elapsed);m=F@m;P=F@P@F.T+acceleration_process_covariance(elapsed,o.get('acceleration_std',.4))
   posts.append((t,m,P,False,o.get('status')=='coasting',o.get('radius',.2)))
 return evaluate(data,posts,.4)

def evaluate(data,post,q,counts=None):
 tr=data['truth'];means=[];covs=[];times=[];names=[];static=[];coast=[];radii=[];count=defaultdict(int);count.update(counts or {})
 bystamp=defaultdict(list)
 for r in post:bystamp[r[0]].append(r)
 for t,items in bystamp.items():
  pairs,fp,fn=tr.match(t,[r[1][:2] for r in items]);count['posterior_unmatched']+=fp;count['truth_without_posterior']+=fn;count['posterior_frames']+=1;count['posterior_count']+=len(items)
  for i,n,e in pairs:
   a=items[i];times.append(t);means.append(a[1]);covs.append(a[2]);names.append(n);static.append(a[3]);coast.append(a[4]);radii.append(a[5])
 if not times:return {'count':dict(count),'n':0}
 means=np.array(means);covs=np.array(covs);times=np.array(times);names=np.array(names);mu,P=forecast(means,covs,q)
 truth=np.zeros_like(mu);vel=np.zeros_like(mu);valid=np.zeros(mu.shape[:2],bool);vnow=np.zeros((len(times),2))
 for n in tr.names:
  ids=np.where(names==n)[0];pos,v,ok=tr.at(n,times[ids,None]+TAU[None]);truth[ids]=pos;vel[ids]=v;valid[ids]=ok
  vnow[ids]=tr.at(n,times[ids])[1]
 e=mu-truth;dist=np.linalg.norm(e,axis=-1);lam=np.linalg.eigvalsh(P)[...,-1];mahal=np.einsum('nti,ntij,ntj->nt',e,np.linalg.inv(P),e)
 speed=np.linalg.norm(vnow,axis=-1);direction=np.divide(vnow,speed[:,None],out=np.zeros_like(vnow),where=speed[:,None]>.01)
 along=np.einsum('nti,ni->nt',e,direction);cross=e[:,:,0]*(-direction[:,1,None])+e[:,:,1]*direction[:,0,None]
 moving=names!='r3_static';low=(speed<.07)&moving;cruise=(speed>=.12)&moving
 count['matched_posteriors']=len(times);count['future_unsupported']=int((~valid).sum());count['nearzero_direction_excluded']=int((speed<=.01).sum());count['moving_as_static']=int(np.sum(np.array(static)&moving));count['moving_posteriors']=int(moving.sum());count['coasting_posteriors']=int(np.sum(coast))
 return dict(n=len(times),count=dict(count),dist=dist,lam=lam,mahal=mahal,valid_all=valid,valid=valid&(~np.array(static))[:,None],along=along,cross=cross,direction_valid=speed>.01,low=low,cruise=cruise,moving=moving,static=np.array(static),coast=np.array(coast),radius=np.array(radii),speed=speed,times=times)

def summarize(results,mode,split):
 good=[r for r in results if r.get('n',0)]
 if not good:return []
 out=[]
 for j,t in enumerate(TAU):
  dd=np.concatenate([r['dist'][:,j][r['valid'][:,j]] for r in good]);ll=np.concatenate([r['lam'][:,j][r['valid'][:,j]] for r in good]);mm=np.concatenate([r['mahal'][:,j][r['valid'][:,j]] for r in good])
  covs=[np.mean(r['dist'][:,j][r['valid'][:,j]]**2 <=C90*r['lam'][:,j][r['valid'][:,j]]) for r in good if np.any(r['valid'][:,j])]
  row=dict(mode=mode,split=split,tau_s=round(float(t),2),n=len(dd),error_p50_m=float(np.percentile(dd,50)),error_p90_m=float(np.percentile(dd,90)),error_p95_m=float(np.percentile(dd,95)),rmse_m=float(np.sqrt(np.mean(dd**2))),circle90=float(np.mean(dd**2<=C90*ll)),circle90_trial_macro=float(np.mean(covs)),ellipse90=float(np.mean(mm<=C90)),ellipse90_trial_macro=float(np.mean([np.mean(r['mahal'][:,j][r['valid'][:,j]]<=C90) for r in good if np.any(r['valid'][:,j])])),all_track_circle90=float(np.mean(np.concatenate([(r['dist'][:,j]**2<=C90*r['lam'][:,j])[r['valid_all'][:,j]] for r in good]))),sigma_mean_m=float(np.mean(np.sqrt(ll))),theta_mean=float(np.mean(adaptive_theta(np.sqrt(ll)))),theta_saturated_fraction=float(np.mean(np.sqrt(ll)>=.5)),b_center_distance_mean_m=float(.3+.2+.1+K90*np.mean(np.sqrt(ll))))
  for label,key in [('along','along'),('cross','cross')]:
   z=np.concatenate([r[key][:,j][r['valid'][:,j]&r['direction_valid']&r['moving']] for r in good]);row[label+'_rmse_m']=float(np.sqrt(np.mean(z*z))) if len(z) else None
  for label in ['low','cruise','coast','static']:
   z=np.concatenate([r['dist'][:,j][r['valid'][:,j]&r[label]] for r in good]);row[label+'_n']=len(z);row[label+'_rmse_m']=float(np.sqrt(np.mean(z*z))) if len(z) else None
  out.append(row)
 return out

def rank(rows):
 a=np.array([r['circle90_trial_macro'] for r in rows if r['tau_s']<=2]);return dict(target_passed=bool(np.all((a>=.90)&(a<=.96))),coverage_min=float(a.min()),coverage_max=float(a.max()),coverage_mean=float(a.mean()),score=float(np.mean(10*np.maximum(.9-a,0)**2+np.maximum(a-.96,0)**2)))

def main():
 started=time.time();entries=manifest();hashfiles={}
 for e in entries:
  p=ROOT/e['path']
  for f in [p,p.with_name('controller.jsonl'),p.with_name('trial.json')]:hashfiles[str(f.relative_to(ROOT))]=sha(f)
 protected=[p for folder in ['prediction','risk','mpc','integration','sa_srm_mpc_ros/sa_srm_mpc_ros'] for p in (ROOT/folder).glob('*.py')]+[ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml',ROOT/'sa_srm_mpc_ros/tools/scene1_geometry.py']
 protect={str(p.relative_to(ROOT)):sha(p) for p in protected};dump('protected_sha256.json',protect);dump('data_manifest.json',dict(entries=entries,input_sha256=hashfiles,train_trials=12,heldout_trials=20,diagnostic_trials=len(entries)-32))
 datasets=[load(e) for e in entries];dump('schema_audit.json',dict(raw_circle_dimensions=sorted({len(c) for d in datasets for r in d['rows'] if r['type']=='raw' for c in r['circles']}),truth_basis='dynamic source-stamped header; static r3_static receipt-clock, constant location',upstream_ids_available=False,clear_scan_available=False,enlargement_available=True,truth_max_interpolation_gap_s=.25,association_gate_m=.35,source_truth_no_extrapolation=True))
 rawrows=[]
 for d in datasets:
  e=d['meta'];errors=np.array([x[0] for x in d['rawerr']]);rawrows.append(dict(**e,**d['stats'],matched_raw=len(errors),raw_rmse_m=float(np.sqrt(np.mean(errors**2))) if len(errors) else None,raw_p50_m=float(np.percentile(errors,50)) if len(errors) else None,raw_p90_m=float(np.percentile(errors,90)) if len(errors) else None,raw_p95_m=float(np.percentile(errors,95)) if len(errors) else None))
 csvwrite('raw_observation_diagnostics.csv',rawrows)
 train=[d for d in datasets if d['meta']['split']=='train'];held=[d for d in datasets if d['meta']['split']=='heldout'];grid=[];cache={}
 for R in [.02,.03,.05,.08,.10]:
  for q in [.05,.10,.15,.20,.30,.40]:
   results=[replay(d,R,q) for d in train];rows=summarize(results,'grid','train');stats=rank(rows);grid.append(dict(measurement_std_m=R,acceleration_std_mps2=q,**stats));
   if (R,q)==(.1,.4):cache[(R,q)]=(rows,results)
   print('grid',R,q,stats,flush=True)
 grid.sort(key=lambda r:(not r['target_passed'],r['score'],r['measurement_std_m'],r['acceleration_std_mps2']));csvwrite('grid_search_calibration.csv',grid);best=grid[0];R,q=best['measurement_std_m'],best['acceleration_std_mps2'];dump('candidate_parameters.json',dict(selected_on='12 train trials only; equal trial macro coverage per tau',frozen_before_heldout=True,**best,measurement_covariance_m2=[[R*R,0],[0,R*R]],not_deployed=True));print('FROZEN',best,flush=True)
 allrows=[];counts=[];resultsets={};pertrial=[]
 for mode,rr,qq in [('replay_current',.1,.4),('replay_candidate',R,q)]:
  for split,ds in [('train',train),('heldout',held)]:
   results=cache[(rr,qq)][1] if split=='train' and (rr,qq) in cache else [replay(d,rr,qq) for d in ds]
   resultsets[(mode,split)]=results;allrows+=summarize(results,mode,split)
   for d,r in zip(ds,results):
    counts.append(dict(mode=mode,**d['meta'],**r['count']))
    pertrial += [dict(trial_id=d['meta']['id'],**row) for row in summarize([r],mode,split)]
   if split=='heldout':
    for group in ['dual','occlusion','impaired']:
     inds=[i for i,d in enumerate(ds) if (d['meta']['regime']=='impaired' if group=='impaired' else d['meta']['regime']=='nominal' and d['meta']['scene']==group)]
     allrows+=summarize([results[i] for i in inds],mode,'heldout_'+group)
 for split in ['train','heldout','diagnostic_only']:
  ds=[d for d in datasets if d['meta']['split']==split];res=[actual(d) for d in ds];allrows+=summarize(res,'online_controller',split)
  for d,r in zip(ds,res):
   counts.append(dict(mode='online_controller',**d['meta'],**r['count']))
   pertrial += [dict(trial_id=d['meta']['id'],**row) for row in summarize([r],'online_controller',split)]
 # Dict columns vary where no matched posterior exists: normalize.
 fields=list(dict.fromkeys(k for r in counts for k in r));csvwrite('matching_and_tracking_audit.csv',[{k:r.get(k) for k in fields} for r in counts]);csvwrite('current_diagnostics_by_tau.csv',allrows);csvwrite('per_trial_diagnostics_by_tau.csv',pertrial)
 # Freeze-candidate validation subgroup results never alter ranking.
 heldrows=[r for r in allrows if r['mode']=='replay_candidate' and r['split'].startswith('heldout')];csvwrite('heldout_results.csv',heldrows)
 dump('heldout_validation.json',dict(candidate_measurement_std_m=R,candidate_acceleration_std_mps2=q,global_recommendation='REJECT: training target not passed; held-out coverage collapses',subgroups={group:dict(circle90_trial_macro_min=min(r['circle90_trial_macro'] for r in heldrows if r['split']==group and r['tau_s']<=2),circle90_trial_macro_max=max(r['circle90_trial_macro'] for r in heldrows if r['split']==group and r['tau_s']<=2)) for group in ['heldout_dual','heldout_occlusion','heldout_impaired']}))
 # Sensitivity of observed world-coordinate error, not truth relocation. Seeds fixed per trial.
 sensitivity=[];sensds=[d for d in held if d['meta']['regime']=='nominal']
 for mechanism in ['constant_bias','linear_drift','white_noise']:
  for amp in [0.,.05,.1,.2]:
   res=[]
   for di,d in enumerate(sensds):
    rng=np.random.default_rng(20261204+di);angle=rng.uniform(0,2*np.pi);axis=np.array([np.cos(angle),np.sin(angle)]);t0=d['prep'][0][0];t1=d['prep'][-1][0]
    def off(t,k,amp=amp,mechanism=mechanism,axis=axis,t0=t0,t1=t1,rng=rng):
     return amp*axis if mechanism=='constant_bias' else amp*axis*np.clip((t-t0)/max(t1-t0,.1),0,1) if mechanism=='linear_drift' else rng.normal(0,amp/np.sqrt(2),2)
    res.append(replay(d,R,q,off))
   rows=summarize(res,'sensitivity','heldout_nominal');subset=[r for r in rows if r['tau_s']<=2];sensitivity.append(dict(mechanism=mechanism,radial_amplitude_m=amp,circle90=float(np.mean([r['circle90'] for r in subset])),ellipse90=float(np.mean([r['ellipse90'] for r in subset])),rmse_m=float(np.mean([r['rmse_m'] for r in subset])),matched_posteriors=sum(r.get('n',0) for r in res),unmatched_posteriors=sum(r['count'].get('posterior_unmatched',0) for r in res)))
   print('sensitivity',mechanism,amp,flush=True)
 csvwrite('localization_sensitivity.csv',sensitivity)
 # Raw observation error stratification by observation visibility/coasting proximity.
 strata=[]
 for d in datasets:
  scene_by={round(r['stamp'],6):r for r in d['rows'] if r['type']=='scene'}
  bins=defaultdict(list)
  for stamp,cs,sensor in d['prep']:
   pairs,_,_=d['truth'].match(stamp,[c[:2] for c in cs]);sc=scene_by.get(round(stamp,6),{});occluded=sc.get('occlusion_count',0)>0 or sc.get('diagnostics',{}).get('coasting_count',0)>0
   for i,n,err in pairs:bins['occlusion_indicator' if occluded else 'no_occlusion_indicator'].append(err)
  for label,errs in bins.items():strata.append(dict(id=d['meta']['id'],regime=d['meta']['regime'],stratum=label,n=len(errs),rmse_m=float(np.sqrt(np.mean(np.square(errs)))),p95_m=float(np.percentile(errs,95))))
 csvwrite('observation_strata.csv',strata)
 plot(allrows,sensitivity,R,q)
 changed=[p for p,h in protect.items() if sha(ROOT/p)!=h];changed_inputs=[p for p,h in hashfiles.items() if sha(ROOT/p)!=h];dump('source_audit.json',dict(protected_files=len(protect),input_files=len(hashfiles),changed_protected=changed,changed_inputs=changed_inputs,elapsed_s=time.time()-started,offline_only=True));assert not changed and not changed_inputs
 report(best,grid,allrows,rawrows,counts,sensitivity)
 print('DONE seconds',time.time()-started,flush=True)

def plot(rows,sensitivity,R,q):
 plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2,'savefig.dpi':180})
 def select(mode,split):return [r for r in rows if r['mode']==mode and r['split']==split]
 fig,axs=plt.subplots(2,2,figsize=(12,8),sharex=True)
 for ax,split in zip(axs.ravel(),['train','heldout_dual','heldout_occlusion','heldout_impaired']):
  for mode,color,label in [('replay_current','C1','current replay'),('replay_candidate','C0',f'candidate Rstd={R}, q={q}')]:
   rr=select(mode,split);ax.plot(TAU,[r['circle90'] for r in rr],color=color,label=label+' circle');ax.plot(TAU,[r['ellipse90'] for r in rr],color=color,ls='--',label=label+' ellipse')
  ax.axhline(.9,color='black',ls=':',label='90% target');ax.set(title=split,ylabel='Empirical coverage',ylim=(0,1.03));ax.set_xlabel('Prediction horizon tau (s)')
 axs[0,0].legend(fontsize=8);fig.suptitle('Coverage conditional on matched tracks and supported future truth');fig.tight_layout();fig.savefig(D/'fig1_reliability_curves.png');plt.close(fig)
 fig,axs=plt.subplots(2,2,figsize=(12,8));rr=select('online_controller','train')
 for key,label in [('rmse_m','2D RMSE'),('error_p90_m','P90'),('error_p95_m','P95')]:axs[0,0].plot(TAU,[r[key] for r in rr],label=label)
 for key,label in [('along_rmse_m','Along track'),('cross_rmse_m','Cross track')]:axs[0,1].plot(TAU,[r[key] for r in rr],label=label)
 for split in ['train','heldout']:
  rr=select('online_controller',split)
  for key,ls in [('low_rmse_m','-'),('cruise_rmse_m','--')]:axs[1,0].plot(TAU,[r[key] for r in rr],ls=ls,label=split+' '+key.split('_')[0])
 for split in ['train','heldout','diagnostic_only']:
  rr=select('online_controller',split);axs[1,1].plot(TAU,[r['coast_rmse_m'] for r in rr],label=split+' coasting')
 for ax in axs.ravel():ax.set(xlabel='Prediction horizon tau (s)',ylabel='Position error (m)');ax.legend(fontsize=8)
 axs[0,0].set_title('Online controller posterior forecasts');axs[0,1].set_title('Truth velocity direction; speed > 0.01 m/s');axs[1,0].set_title('Moving targets: low <0.07; cruise >=0.12 m/s');axs[1,1].set_title('Coasting indicator, not geometric occlusion oracle')
 fig.tight_layout();fig.savefig(D/'fig2_error_decomposition.png');plt.close(fig)
 fig,axs=plt.subplots(1,3,figsize=(14,4))
 for mode,label in [('replay_current','current replay'),('replay_candidate','candidate replay')]:
  rr=select(mode,'train')
  for ax,key in zip(axs,['sigma_mean_m','b_center_distance_mean_m','theta_mean']):ax.plot(TAU,[r[key] for r in rr],label=label)
 for ax,title in zip(axs,['Mean sigma (m)','b = 0.3 + 0.2 + 0.1 + 2.146 sigma (m)','Mean adaptive theta; max=5']):ax.set(xlabel='tau (s)',title=title);ax.legend(fontsize=8)
 fig.tight_layout();fig.savefig(D/'fig3_theta_sigma_activation.png');plt.close(fig)
 fig,axs=plt.subplots(1,2,figsize=(11,4))
 for mode in ['constant_bias','linear_drift','white_noise']:
  rr=[r for r in sensitivity if r['mechanism']==mode]
  axs[0].plot([r['radial_amplitude_m'] for r in rr],[r['circle90'] for r in rr],'o-',label=mode);axs[1].plot([r['radial_amplitude_m'] for r in rr],[r['rmse_m'] for r in rr],'o-',label=mode)
 axs[0].axhline(.9,color='k',ls=':');axs[0].set(ylabel='Circle 90% empirical coverage',ylim=(0,1.02));axs[1].set(ylabel='Mean horizon RMSE (m)')
 for ax in axs:ax.set_xlabel('Bias / final drift / radial noise RMS (m)');ax.legend(fontsize=8)
 fig.suptitle(f'Candidate Rstd={R}, q={q}: synthetic localization error; held-out nominal dual + occlusion');fig.tight_layout();fig.savefig(D/'fig4_localization_sensitivity.png');plt.close(fig)

def report(best,grid,rows,rawrows,counts,sensitivity):
 R,q=best['measurement_std_m'],best['acceleration_std_mps2'];passed=sum(r['target_passed'] for r in grid)
 lines=['# 预测不确定性纯离线校准（66）','',f'本轮没有启动 ROS/Gazebo，没有修改主线或历史结果。网格 30 组中 **{passed} 组**满足训练集 τ=0.1–2.0 s 每个节点的 90%–96% 等试验权重圆覆盖门槛。',f'训练集冻结排名首位：`measurement_std={R} m, acceleration_std={q} m/s²`，即 `R={R*R:.6f} I m²`。候选训练门槛通过：**{best["target_passed"]}**；仅离线候选，未部署。',f'训练覆盖范围 {best["coverage_min"]:.3%}–{best["coverage_max"]:.3%}。不能把排名第一等同于校准成功；本搜索如无通过项，应扩大模型检验而非强称最优。','', '## 数据与时间口径','', '58 与 65 正式 nominal crossing/mixed 共 12 轮训练；两组 nominal dual/occlusion 12 轮与 impaired 8 轮合计 20 轮留出。63/64 共 24 轮仅额外诊断，未参与候选选择。训练排名文件在任何留出预测评价前写入；留出结果不反馈参数。排序先比较是否每τ通过，再最小化 mean[10·max(0.90−coverage,0)² + max(coverage−0.96,0)²]；欠覆盖惩罚10倍，最后用Rstd/q数值打破平局。', '动态真值由 PoseStamped.header 源时间记录；静态 r3_static 使用接收时钟，其位置恒定。逐 ID 线性插值，只在真值支持区间、相邻样本间隔≤0.25 s 内评分；绝不外推。预测起点与未来都用源时间。controller request 的后验先按请求内机器人状态源时间差用原 CV A/Q 对齐，再执行固定 0.1 s CV 预测到 3.2 s。非均匀日志只作为相同0.1 s离线诊断，未误用0.2 s单步Q。', '真值关联只用于事后评分，不进入 LidarTracks 或 KF：每帧 Hungarian 一对一、0.35 m 门限，起点锁定真值 ID 后未来不重新关联。超门限未匹配观测、无匹配真值对象、未来缺支持分别保存在审计表（raw未匹配可含墙体拟合或真值支持之外，真值无观测可因真实遮挡/ROI，因此不能把计数直接等同检测器语义假阳性/漏检率）；主覆盖率进一步仅统计分类器输出动态通道（即实际使用动态机会约束的后验），已分类为静态的滤波器后验另保留all_track_circle90，不能让静态目标充高动态校准覆盖。moving_as_static单独审计，防止把丢出动态通道误当预测变准。覆盖率是条件于可匹配后验和支持未来真值，不是无条件安全保证。起点门限会排除重度失准轨迹，因此需连同 unmatched 率解读；定位扰动尤其如此。', '', '## 重放与限制','', 'raw.circles 为 [x,y,radius,true_radius]，true_radius 是提取器未膨胀拟合半径，非仿真真值。保留原始 padding=max(radius−true_radius,0)，用现网 wall_supported_circle_indices 和 refine_fragmented_circles 完整预处理。现网 LidarTracks、ObstacleTracking、线性 CV KF、Joseph 更新公式均未修改。输出 horizon=1 只减少无用输出计算，不改变后验；再单独向量化原0.1s CV预测，数学测试验证。StaticClassifier 使用现网阈值和 radius_sigma=.3。','raw日志来自独立录制订阅，未记录桥接器每帧接收时间/时限拒绝信息；离线按扫描源时间处理，因此不复现实时调度、TF等待及源超时筛选。缺失上游 UID 提示和原始 scan 清空区域，重放使用 upstream_ids=None、clear_region=None；因此不能宣称 bitwise 线上复现，失踪恢复/清空退休会不同。所有正式线上后验另行独立分析，现网重放作为受控同源前后对比。未重新拟合圆点云，因为日志没有点云；使用日志已有段端点refine。', '', '## 主要诊断','', '**候选留出失败，不建议部署或改动67基线参数。** 高机动occlusion不能通过全局缩小q解决；后验覆盖与未来多步预测覆盖是不同问题。原“后验95%覆盖100%”不意味着长时域预测过度保守。','', '|数据|raw 匹配中心 RMSE 中位数|最小–最大|','|---|---:|---:|']
 for regime in ['nominal','impaired','additional']:
  vals=[r['raw_rmse_m'] for r in rawrows if r['regime']==regime and r['raw_rmse_m'] is not None];lines.append(f'|{regime}|{np.median(vals):.4f} m|{min(vals):.4f}–{max(vals):.4f} m|')
 lines += ['', '|重放评价集|原始圆覆盖范围|候选圆覆盖范围|候选椭圆覆盖范围|','|---|---:|---:|---:|']
 for split in ['train','heldout_dual','heldout_occlusion','heldout_impaired']:
  a=[r['circle90_trial_macro'] for r in rows if r['mode']=='replay_current' and r['split']==split and r['tau_s']<=2];b=[r['circle90_trial_macro'] for r in rows if r['mode']=='replay_candidate' and r['split']==split and r['tau_s']<=2];c=[r['ellipse90_trial_macro'] for r in rows if r['mode']=='replay_candidate' and r['split']==split and r['tau_s']<=2];lines.append(f'|{split}|{min(a):.1%}–{max(a):.1%}|{min(b):.1%}–{max(b):.1%}|{min(c):.1%}–{max(c):.1%}|')
 lines += ['', '表内覆盖范围统一为逐试验等权宏平均；图和CSV的circle90/ellipse90为按有效后验池化，另提供_macro列，二者不可混比。λmax 圆与 Mahalanobis 椭圆都是二维 90% 标定，χ²₂(.90)=4.60517，开方2.14597；圆包含椭圆，圆覆盖偏高并不等价于椭圆校准。按τ的P50/P90/P95/RMSE、圆/椭圆覆盖、θ、σ和b均见 CSV。b图采用名义机器人0.3+障碍0.2+安全余量0.1；线上每个障碍估计半径不同，因此图是隔离σ贡献的名义半径示意，不等于逐对象在线门槛。', '沿轨/垂轨方向由预测起点真值速度定义；低于0.01 m/s时方向不可辨、从方向分解剔除但仍保留2D误差。移动目标低速<0.07 m/s为折返低速代理，巡航≥0.12 m/s；静态 r3_static 单独排除，不把停障碍误当折返。中间0.07–0.12区间不属于二者。coasting/lost只是遮挡代理，不声称能从缺失scan恢复真实几何遮挡。moving_as_static 是现网分类器把已知移动ID送静态的后验比例；分母及计数见审计表。','', '## 连续几何与离散观测','', 'scene1_geometry 的连续有界余弦路径满足 a_max=v_max²/A：crossing/dual/mixed 为0.25²/1.45=0.04310345 m/s²（均方根仅完整周期时为0.03047875）；occlusion 为0.45²/0.60=0.3375 m/s²。实际Gazebo离散位置更新、发布频率和插值速度不等于连续解析导数，短窗不能直接套完整周期RMS。q 是每步常随机加速度标准差，不是谱密度，也不是物理a_max；二者比值不能单独证明应将Q缩减某一固定倍数。R_std=.1与测量欧氏RMSE比较需考虑二维/一维定义、提取几何和系统偏差。','', '## 定位误差敏感性','', '保持障碍真值不变，只在世界坐标观测和sensor坐标叠加未建模定位误差；三种机制：每轮随机固定方向常偏置、全日志由0线性漂移至给定径向幅值、独立各向同性白噪声（径向RMS为给定值，每轴std=幅值/√2）。参数固定后在nominal dual+occlusion留出集评价，未用于选型。没有修改truth本身、没有真实AMCL误差轨迹，也没有据此给出“真机必须≤某厘米”的精确定位门槛。重度扰动的未匹配数同时输出，不能忽略匹配筛选影响。','', '## 可复现交付','', '`reproduce.sh` 纯离线重建；`test_math.py` 校验向量化CV与原逐步KF、时间支持/无外推、圆包含椭圆、horizon不影响后验等。`data_manifest.json`冻结全部输入SHA256；`protected_sha256.json`与`source_audit.json`证明主线及输入未改。原始结果全部保留，未重跑或挑选试验。分位数/覆盖按帧描述，不将相关时间帧当独立样本推断显著性；每轮汇总后等权宏平均用于训练选型。','', '下一步统计基线仍使用58现网参数；本候选未改变67基线。主线调整、校准参数闭环效果及θ消融需后续配对实验验证。']
 if (D/'replay_fidelity_summary.json').exists():
  fidelity=json.loads((D/'replay_fidelity_summary.json').read_text())
  lines += ['', '## 重放一致性与分类补充审计', '', f"同源现网/重放配对后验 {fidelity['total_matched_posteriors']} 个，其中均值与协方差误差均<1e-12的 {fidelity['exact_matches']} 个；最大位置差 {fidelity['max_mean_position_difference_m']:.4f} m，最大协方差元素差 {fidelity['max_covariance_abs_difference']:.4f}。{fidelity['missing_online_scan_frames']} 个raw扫描时刻无有效线上scene。说明绝大部分重放一致，但缺失UID、scan清空和在线时限不可忽略；详见replay_fidelity_audit.csv。"]
  availability=list(csv.DictReader((D/'replay_fidelity_audit.csv').open()))
  supported=sum(int(r['supported_truth_object_frames']) for r in availability)
  roi=sum(int(r['truth_in_6m_roi_object_frames']) for r in availability)
  missing=sum(int(r['roi_truth_without_replay_confirmed_track_object_frames']) for r in availability)
  zero=sum(int(r['replay_zero_confirmed_frames']) for r in availability)
  lines += ['', f'逐扫描（包含零轨迹扫描）额外审计：源时间有支持的真值对象帧 {supported}，其中6m ROI内 {roi}；ROI内无可匹配已确认重放轨迹的对象帧 {missing}；完全无已确认轨迹的扫描 {zero}。这些计数含遮挡、出生确认与冷启动，不能全部归为检测器漏检；该审计避免只计算非空后验帧的选择偏差。']
  classifications=list(csv.DictReader((D/'online_classification_summary.csv').open()))
  lines += ['', '|场景|nominal移动目标被分类静态的后验比例|','|---|---:|']
  for r in classifications:
   if r['regime']=='nominal' and r['speedgroup']=='all':lines.append(f"|{r['scene']}|{float(r['moving_as_static_fraction']):.2%}|")
  lines += ['', '分母为各场景58+65名义试验中、可匹配到移动真值的已报告后验；不是全部真值时间帧。低速/巡航分层和逐时刻分布另见online_classification_summary.csv与online_classification_timeline.csv。']
 (D/'calibration_report.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':main()
