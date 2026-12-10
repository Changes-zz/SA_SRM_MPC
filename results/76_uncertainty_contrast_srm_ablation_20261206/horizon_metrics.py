"""Auditable per-trial front passing and horizon telemetry; truth is never extrapolated."""
from pathlib import Path
import json,sys
import numpy as np
from posthoc_metrics import read_jsonl,series,interpolate,supported,linear_duration_below
OUT=Path(__file__).resolve().parent

def cpa(robot,obs,lo,hi):
 rt,rp=robot;ot,op=obs
 if len(rt)<2 or len(ot)<2:return None
 lo=max(lo,rt[0],ot[0]);hi=min(hi,rt[-1],ot[-1])
 if hi<=lo:return None
 g=np.unique(np.r_[lo,hi,rt[(rt>lo)&(rt<hi)],ot[(ot>lo)&(ot<hi)]])
 rel=interpolate(rt,rp,g)-interpolate(ot,op,g);d=np.diff(rel,axis=0);den=np.sum(d*d,axis=1)
 a=np.clip(np.divide(-np.sum(rel[:-1]*d,axis=1),den,out=np.zeros_like(den),where=den>0),0,1)
 mid=(g[:-1]+g[1:])/2;ok=supported(rt,g)&supported(ot,g);valid=ok[:-1]&ok[1:]&supported(rt,mid)&supported(ot,mid)
 if not valid.any():return None
 dist=np.linalg.norm(rel[:-1]+a[:,None]*d,axis=1);i=int(np.argmin(np.where(valid,dist,np.inf)))
 return float(g[i]+a[i]*(g[i+1]-g[i])),float(dist[i]-.5)
def vector_at(obs,t):
 ts,xy=obs;a=max(ts[0],t-.2);b=min(ts[-1],t+.2)
 if b<=a or not all(supported(ts,np.array([a,b,(a+b)/2]))):return None
 v=(interpolate(ts,xy,np.array([b]))[0]-interpolate(ts,xy,np.array([a]))[0])/(b-a)
 return v if np.linalg.norm(v)>=.05 else None
def side(robot,obs,t):
 v=vector_at(obs,t)
 if v is None:return None
 rp=interpolate(*robot,np.array([t]))[0];op=interpolate(*obs,np.array([t]))[0]
 return float((rp-op)@v/np.linalg.norm(v))
def front(recording,metric,scenario):
 lo=metric.get('execution_start_ros');hi=metric.get('execution_end_ros')
 if lo is None or hi is None:return {'error':'missing execution interval'}
 od=[r for r in recording if r.get('type')=='odom'];robot=series(od,lambda r:r['position'][:2]);rt,rp=robot
 if len(rt)<2:return {'error':'insufficient odometry'}
 targets=['r3_a','r3_b'] if scenario=='dual' else ['r3_a']; obs={}
 for target in targets:
  obs[target]=series((r for r in recording if r.get('type')=='truth' and r.get('id')==target and r.get('frame')=='world' and r.get('stamp_basis')!='clock_at_model_states_receipt'),lambda r:r['position'][:2])
 cp={k:cpa(robot,v,lo,hi) for k,v in obs.items()};cp={k:v for k,v in cp.items() if v is not None}
 if not cp:return {'error':'missing supported truth'}
 target=min(cp,key=lambda k:cp[k][1]) if scenario=='dual' else 'r3_a'
 if target not in cp:return {'error':'missing primary target CPA'}
 t,gap=cp[target];s=side(robot,obs[target],t)
 out={'target':target,'t_cpa_ros':t,'cpa_gap_m':gap,'s_cpa_m':s,'cpa_side':'indeterminate' if s is None or s==0 else 'front' if s>0 else 'rear'}
 if scenario!='dual':
  ot,op=obs[target];low=max(lo,rt[0],ot[0]);high=min(hi,rt[-1],ot[-1]);grid=np.unique(np.r_[low,high,rt[(rt>low)&(rt<high)],ot[(ot>low)&(ot<high)]])
  rel=interpolate(rt,rp,grid)-interpolate(ot,op,grid);mid=(grid[:-1]+grid[1:])/2
  valid=supported(rt,grid)&supported(ot,grid);valid=valid[:-1]&valid[1:]&supported(rt,mid)&supported(ot,mid)
  idx=np.flatnonzero((rel[:-1,1]<0)&(rel[1:,1]>=0)&valid)
  if len(idx):
   i=idx[0];cross=float(grid[i]-rel[i,1]*(grid[i+1]-grid[i])/(rel[i+1,1]-rel[i,1]));x=side(robot,obs[target],cross)
   out.update(t_cross_ros=cross,s_cross_m=x,cross_side='turning_near_zero_v' if x is None else 'front' if x>0 else 'rear' if x<0 else 'indeterminate')
  else:out.update(t_cross_ros=None,s_cross_m=None,cross_side='did_not_cross')
 else:out.update(t_cross_ros=None,s_cross_m=None,cross_side='not_applicable')
 end=out['t_cross_ros'] if out['t_cross_ros'] is not None else hi
 times=np.r_[lo,rt[(rt>lo)&(rt<end)],end];times=times[(times>=rt[0])&(times<=rt[-1])]
 if len(times)>=2:
  lateral_times=np.r_[max(lo,rt[0]),rt[(rt>lo)&(rt<hi)],min(hi,rt[-1])];xy=interpolate(rt,rp,lateral_times);out.update(lateral_min_x_m=float(xy[:,0].min()),lateral_max_x_m=float(xy[:,0].max()),max_abs_lateral_x_m=float(abs(xy[:,0]).max()))
  st,sv=series(od,lambda r:r['velocity'][:2]);speed=np.linalg.norm(interpolate(st,sv,times),axis=1);speed[~supported(st,times)]=np.nan
  finite=speed[np.isfinite(speed)];out['robot_speed_min_before_cross_mps']=float(finite.min()) if len(finite) else None
  out['yield_duration_s']=linear_duration_below(times,speed,.10)[0]
 return out

def compute(dest):
 trial=json.loads((dest/'trial.json').read_text());metric=json.loads((dest/'posthoc_metrics.json').read_text());recording,err=read_jsonl(dest/'recording.jsonl');trace,err2=read_jsonl(dest/'controller.jsonl');h=json.loads((OUT/'schedules.json').read_text())[trial['variant']]
 frames=[r for r in trace if r.get('event')=='result'];sig=[];theta=[];terminal=[]
 # Frozen controller logs theta but does not serialize sigma. Reconstruct the
 # exact forecast from the recorded per-plan posterior and state timestamp.
 # This is a post-hoc diagnostic; no controller code or decision is changed.
 sys.path.insert(0,str(OUT/'experiment_src'/'sa_srm_mpc_ros'))
 sys.path.insert(0,str(OUT/'experiment_src'))
 from integration.settings import load_config
 from sa_srm_mpc_ros.srm_shadow import align_prediction
 from risk.adaptive_theta import compute_prediction_uncertainty
 config=load_config(OUT/'configs'/trial['variant']/'integration_config.yaml')
 requests={r['plan_id']:r for r in trace if r.get('event')=='request' and 'plan_id' in r}
 for r in frames:
  a=np.asarray(r.get('sigma',[]),float);b=np.asarray(r.get('theta',[]),float)
  if not a.size and b.size and r.get('plan_id') in requests:
   request=requests[r['plan_id']]
   try:
    forecasts=[align_prediction(o,request['state_stamp'],config,expected_acceleration_std=.4) for o in request.get('obstacles',[])]
    a=np.asarray([compute_prediction_uncertainty(p['cov_states'][:,:2,:2]) for p in forecasts])
   except (ValueError,KeyError):
    a=np.array([])
  if a.ndim==2 and a.shape[1:]==(20,) and a.shape==b.shape and a.shape[0] and np.isfinite(a).all() and np.isfinite(b).all():sig.extend(a);theta.extend(b);terminal.append(bool(np.max(b[:,-1])>=4.999))
 out={'front_pass':front(recording,metric,trial['scenario']),'telemetry_frames':len(terminal),'result_frames':len(frames),'parse_errors':err+err2,'sigma_source':'reconstructed from recorded request posterior using frozen align_prediction'}
 for key in ('goal','control','risk','slack','total'):
  x=[float(r['costs'][key])/20 for r in frames if isinstance(r.get('costs'),dict) and isinstance(r['costs'].get(key),(int,float))];out['mean_'+key+'_per_step']=float(np.mean(x)) if x else None
 for key in ('dynamic_slack_cost','static_slack_cost'):
  x=[float(r[key])/20 for r in frames if isinstance(r.get(key),(int,float))];out['mean_'+key+'_per_step']=float(np.mean(x)) if x else None
 retries=[r for r in frames if str(r.get('message','')).startswith('status8_scaled_retry; ')];out.update(status8_retry_count=len(retries),status8_retry_rate=len(retries)/len(frames) if frames else None)
 if sig:
  a=np.asarray(sig);b=np.asarray(theta);d=.6+np.sqrt(4.605170186)*a;time=np.cumsum(h)
  profile=[{'k':k,'lookahead_s':float(time[k]),'sigma_median_m':float(np.median(a[:,k])),'sigma_p90_m':float(np.percentile(a[:,k],90)),'d_req_median_m':float(np.median(d[:,k])),'d_req_p90_m':float(np.percentile(d[:,k],90)),'theta_median':float(np.median(b[:,k])),'theta_p90':float(np.percentile(b[:,k],90))} for k in range(20)]
  saturated=[x['lookahead_s'] for x in profile if x['theta_median']>=4.999]
  out.update(profile=profile,sigma_end_median_m=float(np.median(a[:,-1])),sigma_end_p95_m=float(np.percentile(a[:,-1],95)),d_req_end_median_m=float(np.median(d[:,-1])),theta_saturation_all_pct=float(np.mean(b>=4.999)*100),theta_saturation_terminal_pct=float(np.mean(terminal)*100),first_saturated_lookahead_s=min(saturated) if saturated else None)
 else:out.update(profile=[],sigma_end_median_m=None,sigma_end_p95_m=None,d_req_end_median_m=None,theta_saturation_all_pct=None,theta_saturation_terminal_pct=None,first_saturated_lookahead_s=None)
 return out
if __name__=='__main__':
 p=Path(sys.argv[1]);(p/'horizon_metrics.json').write_text(json.dumps(compute(p),indent=2,allow_nan=False)+'\n')
