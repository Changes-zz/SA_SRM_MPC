"""Actual run telemetry + simulation-clock resampling of genuine RViz captures."""
from pathlib import Path
import json,math,re,bisect,subprocess,sys
import numpy as np
import cv2
from PIL import Image,ImageDraw,ImageFont
P=Path(__file__).resolve().parent;FPS=20;W=1920;H=1080
def load(p):return json.loads(p.read_text())
def rows(p):
 result=[]
 for s in p.read_text().splitlines():
  try:result.append(json.loads(s))
  except json.JSONDecodeError:pass
 return result
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def endpoint(x):
 a=x or []
 if not a:return None
 return max(float(row[-1]) if isinstance(row,list) else float(row) for row in a)
def metadata(d):
 tr=rows(d/'controller.jsonl');m=load(d/'posthoc_metrics.json');req=next(x for x in tr if x['event']=='request');goals=[x for x in tr if x['event']=='goal_reached'];end=goals[0] if goals else next(x for x in reversed(tr) if x.get('event')=='state')
 t0=req['ros'];duration=end['ros']-t0;gap=min(x for x in [m['min_circle_gap_m'],m['min_wall_gap_m']] if x is not None)
 result='SAFE' if m['safe_arrival'] else 'COLLISION' if gap<0 else 'UNSAFE ARRIVAL' if m['successful_arrival'] else 'TIMEOUT'
 actual_rtf=duration/(end['steady']-req['steady'])
 raw=(d/'simulation.log').read_text();trigger=re.search(r'EXP77_TRIGGER scan_stamp=([\d.]+)',raw)
 trigger=float(trigger[1]) if trigger else None
 telemetry=[]
 for r in tr:
  if r.get('event')!='result':continue
  sigma=endpoint(r.get('sigma_end'))
  if sigma is None:sigma=endpoint(r.get('sigma'))
  theta=endpoint(r.get('theta_end'))
  if theta is None:theta=endpoint(r.get('theta'))
  telemetry.append(dict(t=r['ros']-t0,plan_id=r['plan_id'],worker_ms=r['elapsed']*1000,sigma_end=sigma,theta_end=theta,costs=r.get('costs',{}),accepted=r.get('accepted'),status=r.get('status')))
 states=[dict(t=r['ros']-t0,v=r['v']) for r in tr if r.get('event')=='state']
 scenes=[dict(t=r['stamp']+.05-t0,coasting=any(o.get('status')=='coasting' for o in r.get('obstacles',[])),visibility=r.get('visibility_complete')) for r in rows(d/'recording.jsonl') if r.get('type')=='scene' and r.get('stamp',0)>0]
 scenes.sort(key=lambda x:x['t'])
 anchors=rows(d/'clock.jsonl');a=np.asarray([[x['ros'],x['steady']] for x in anchors]);frames=rows(d/'capture_frames.jsonl');fs=np.asarray([x['steady'] for x in frames])
 out=dict(trial_id=d.name,variant=load(d/'trial.json')['variant'],horizon_s=round(load(d/'trial.json')['horizon_s'],4),N=20,first_request_ros=t0,duration_s=duration,result=result,arrival_s=m['arrival_s'],min_gap_m=gap,min_circle_gap_m=m['min_circle_gap_m'],min_wall_gap_m=m['min_wall_gap_m'],worker_p95_ms=m['worker_p95_ms'],measured_rtf=actual_rtf,raw_posthoc_rtf=m['rtf'],trigger_ros=trigger,trigger_elapsed_s=None if trigger is None else trigger-t0,telemetry=telemetry,states=states,scenes=scenes,capture_frames=len(frames),capture_fps_measured=(len(frames)-1)/(fs[-1]-fs[0]),max_capture_interval_s=float(np.max(np.diff(fs))),clock_interval_max_s=float(np.max(np.diff(a[:,1]))))
 targets=t0+np.arange(math.ceil(duration*FPS)+1)/FPS
 targets=np.minimum(targets,end['ros']);steady=np.interp(targets,a[:,0],a[:,1]);idx=np.searchsorted(fs,steady);idx=np.clip(idx,1,len(fs)-1);idx-=abs(fs[idx-1]-steady)<abs(fs[idx]-steady)
 out['frame_alignment_max_error_s']=float(np.max(abs(fs[idx]-steady)))
 save(d/'media_telemetry.json',out);save(d/'simulation_frame_map.json',dict(fps=FPS,first_request_ros=t0,frame_indices=idx.tolist(),target_ros=targets.tolist(),maximum_capture_match_error_s=out['frame_alignment_max_error_s']))
 return out,idx
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
fonts={n:ImageFont.truetype(FONT,n) for n in [30,34,38,42,46,50,54,58,64]}
WHITE='#edf3ff';MUTED='#adc2df';CYAN='#62d6ff';YELLOW='#ffe16b';RED='#ff6767';GREEN='#68e2a2';BG='#101b2d'
def text(draw,xy,s,size=50,color=WHITE):draw.text(xy,s,font=fonts[size],fill=color)
def fmt(v,n=2):return '--' if v is None or not math.isfinite(v) else f'{v:.{n}f}'
def last(seq,t):
 i=bisect.bisect_right([x['t'] for x in seq],t)-1
 return seq[max(0,i)] if i>=0 else {}
def paint(frame,m,t,finished=False,width=1920):
 narrow=width==1280
 im=Image.new('RGB',(width,H),BG);draw=ImageDraw.Draw(im)
 title=f'T = {m["horizon_s"]:.1f} s   N = 20' if m['variant'].startswith('T') else {'adaptive':'ADAPTIVE','theta0':'FIXED θ = 0','no_srm':'NO SRM  λR = 0'}[m['variant']]+'  |  T=2 s / N=20'
 text(draw,(28,12),title,42 if narrow else 58,CYAN)
 if not narrow:text(draw,(1390,26),'CROSSING / IMPAIRED',34,MUTED)
 r=last(m['telemetry'],t);v=last(m['states'],t).get('v');wk=r.get('worker_ms')
 text(draw,(28,87),f't_sim {t:05.2f} s   v {fmt(v)} m/s',34 if narrow else 50)
 text(draw,(820 if narrow else 1170,87),f'worker {fmt(wk,1)} ms',34 if narrow else 50,RED if wk is not None and wk>85 else GREEN)
 sigma=r.get('sigma_end');theta=r.get('theta_end')
 # This is the exact configured constant, including intervals with no target.
 if m['variant']=='theta0':theta=0.
 sat=theta is not None and theta>=4.999999
 text(draw,(28,151),f'σ_end {fmt(sigma,3)} m   θ_end {fmt(theta)}',42 if narrow else 54,YELLOW if sat else WHITE)
 if sat:
  bx=1060 if narrow else 1335
  draw.rounded_rectangle((bx,148,bx+165,211),radius=10,fill='#a63e16');text(draw,(bx+25,147),'SAT',54,YELLOW)
 costs=r.get('costs',{});text(draw,(28,223),f'Goal {fmt(costs.get("goal"))}   Risk {fmt(costs.get("risk"))}   Slack {fmt(costs.get("slack"))}',34 if narrow else 46,MUTED)
 # Remove RViz menu/status bars only; all visible geometry is native RViz.
 scene=Image.fromarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB)).crop((300,99,1620,999) if narrow else (28,99,1892,999))
 scene.thumbnail((width-8,680),Image.LANCZOS);im.paste(scene,((width-scene.width)//2,290+(680-scene.height)//2))
 draw=ImageDraw.Draw(im);trig=m.get('trigger_elapsed_s');black=trig is not None and trig<=t<trig+.35
 coast=last(m['scenes'],t).get('coasting',False)
 if black or coast:
  label='BLACKOUT / COASTING' if black and coast else 'BLACKOUT  0.35 s' if black else 'COASTING'
  box=draw.textbbox((0,0),label,font=fonts[58]);bw=box[2]+50
  draw.rounded_rectangle(((width-bw)//2,301,(width+bw)//2,379),radius=10,fill='#9d3018' if black else '#75510d')
  text(draw,((width-bw)//2+25,302),label,58,YELLOW)
 draw.rectangle((0,975,width,H),fill='#183529' if finished and m['result']=='SAFE' else '#492625' if finished else '#19263d')
 if finished:
  label=m['result'];label+=f'   arrival {m["arrival_s"]:.2f} s' if m['arrival_s'] is not None else f'   end {m["duration_s"]:.2f} s'
  text(draw,(28,979),label,38 if narrow else 42,GREEN if m['result']=='SAFE' else RED)
  text(draw,(28,1030),f'min_gap {m["min_gap_m"]:+.3f} m | P95 {m["worker_p95_ms"]:.1f} ms | RTF {m["measured_rtf"]:.3f}',30 if narrow else 38)
 else:
  text(draw,(28,980),'LIVE RViz  •  1× SIMULATION TIME',34 if narrow else 42,CYAN)
  text(draw,(28,1031),'noise 0.01 m + delay 0.05 s' if narrow else 'noise 0.01 m + delay 0.05 s  |  blue: driven / green: MPC',30 if narrow else 34,MUTED)
 return im
def render(d,width=1920):
 m,idx=metadata(d);out=P/'panels'/((('triple_' if width==1280 else '')+d.name)+'.mp4');cap=cv2.VideoCapture(str(d/'native_rviz.mp4'));assert cap.isOpened()
 cmd=['ffmpeg','-y','-hide_banner','-loglevel','warning','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{width}x{H}','-framerate',str(FPS),'-i','pipe:0','-an','-c:v','libx264','-preset','veryfast','-crf','18','-threads','3','-pix_fmt','yuv420p','-movflags','+faststart',str(out)]
 with (P/'logs'/('render_'+d.name+'.log')).open('w') as log:
  proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=log);current=-1;frame=None
  try:
   # Two-second hold gives final results time to be read.
   for k in range(len(idx)+2*FPS):
    target=int(idx[min(k,len(idx)-1)])
    while current<target:
     ok,fr=cap.read();assert ok,(d,current,target);frame=fr;current+=1
    im=paint(frame,m,min(k/FPS,m['duration_s']),finished=k>=len(idx)-1,width=width)
    proc.stdin.write(im.tobytes())
  finally:proc.stdin.close();cap.release()
  assert proc.wait()==0
 print('RENDERED',d.name,flush=True)
def combine(name,ids,quad=False):
 paths=[P/'panels'/((('triple_' if len(ids)==3 else '')+x)+'.mp4') for x in ids];ds=[load(P/'runs'/x/'media_telemetry.json')['duration_s']+2 for x in ids];duration=max(ds);cmd=['ffmpeg','-y','-hide_banner','-loglevel','warning']
 for p in paths:cmd+=['-i',str(p)]
 filters=[]
 for i in range(len(ids)):
  scale=''
  filters.append(f'[{i}:v]{scale}tpad=stop_mode=clone:stop_duration={duration-ds[i]+1:.4f},trim=duration={duration:.4f},setsar=1[v{i}]')
 if quad:filters+=['[v0][v1][v2][v3]xstack=inputs=4:layout=0_0|1920_0|0_1080|1920_1080[out]']
 else:filters+=[''.join(f'[v{i}]' for i in range(len(ids)))+f'hstack=inputs={len(ids)}[out]']
 cmd+=['-filter_complex_threads','2','-filter_complex',';'.join(filters),'-map','[out]','-an','-c:v','libx264','-threads','4','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart','-t',str(duration),str(P/'videos'/name)]
 with (P/'logs'/(name+'.render.log')).open('w') as f:subprocess.run(cmd,stderr=f,check=True)
 save(P/'videos'/(name+'.json'),dict(inputs=ids,duration_s=duration,alignment='First control request = t_sim 0; native frames resampled by measured /clock and per-frame monotonic timestamps; 20 fps; 1x simulation time',command=cmd))
 print('COMPOSITE',name,flush=True)
def main():
 ids=[e['entry']['trial_id'] for e in load(P/'recording_manifest.json')['entries']]
 if len(sys.argv)>1:
  for x in sys.argv[1:]:render(P/'runs'/ids[int(x)])
  return
 for x in ids:
  if not (P/'panels'/(x+'.mp4')).exists():render(P/'runs'/x)
 for x in ids[4:]:
  if not (P/'panels'/('triple_'+x+'.mp4')).exists():render(P/'runs'/x,1280)
 combine('horizon_quad_T2_T3_T3.2_T4.mp4',ids[:4],True)
 combine('horizon_side_T2_vs_T4.mp4',[ids[0],ids[3]])
 combine('blackout_compare_adaptive_vs_theta0_vs_nosrm.mp4',ids[4:])
 combine('blackout_side_adaptive_vs_theta0.mp4',ids[4:6])
if __name__=='__main__':main()
