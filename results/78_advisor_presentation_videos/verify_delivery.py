"""Decode videos, create genuine keyframe previews and integrity receipts."""
from pathlib import Path
import json,subprocess,hashlib,sys
import numpy as np
P=Path(__file__).resolve().parent;R=P.parents[1]
def load(p):return json.loads(p.read_text())
def save(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def event_time(trial):
 d=P/'runs'/trial;m=load(d/'media_telemetry.json')
 if m['trigger_elapsed_s'] is not None:return max(0,m['trigger_elapsed_s']+.25)
 data=[json.loads(s) for s in (d/'recording.jsonl').read_text().splitlines()]
 robot=[x for x in data if x['type']=='odom'];truth=[x for x in data if x['type']=='truth' and x['id']=='r3_a']
 rt=np.asarray([x['stamp'] for x in robot]);rp=np.asarray([x['position'][:2] for x in robot]);tt=np.asarray([x['stamp'] for x in truth]);tp=np.asarray([x['position'][:2] for x in truth]);grid=np.arange(m['first_request_ros'],m['first_request_ros']+m['duration_s'],.02)
 rr=np.column_stack([np.interp(grid,rt,rp[:,i]) for i in range(2)]);oo=np.column_stack([np.interp(grid,tt,tp[:,i]) for i in range(2)]);return float(grid[np.argmin(np.linalg.norm(rr-oo,axis=1))]-m['first_request_ros'])
def main():
 delivery=[]
 for v in sorted((P/'videos').glob('*.mp4')):
  info=load(v.with_suffix(v.suffix+'.json'));probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','stream=codec_name,width,height,r_frame_rate,nb_frames,duration:format=duration,size','-of','json',str(v)],text=True))
  logfile=P/'logs'/(v.name+'.decode.log')
  with logfile.open('w') as f:r=subprocess.run(['ffmpeg','-hide_banner','-v','error','-xerror','-threads','2','-i',str(v),'-f','null','-'],stdout=f,stderr=subprocess.STDOUT)
  assert r.returncode==0,(v,logfile)
  events=[event_time(t) for t in info['inputs']];event=min(events) if 'blackout' in v.name else events[0]
  previews=[]
  for label,t in [('start',0),('event',event),('end',float(probe['format']['duration'])-.1)]:
   png=P/'previews'/(v.stem+'_'+label+'.png');subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-threads','2','-ss',str(t),'-i',str(v),'-frames:v','1',str(png)],check=True);previews.append(dict(label=label,time_s=t,path=str(png.relative_to(P))))
  if 'blackout' in v.name:
   for trial in info['inputs']:
    m=load(P/'runs'/trial/'media_telemetry.json');t=max(0,m['trigger_elapsed_s']+.2);label='blackout_'+m['variant']
    png=P/'previews'/(v.stem+'_'+label+'.png');subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-threads','2','-ss',str(t),'-i',str(v),'-frames:v','1',str(png)],check=True);previews.append(dict(label=label,time_s=t,path=str(png.relative_to(P))))
  delivery.append(dict(path=str(v.relative_to(P)),sha256=sha(v),probe=probe,full_decode_passed=True,previews=previews))
  print('VERIFIED',v.name,flush=True)
 # Native captures and individual panels are independently decodable too.
 intermediates=[]
 for v in sorted([*(P/'runs').glob('*/native_rviz.mp4'),*(P/'panels').glob('*.mp4')]):
  log=P/'logs'/('decode_'+v.parent.name+'_'+v.name+'.log')
  with log.open('w') as f:r=subprocess.run(['ffmpeg','-hide_banner','-v','error','-xerror','-threads','2','-i',str(v),'-f','null','-'],stdout=f,stderr=subprocess.STDOUT)
  assert r.returncode==0,(v,log)
  probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','stream=codec_name,width,height,nb_frames,duration','-of','json',str(v)],text=True))
  if v.name=='native_rviz.mp4':
   anchors=sum(1 for s in (v.parent/'capture_frames.jsonl').read_text().splitlines() if s)
   assert int(probe['streams'][0]['nb_frames'])==anchors,(v,anchors,probe)
  intermediates.append(dict(path=str(v.relative_to(P)),probe=probe,full_decode_passed=True))
 frozen=load(P/'frozen_inputs_sha256.json');changed_inputs=[s for s,h in frozen.items() if sha(P/s)!=h]
 tracked=load(P/'tracked_snapshot.json');changed_tracked=[s for s,h in tracked.items() if not (R/s).is_file() or sha(R/s)!=h]
 diff=subprocess.check_output(['git','diff','--no-ext-diff','HEAD'],cwd=R,text=True);status=subprocess.check_output(['git','status','--porcelain','--untracked-files=no'],cwd=R,text=True)
 (P/'logs/final_git_diff.txt').write_text(diff);(P/'logs/final_git_status_tracked.txt').write_text(status)
 assert not changed_inputs and not changed_tracked and not diff and not status,(changed_inputs,changed_tracked,status)
 save(P/'delivery_verification.json',dict(deliverables=delivery,decoded_intermediates=intermediates,tracked_files_checked=len(tracked),changed_tracked_files=changed_tracked,changed_frozen_inputs=changed_inputs,git_diff_empty=not diff,git_tracked_status_clean=not status,head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=R,text=True).strip()))
if __name__=='__main__':main()
