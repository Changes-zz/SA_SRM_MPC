from pathlib import Path
import json, subprocess
P=Path(__file__).resolve().parent
variants=['C0_base','C1_g3','C5_g6_s2000']
scenes=['crossing','dual']
out=P/'videos';out.mkdir(exist_ok=True)
font='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
timings={}
for scene in scenes:
 for variant in variants:
  d=P/'runs'/f'{variant}_{scene}'
  trace=[json.loads(s) for s in (d/'trial/controller.jsonl').open()]
  request=next(x for x in trace if x.get('event')=='request')
  frames=[json.loads(s) for s in (d/'capture_frames.jsonl').open()]
  frame=min(frames,key=lambda x:abs(x['steady']-request['steady']))['frame']
  probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration','-of','json',str(d/'native_rviz.mp4')]))
  timings[f'{variant}_{scene}']={'start_frame':frame,'start_seconds':frame/20,'duration_after_start':float(probe['format']['duration'])-frame/20}
(P/'assembly_timing.json').write_text(json.dumps(timings,indent=2)+'\n')
for scene in scenes:
 inputs=[];filters=[]
 duration=max(timings[f'{v}_{scene}']['duration_after_start'] for v in variants)
 for i,v in enumerate(variants):
  d=P/'runs'/f'{v}_{scene}'
  inputs += ['-i',str(d/'native_rviz.mp4')]
  start=timings[f'{v}_{scene}']['start_seconds']
  end=timings[f'{v}_{scene}']['duration_after_start']
  filters.append(f"[{i}:v]trim=start={start},setpts=PTS-STARTPTS,scale=960:526,pad=960:566:0:40:black,drawtext=fontfile={font}:text='{scene.upper()}  |  {v}':x=16:y=8:fontsize=24:fontcolor=white,tpad=stop_mode=clone:stop_duration={duration},drawtext=fontfile={font}:text='RECORDING ENDED - LAST FRAME':x=16:y=530:fontsize=20:fontcolor=white:box=1:boxcolor=black@0.8:enable='gte(t,{end})',trim=duration={duration}[v{i}]")
 filters.append('[v0][v1][v2]hstack=inputs=3[v]')
 subprocess.run(['ffmpeg','-hide_banner','-loglevel','warning','-y',*inputs,'-filter_complex',';'.join(filters),'-map','[v]','-an','-c:v','libx264','-threads','4','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(out/f'{scene}_comparison.mp4')],check=True)
for v in variants:
 inputs=[];filters=[]
 for i,scene in enumerate(scenes):
  d=P/'runs'/f'{v}_{scene}';inputs+=['-i',str(d/'native_rviz.mp4')]
  start=timings[f'{v}_{scene}']['start_seconds']
  filters.append(f"[{i}:v]trim=start={start},setpts=PTS-STARTPTS,pad=1920:1090:0:40:black,drawtext=fontfile={font}:text='{scene.upper()}  |  {v}':x=20:y=8:fontsize=24:fontcolor=white[v{i}]")
 filters.append('[v0][v1]concat=n=2:v=1:a=0[v]')
 subprocess.run(['ffmpeg','-hide_banner','-loglevel','warning','-y',*inputs,'-filter_complex',';'.join(filters),'-map','[v]','-an','-c:v','libx264','-threads','4','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(out/f'{v}.mp4')],check=True)
subprocess.run(['ffmpeg','-hide_banner','-loglevel','warning','-y','-i',str(out/'crossing_comparison.mp4'),'-i',str(out/'dual_comparison.mp4'),'-filter_complex','[0:v][1:v]concat=n=2:v=1:a=0[v]','-map','[v]','-c:v','libx264','-threads','4','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(out/'all_comparison.mp4')],check=True)
