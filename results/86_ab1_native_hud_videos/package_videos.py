from pathlib import Path
import json, subprocess

P = Path(__file__).resolve().parent
OUT = P / 'videos'
OUT.mkdir(exist_ok=True)
font = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
summary = []
for scene in ('crossing', 'dual', 'mixed'):
    d = P / 'runs' / ('AB1_synergy_mid_' + scene)
    trace = [json.loads(line) for line in (d / 'trial/controller.jsonl').open()]
    request = next(event for event in trace if event.get('event') == 'request')
    frames = [json.loads(line) for line in (d / 'capture_frames.jsonl').open()]
    first_request_frame = min(frames, key=lambda frame: abs(frame['steady'] - request['steady']))['frame']
    start = max(0, first_request_frame / 20 - 1.0)
    label = f'{scene.upper()} | AB1_synergy_mid | impaired'
    vf = (f"trim=start={start},setpts=PTS-STARTPTS,pad=1920:1090:0:40:black,"
          f"drawtext=fontfile={font}:text='{label}':x=20:y=8:fontsize=24:fontcolor=white")
    subprocess.run(['ffmpeg','-hide_banner','-loglevel','warning','-y',
        '-i',str(d/'native_rviz.mp4'),'-vf',vf,'-an','-c:v','libx264',
        '-threads','4','-preset','veryfast','-crf','19','-pix_fmt','yuv420p',
        '-movflags','+faststart',str(OUT/(scene+'.mp4'))],check=True)
    metrics=json.loads((d/'trial/posthoc_metrics.json').read_text())
    ticks=[e for e in trace if e.get('event')=='watchdog_tick' and isinstance(e.get('ros'),(int,float))
           and isinstance(e.get('steady'),(int,float)) and e['ros']>=metrics['first_request_ros']]
    rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
    summary.append(dict(scene=scene,seed={'crossing':4401,'dual':4501,'mixed':4601}[scene],
        safe_arrival=metrics['safe_arrival'],arrival_s=metrics['arrival_s'],
        min_circle_gap_m=metrics['min_circle_gap_m'],min_wall_gap_m=metrics['min_wall_gap_m'],
        terminal_goal_error_m=metrics['terminal_goal_error_m'],active_rtf=rtf,
        validity=metrics['validity'],first_request_frame=first_request_frame,clip_start_s=start))
(P/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
inputs=[]
for scene in ('crossing','dual','mixed'): inputs += ['-i',str(OUT/(scene+'.mp4'))]
subprocess.run(['ffmpeg','-hide_banner','-loglevel','warning','-y',*inputs,
    '-filter_complex','[0:v][1:v][2:v]concat=n=3:v=1:a=0[v]', '-map','[v]',
    '-c:v','libx264','-threads','4','-preset','veryfast','-crf','19',
    '-pix_fmt','yuv420p','-movflags','+faststart',str(OUT/'AB1_all_scenes.mp4')],check=True)
