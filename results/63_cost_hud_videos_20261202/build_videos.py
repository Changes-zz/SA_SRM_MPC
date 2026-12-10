"""Derived videos only. End-anchor original captures to simulation log time."""
from pathlib import Path
import bisect, json, math, subprocess, hashlib
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
SRC=ROOT/'results/62_crossing_horizon_sweep_20261202'
FPS=20
RUNS=['T2.0_N20','opt_dt02_T4.0_N20','opt_dt02_T5.0_N25','T3.0_N30','T5.0_N50','T7.0_N70','T9.0_N90']
KEYS=['goal','control','risk','slack','total']
COLORS=['70E8AA','CCD2E0','FFE06D','64AFFF','FFFFFF'] # ASS BGR

def probe(path):
    return json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration:stream=width,height,nb_frames,codec_name','-of','json',str(path)],text=True))
def stamp(t):
    t=max(0,round(t*100));return f'{t//360000}:{t//6000%60:02}:{t//100%60:02}.{t%100:02}'
def text_event(start,end,x,y,text,size=27,color='FFFFFF'):
    return f'Dialogue: 0,{stamp(start)},{stamp(end)},Default,,0,0,0,,{{\\an7\\pos({x},{y})\\fs{size}\\1c&H{color}&}}{text}\n'
def rect(start,end,x,y,w,h,color):
    return f'Dialogue: 0,{stamp(start)},{stamp(end)},Default,,0,0,0,,{{\\an7\\pos({x},{y})\\1c&H{color}&\\p1}}m 0 0 l {w:.1f} 0 {w:.1f} {h} 0 {h}{{\\p0}}\n'
def num(x):
    return f'{x:.3g}' if abs(x)>=10000 else f'{x:,.3f}'
def encode(args,path):
    if path.exists():return
    subprocess.run(['ffmpeg','-nostdin','-v','error','-n',*args,'-an','-c:v','libx264','-threads','2','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],check=True)

def single(run):
    d=SRC/'runs'/run/'crossing'; raw=SRC/'runs'/run/'videos/crossing_rviz.mp4'
    rec=json.loads((d/'recording.json').read_text());trial=json.loads((d/'trial.json').read_text())
    events=[json.loads(s) for s in (d/'controller.jsonl').read_text().splitlines()]
    results=[e for e in events if e['event']=='result'];states=[e for e in events if e['event']=='state']
    rs=[e['ros'] for e in results];ss=[e['ros'] for e in states]
    rtf=rec['measured_rtf'];duration=float(probe(raw)['format']['duration'])
    end=rec['goal_reached']['ros']+rec['post_goal_sim_seconds']
    # Capture started before Gazebo. Discard only its pre-simulation lead-in.
    offset=end-duration*rtf
    lead=max(0,-offset/rtf)
    n=trial['horizon'];T=trial['horizon_s'];dt=trial['dt']; count=math.ceil(end*FPS)
    ass=['[Script Info]\nScriptType: v4.00+\nPlayResX: 1280\nPlayResY: 1152\nWrapStyle: 2\n',
      '[V4+ Styles]\nFormat: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding\n',
      'Style: Default,DejaVu Sans Mono,27,&H00FFFFFF,&H00FFFFFF,&H00101822,&H00101822,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1\n',
      '[Events]\nFormat: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text\n']
    audits=[]
    for frame in range(count):
        t=frame/FPS;b=(frame+1)/FPS
        ass.append(text_event(t,b,20,10,f'CROSSING   T={T:.1f}s   N={n}   dt={dt:.2f}s',31))
        idx=bisect.bisect_right(rs,t)-1; si=bisect.bisect_right(ss,t)-1
        state=states[si] if si>=0 else None;r=results[idx] if idx>=0 else None
        v=f'{state["v"]:.3f}' if state else '--'
        latency=f'{1000*r["elapsed"]:.1f}' if r else '--'
        ass.append(text_event(t,b,20,55,f't_sim ~ {t:5.2f}s    v={v} m/s    solve={latency} ms',28,'6464FF' if r and r['elapsed']>.1 else 'FFFFFF'))
        status=('ACCEPTED' if r['accepted'] else 'REJECTED') if r else 'WAITING FOR FIRST PLAN'
        ass.append(text_event(t,b,20,95,f'Latest result: {status}   |   recorded RTF={rtf:.2f}   playback=1x sim',21,'CCD2E0'))
        for col,key in enumerate(KEYS):
            x=20+col*249
            ass.append(text_event(t,b,x,132,('GOAL (RAW)' if key=='goal' else key.upper()) if key!='risk' else 'WEIGHTED RISK',24,COLORS[col]))
            ass.append(text_event(t,b,x,169,num(r['costs'][key]) if r else '--',29,COLORS[col]))
            ass.append(text_event(t,b,x,210,('/N '+num(r['costs'][key]/n)) if r else '/N --',24,COLORS[col]))
        if r:
            costs=r['costs'];parts=[costs[k] for k in KEYS[:4]];total=sum(parts)
            assert math.isclose(total,costs['total'],rel_tol=1e-8,abs_tol=1e-8)
            x=20
            for val,c in zip(parts,COLORS):
                width=1240*max(0,val)/total if total>0 else 0
                if width>0:ass.append(rect(t,b,x,255,width,19,c))
                x+=width
            ass.append(text_event(t,b,20,283,'Share: Goal '+f'{parts[0]/total:5.1%}  |  Control {parts[1]/total:5.1%}  |  Risk {parts[2]/total:5.1%}  |  Slack {parts[3]/total:5.1%}',22))
            if frame%20==0:audits.append(dict(t_sim=t,result_ros=r['ros'],costs=costs,normalized={k:costs[k]/n for k in KEYS}))
    ass_path=OUT/'subtitles'/f'{run}.ass';ass_path.parent.mkdir(exist_ok=True);ass_path.write_text(''.join(ass))
    path=OUT/'videos'/f'{run}_hud.mp4';path.parent.mkdir(exist_ok=True)
    filters=f'trim=start={lead:.9f},setpts={rtf:.12f}*(PTS-STARTPTS),fps={FPS},crop=1280:820:0:92,pad=1280:1152:0:332:color=0x101822,subtitles={ass_path}'
    encode(['-threads','2','-i',str(raw),'-filter_threads','1','-vf',filters,'-frames:v',str(count)],path)
    (OUT/'samples'/f'{run}.json').parent.mkdir(exist_ok=True)
    (OUT/'samples'/f'{run}.json').write_text(json.dumps(audits,indent=2)+'\n')
    print('HUD',run,flush=True)
    return dict(run=run,path=str(path),raw_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),controller_sha256=hashlib.sha256((d/'controller.jsonl').read_bytes()).hexdigest(),measured_rtf=rtf,
                source_sim_offset_s=offset,alignment='end anchor from post_goal_sim_seconds; approximate at capture/ROS frame cadence',media=probe(path))

def combine(name,runs,rows=1):
    clips=[OUT/'videos'/f'{run}_hud.mp4' for run in runs]
    count=max(int(probe(c)['streams'][0]['nb_frames']) for c in clips)
    args=[];filters=[]
    for i,c in enumerate(clips):
        args+=['-threads','1','-i',str(c)]
        filters.append(f'[{i}:v]tpad=stop_mode=clone:stop_duration=200,setpts=PTS-STARTPTS[p{i}]')
    cols=math.ceil(len(runs)/rows)
    layout='|'.join(f'{(i%cols)*1280}_{(i//cols)*1152}' for i in range(len(runs)))
    filters.append(''.join(f'[p{i}]' for i in range(len(runs)))+f'xstack=inputs={len(runs)}:layout={layout}:shortest=1[out]')
    encode([*args,'-filter_complex_threads','1','-filter_complex',';'.join(filters),'-map','[out]','-frames:v',str(count)],OUT/'videos'/name)
    print('COMBINED',name,flush=True)

def main():
    manifest=[single(run) for run in RUNS]
    combine('compare_T2_reference_vs_T4_realtime_hud.mp4',RUNS[:2])
    combine('compare_T2_T4_T5_boundary_hud.mp4',RUNS[:3])
    combine('quad_T3_T5_T7_T9_hud.mp4',RUNS[3:],2)
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
if __name__=='__main__':main()
