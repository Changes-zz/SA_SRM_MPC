#!/usr/bin/env python3
"""Align, annotate and package recorded native RViz comparison videos."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
from common import METHODS, TITLES, CONDITIONS, DEFAULT_OUTPUT, seeds_arg, lines

FONT_DIR=Path('/usr/share/fonts/truetype/dejavu')

def first_request_alignment(frames, events, fps):
    if fps <= 0: raise ValueError('fps must be positive')
    request=next((e for e in events if e.get('event')=='request'),None)
    if request is None: raise ValueError('No controller request found')
    if not frames: raise ValueError('No capture frames found')
    frame=min(frames,key=lambda f:abs(float(f['steady'])-float(request['steady'])))['frame']
    return int(frame),max(0.,int(frame)/fps-.5)

def escape_drawtext(text):
    """Escape literal text for a drawtext filter graph (text files are preferred)."""
    # Quoting the value protects separators; apostrophes require leaving the quote.
    return str(text).replace('\\','\\\\\\\\').replace("'", "'\\\\\\''").replace(':',r'\:').replace('%',r'\%')

def fmt(value, unit='', digits=2):
    return 'n/a' if value is None or not isinstance(value,(int,float)) or not math.isfinite(value) else f'{value:.{digits}f}{unit}'

def outcome(m):
    if m.get('safe_arrival'): return 'SAFE'
    gaps=[m.get('min_circle_gap_m'),m.get('min_wall_gap_m')]
    if any(isinstance(v,(int,float)) and v < .02 for v in gaps): return 'COLLISION'
    if m.get('arrived_event') or m.get('successful_arrival'): return 'UNSAFE'
    return 'TIMEOUT'

def labels(method, scenario, seed, condition, metrics):
    noise,delay=CONDITIONS[condition]; state=outcome(metrics)
    arrival=fmt(metrics.get('arrival_s'),'s'); cyl=fmt(metrics.get('min_circle_gap_m'),'m'); wall=fmt(metrics.get('min_wall_gap_m'),'m'); p95=fmt(metrics.get('worker_p95_ms'),'ms',1)
    status=f'{state} {arrival}' if state=='SAFE' else state
    title=TITLES[METHODS.index(method)]
    full=f'{title}  |  {scenario.upper()} (seed {seed}, σ={noise:g}m Δt={delay:g}s)  |  {status} · Cyl {cyl} · Wall {wall} · P95 {p95}'
    short=f'{status} | '+(f'Cyl {cyl}' if state=='SAFE' else f'Wall {wall}')+f' | P95 {p95}'
    return title,short,full

def probe(path):
    data=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration,size:stream=codec_name,pix_fmt,width,height','-of','json',str(path)]))
    stream=next(s for s in data['streams'] if 'width' in s)
    return dict(duration=float(data['format'].get('duration', 0)),size=int(data['format']['size']),**stream)

def ffmpeg(args):
    subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-y','-filter_threads','1','-filter_complex_threads','1',*map(str,args)],check=True)

def font(bold=False):
    path=FONT_DIR/('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')
    return f'fontfile={path}:' if path.is_file() else 'font=Sans:'

def textfile(directory, name, text):
    path=directory/name; path.write_text(text,encoding='utf-8')
    # Paths are escaped for the filter parser, not a shell.
    return str(path).replace('\\',r'\\').replace(':',r'\:').replace("'",r"'\''")

def draw(path, x, y, size=20, color='white', bold=False):
    return f"drawtext={font(bold)}textfile='{path}':expansion=none:x={x}:y={y}:fontsize={size}:fontcolor={color}"

def timer(x,y,size=20,offset=0):
    # PTS is relative to the aligned clip; request occurs 0.5 s into the usual clip.
    return f"drawtext={font()}text='t = %{{eif\\:max(0\\,t-{offset})\\:d}}.%{{eif\\:mod(trunc(max(0\\,t-{offset})*10)\\,10)\\:d}} s':x={x}:y={y}:fontsize={size}:fontcolor=white"

def output_args(path):
    return ['-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',path]

def load_run(base, scene, seed, method, fps):
    dest=base/'runs'/f'{scene}_s{seed}_{method}'; trial=dest/'trial'
    frames=lines(dest/'capture_frames.jsonl'); events=lines(trial/'controller.jsonl')
    frame,start=first_request_alignment(frames,events,fps)
    metrics=json.loads((trial/'posthoc_metrics.json').read_text()); summary=json.loads((trial/'summary.json').read_text())
    if metrics.get('worker_p95_ms') is None: metrics['worker_p95_ms']=summary.get('worker_p95_ms')
    info=probe(dest/'native_rviz.mp4'); duration=info['duration']-start
    if duration<=0: raise ValueError(f'Alignment beyond end of {dest}')
    ticks=[e for e in events if e.get('event')=='watchdog_tick' and isinstance(e.get('ros'),(int,float)) and isinstance(e.get('steady'),(int,float)) and e['ros']>=metrics.get('first_request_ros',float('inf'))]
    rtf=metrics.get('rtf')
    if rtf is None and len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady']: rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady'])
    return dict(scenario=scene,seed=seed,method=method,source=str(dest/'native_rviz.mp4'),safe_arrival=metrics.get('safe_arrival'),arrival_s=metrics.get('arrival_s'),worst_cylinder_gap_m=metrics.get('min_circle_gap_m'),worst_wall_gap_m=metrics.get('min_wall_gap_m'),worker_p95_ms=metrics.get('worker_p95_ms',summary.get('worker_p95_ms')),active_rtf=rtf,clip_start_s=start,clip_duration_s=duration,first_request_frame=frame,validity=metrics.get('validity'),metrics=metrics)

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--input',type=Path,default=DEFAULT_OUTPUT); p.add_argument('--output',type=Path); p.add_argument('--condition',choices=CONDITIONS,default='moderate'); p.add_argument('--scenarios',default='crossing,dual,mixed'); p.add_argument('--seeds'); p.add_argument('--fps',type=float,default=20)
    a=p.parse_args(); a.input=a.input.resolve(); a.output=(a.output or a.input/'videos').resolve()
    try: seeds=seeds_arg(a.seeds)
    except ValueError as e: p.error(str(e))
    scenes=a.scenarios.split(',')
    if a.fps<=0 or any(s not in seeds for s in scenes): p.error('Positive fps and a seed for every scenario are required')
    out=a.output; out.mkdir(parents=True,exist_ok=True); (out/'keyframes').mkdir(exist_ok=True)
    runs=[]; comparisons=[]
    with tempfile.TemporaryDirectory(prefix='rviz_video_') as temp:
        tmp=Path(temp)
        for scene in scenes:
            seed=seeds[scene]; group=[load_run(a.input,scene,seed,m,a.fps) for m in METHODS]; runs.extend(group)
            target=max(r['clip_duration_s'] for r in group)
            original_dir=out/'originals'/scene; original_dir.mkdir(parents=True,exist_ok=True)
            inputs=[]; filters=[]
            for i,r in enumerate(group):
                title,short,full=labels(r['method'],scene,seed,a.condition,r['metrics'])
                tpath=textfile(tmp,f'{scene}_{i}_title.txt',title); spath=textfile(tmp,f'{scene}_{i}_short.txt',short); fpath=textfile(tmp,f'{scene}_{i}_full.txt',full)
                source=r['source']; start=r['clip_start_s']; offset=max(0,r['first_request_frame']/a.fps-start)
                original=original_dir/f'{r["method"]}_{scene}_s{seed}.mp4'
                vf=f"trim=start={start:.6f},setpts=PTS-STARTPTS,scale=1920:1050:flags=lanczos,pad=1920:1094:0:44:color=0x141B24,{draw(fpath,16,12,20)}, {timer('w-tw-18',12,20,offset)}"
                ffmpeg(['-i',source,'-vf',vf,*output_args(original)])
                inputs+=['-i',source]
                bg='0x0D3B3E' if i==0 else '0x141B24'
                color='0xFCA5A5' if outcome(r['metrics']) in ('TIMEOUT','COLLISION','UNSAFE') else 'white'
                chain=f'[{i}:v]trim=start={start:.6f},setpts=PTS-STARTPTS,fps={a.fps},scale=960:524:flags=lanczos,tpad=stop_mode=clone:stop_duration={max(0,target-r["clip_duration_s"])+1:.6f},trim=duration={target:.6f},pad=960:568:0:44:color={bg}'
                if i==0: chain+=',drawbox=x=0:y=0:w=5:h=44:color=0x38BDF8:t=fill'
                chain+=f',{draw(tpath,12,13,18,bold=True)},{draw(spath,"w-tw-10",13,18,color)}[v{i}]'
                filters.append(chain)
            banner=textfile(tmp,f'{scene}_banner.txt',f'{scene.upper()} (seed {seed}) — {a.condition.title()} Perception Degradation (σ = {CONDITIONS[a.condition][0]:g} m, Δt = {CONDITIONS[a.condition][1]:g} s)')
            grid_offset=min(max(0.,r['first_request_frame']/a.fps-r['clip_start_s']) for r in group)
            filters.append(''.join(f'[v{i}]' for i in range(6))+'xstack=inputs=6:layout=0_0|960_0|1920_0|0_568|960_568|1920_568:shortest=1[grid]')
            filters.append(f'[grid]pad=2880:1200:0:64:color=0x141B24,{draw(banner,24,20,24,bold=True)},{timer("w-tw-24",20,24,grid_offset)}[out]')
            comparison=out/f'comparison_2x3_{scene}_s{seed}.mp4'
            ffmpeg([*inputs,'-filter_complex',';'.join(filters),'-map','[out]',*output_args(comparison)]); comparisons.append(comparison)
            actual=probe(comparison)['duration']
            for label,t in [('2s',2),('15s',15),('25s',25),('end',actual-1)]:
                t=max(0,min(t,max(0,actual-1/a.fps)))
                ffmpeg(['-ss',f'{t:.6f}','-i',comparison,'-frames:v','1','-threads','1',out/'keyframes'/f'{scene}_{label}.png'])
            if scene=='dual':
                original=original_dir/f'SA_SRM_MPC_{scene}_s{seed}.mp4'; duration=probe(original)['duration']; t=max(0,min(12,duration-1/a.fps))
                ffmpeg(['-ss',f'{t:.6f}','-i',original,'-frames:v','1','-threads','1',out/'keyframes'/'dual_SA_SRM_MPC_hud.png'])
        if comparisons:
            # Same codec, dimensions and timing: concat demuxer preserves encoded streams.
            listing=tmp/'concat.txt'; listing.write_text(''.join("file '"+str(path).replace("'", "'\\''")+"'\n" for path in comparisons))
            ffmpeg(['-f','concat','-safe','0','-i',listing,'-c','copy','-movflags','+faststart',out/'comparison_2x3_all_scenes.mp4'])
    inventory=[]
    for path in sorted(out.rglob('*')):
        if path.suffix.lower() not in ('.mp4','.png'): continue
        info=probe(path); inventory.append(dict(path=str(path.relative_to(out)),**info))
    public_runs=[{k:v for k,v in r.items() if k!='metrics'} for r in runs]
    (out/'summary.json').write_text(json.dumps(dict(condition=a.condition,fps=a.fps,runs=public_runs,outputs=inventory),indent=2,allow_nan=False)+'\n')
    lines_md=['# Native RViz comparison videos','','Recorded metrics and aligned clips:','','| Scenario | Seed | Method | Safe | Arrival s | Cylinder m | Wall m | P95 ms | RTF | Start s | Duration s | Validity |','|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---|']
    for r in public_runs:
        validity=json.dumps(r['validity'],ensure_ascii=False,separators=(',',':')).replace('|','\\|')
        lines_md.append(f"| {r['scenario']} | {r['seed']} | {r['method']} | {r['safe_arrival']} | {fmt(r['arrival_s'])} | {fmt(r['worst_cylinder_gap_m'])} | {fmt(r['worst_wall_gap_m'])} | {fmt(r['worker_p95_ms'],digits=1)} | {fmt(r['active_rtf'])} | {r['clip_start_s']:.2f} | {r['clip_duration_s']:.2f} | {validity} |")
    lines_md+=['','## Output inventory','']+[f"- `{i['path']}` — {i['size']} bytes, {i['width']}×{i['height']}" for i in inventory]
    (out/'README.md').write_text('\n'.join(lines_md)+'\n')

if __name__=='__main__': main()
