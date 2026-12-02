"""Package the six intact recordings with a separate, readable parameter band."""
from pathlib import Path
import hashlib
import json
import subprocess

OUTPUT = Path(__file__).resolve().parent
RUNS = [('formal', s, f'formal_{s}_T2.0_v0.28') for s in ('crossing','mixed','dual','occlusion')]
RUNS += [(f'comparison_{n}', 'crossing', f'crossing_T{n/10:.1f}_v0.40') for n in (20,30)]

def main():
    movies = OUTPUT/'videos'
    movies.mkdir(exist_ok=True)
    entries = []
    for group, scene, name in RUNS:
        trial = OUTPUT/group/scene
        params = json.loads((trial/'trial.json').read_text())
        record = json.loads((trial/'recording.json').read_text())
        summary = json.loads((trial/'summary.json').read_text())
        source = OUTPUT/group/'videos'/f'{scene}_rviz.mp4'
        movie = movies/f'{name}.mp4'
        title = (f'{scene.upper()} | T={params["horizon_s"]:.1f}s | '
                 f'vmax={params["speed_limit_mps"]:.2f}m/s | '
                 f'acc_std={params["acceleration_std"]:.2f}m/s^2 | REAL TIME')
        # Remove only RViz menu/status chrome. Every simulation frame and the
        # complete 3D viewport are retained, without time scaling or cuts.
        filters = ('crop=iw:ih-140:0:92,pad=iw:ih+52:0:52:color=0x202020,'
                   'drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:'
                   f"text='{title}':x=20:y=14:fontsize=23:fontcolor=white")
        subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n',
                        '-i',str(source),'-vf',filters,'-an','-c:v','libx264',
                        '-threads','2','-preset','veryfast','-crf','18',
                        '-pix_fmt','yuv420p','-movflags','+faststart',str(movie)],check=True)
        media = json.loads(subprocess.check_output(['ffprobe','-v','error',
            '-show_entries','format=duration:stream=width,height,r_frame_rate,nb_frames',
            '-of','json',str(movie)],text=True))
        if media['streams'][0]['nb_frames'] != record['media']['streams'][0]['nb_frames']:
            raise RuntimeError(f'Frame count changed for {movie}')
        subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n',
                        '-ss','12','-i',str(movie),'-frames:v','1',
                        str(movies/f'{name}.jpg')],check=True)
        entry = dict(name=name, video=str(movie.relative_to(OUTPUT)),
                     sha256=hashlib.sha256(movie.read_bytes()).hexdigest(),
                     media=media, parameters=params,
                     goal_reached=summary['goal_reached'], goal_stamp=summary['goal_stamp'],
                     dynamic_gap_estimate_m=summary['dynamic_gap_estimate_m'],
                     minimum_wall_gap_estimate_m=summary['minimum_wall_gap_estimate_m'],
                     acceptance_fraction=summary['acceptance_fraction'],
                     rejection_reasons=summary['rejection_reasons'],
                     solve_p95_s=summary['solve_p95_s'])
        entries.append(entry)
        print('PACKAGED', name, flush=True)
    (OUTPUT/'videos_manifest.json').write_text(json.dumps(entries,indent=2)+'\n')
    subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n',
        '-i',str(movies/'crossing_T2.0_v0.40.mp4'),
        '-i',str(movies/'crossing_T3.0_v0.40.mp4'),
        '-filter_complex_threads','1','-filter_complex',
        '[0:v][1:v]hstack=inputs=2:shortest=1[v]','-map','[v]',
        '-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18',
        '-pix_fmt','yuv420p','-movflags','+faststart',
        str(movies/'crossing_T2s_vs_T3s_v0.40.mp4')],check=True)

if __name__ == '__main__':
    main()
