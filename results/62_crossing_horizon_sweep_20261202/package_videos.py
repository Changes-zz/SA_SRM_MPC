#!/usr/bin/env python3
"""Package the original RViz captures at one second of playback per simulated second."""
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from prepare_experiment import HORIZONS, OPTIMIZATIONS, OUT, sha256, write_json

MOVIES = {
    f'T{n/10:.1f}_N{n}': f'crossing_T{n/10:.1f}_N{n}_v0.28.mp4'
    for n in (30, 50, 70, 90, 20, 35, 40)
}
MOVIES.update({name: f'{name}_v0.28.mp4' for name in OPTIMIZATIONS})
QUADS = {
    'crossing_quad_T3_T5_T7_T9_v0.28.mp4': ('T3.0_N30', 'T5.0_N50', 'T7.0_N70', 'T9.0_N90'),
    'crossing_quad_T2_T3_T3.5_T4_v0.28.mp4': ('T2.0_N20', 'T3.0_N30', 'T3.5_N35', 'T4.0_N40'),
}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FPS = 20
ENCODE = ['-an', '-c:v', 'libx264', '-threads', '2', '-preset', 'veryfast', '-crf', '18',
          '-pix_fmt', 'yuv420p', '-movflags', '+faststart']


def source_movie(run):
    return OUT/'runs'/run/'videos/crossing_rviz.mp4'


def probe(path):
    output = subprocess.check_output(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
         'stream=codec_name,pix_fmt,width,height,r_frame_rate,nb_frames:format=duration',
         '-of', 'json', str(path)], text=True)
    meta = json.loads(output)
    stream = meta['streams'][0]
    return {'codec': stream['codec_name'], 'pixel_format': stream['pix_fmt'],
            'resolution': [stream['width'], stream['height']], 'fps': stream['r_frame_rate'],
            'duration_s': float(meta['format']['duration']), 'nb_frames': int(stream['nb_frames'])}


def transcode(args, path):
    subprocess.run(['ffmpeg', '-nostdin', '-hide_banner', '-v', 'error', '-n',
                    *args, *ENCODE, str(path)], check=True)
    details = probe(path)
    if (details['codec'] != 'h264' or details['pixel_format'] != 'yuv420p' or
            details['fps'] != '20/1' or details['nb_frames'] <= 0):
        raise RuntimeError(f'Unexpected packaged video parameters for {path}')
    print(f'Packaged {path.name}', flush=True)
    return details


def manifest_entry(path, details, **fields):
    return {'file': f'videos/{path.name}', 'sha256': sha256(path), **details, **fields}


def package_single(run, path, raw_hash):
    trial_dir = OUT/'runs'/run/'crossing'
    trial = json.loads((trial_dir/'trial.json').read_text())
    recording = json.loads((trial_dir/'recording.json').read_text())
    audit = json.loads((trial_dir/'cost_verification.json').read_text())
    rtf = recording['measured_rtf']
    if not math.isfinite(rtf) or rtf <= 0:
        raise ValueError(f'Invalid measured real-time factor for {run}')
    mode = 'MULTISEED' if trial.get('homotopy_multiseed') else 'CROSSING'
    params = (f'{mode} | T={trial["horizon_s"]:.1f}s | N={trial["horizon"]} | dt={trial["dt"]:.1f}s | '
              f'vmax={trial["speed_limit_mps"]:.2f}m/s | q_acc={trial["acceleration_std"]:.2f}')
    timing = f'1.0x SIM TIME (rec RTF={rtf:.2f})'
    banner = f'drawtext=fontfile={FONT}:y=12:fontsize=23:fontcolor=white:'
    filters = (f'setpts={rtf:.12f}*(PTS-STARTPTS),fps={FPS},'
               'crop=iw:ih-140:0:92,setsar=1,pad=iw:ih+52:0:52:color=0x20262e,'
               f"{banner}text='{params}':x=19,"
               f"{banner}text='{timing}':x=w-tw-20")
    raw = source_movie(run)
    raw_media = probe(raw)
    details = transcode(['-threads', '2', '-i', str(raw), '-filter_threads', '1', '-vf', filters], path)
    if abs(details['duration_s'] - rtf*raw_media['duration_s']) > 2/FPS + .001:
        raise RuntimeError(f'Packaged duration does not match simulation time for {run}')
    parameters = {key: trial[key] for key in (
        'scenario', 'horizon_s', 'horizon', 'dt', 'speed_limit_mps', 'acceleration_std', 'rtf',
        'plan_steps', 'solve_budget_s', 'max_observation_age_s')}
    parameters.update(recording_measured_rtf=rtf, playback_sim_speed=1.0,
                      homotopy_multiseed=bool(trial.get('homotopy_multiseed', False)))
    metrics = {key: audit[key] for key in (
        'goal_reached', 'arrival_sim_s', 'last_truth_goal_distance_m', 'min_cylinder_clearance_m',
        'min_wall_clearance_m', 'solver_success_rate', 'accepted_rate', 'cost_identity_pass_rate')}
    metrics['solve_p95_ms'] = audit['solver_ms']['p95']
    return manifest_entry(path, details, run=run, source_sha256=raw_hash, source_duration_s=raw_media['duration_s'],
                          parameters=parameters, metrics=metrics)


def package_quad(path, runs, singles, staging):
    inputs, filters = [], []
    count = max(singles[run]['nb_frames'] for run in runs)
    for i, run in enumerate(runs):
        clip = singles[run]
        inputs.extend(['-threads', '2', '-i', str(staging/Path(clip['file']).name)])
        hold = count - clip['nb_frames']
        filters.append(f'[{i}:v]scale=640:436:flags=lanczos,setsar=1,tpad=stop_mode=clone:stop={hold}[p{i}]')
    filters.append('[p0][p1][p2][p3]xstack=inputs=4:layout=0_0|640_0|0_436|640_436:shortest=1[out]')
    details = transcode([*inputs, '-filter_complex_threads', '1', '-filter_complex', ';'.join(filters),
                         '-map', '[out]', '-frames:v', str(count)], path)
    if details['resolution'] != [1280, 872] or details['nb_frames'] != count:
        raise RuntimeError(f'Incorrect dimensions or duration for {path}')
    return manifest_entry(path, details, quadrants=[
        {'run': run, 'parameters': singles[run]['parameters'], 'metrics': singles[run]['metrics'],
         'hold_frames': count-singles[run]['nb_frames']} for run in runs])


def main():
    dest = OUT/'videos'
    dest.mkdir(exist_ok=True)
    runs = [f'T{n/10:.1f}_N{n}' for n in HORIZONS] + list(OPTIMIZATIONS)
    raw = {run: sha256(source_movie(run)) for run in runs}
    with TemporaryDirectory(prefix='.package-', dir=dest) as temp:
        staging = Path(temp)
        singles = {run: package_single(run, staging/name, raw[run]) for run, name in MOVIES.items()}
        entries = [*singles.values(), *(package_quad(staging/name, group, singles, staging)
                                       for name, group in QUADS.items())]
        if {run: sha256(source_movie(run)) for run in runs} != raw:
            raise RuntimeError('A raw capture changed during packaging')
        for entry in entries:
            path = Path(entry['file']).name
            (staging/path).replace(dest/path)
        write_json(OUT/'videos_manifest.json', {'raw_captures': raw, 'videos': entries})


if __name__ == '__main__':
    main()
