#!/usr/bin/env python3
"""Verify trial, media, and source integrity and write a receipt."""
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys

from PIL import Image
import yaml

from check_costs import TOLERANCES
from package_videos import MOVIES, QUADS, probe, source_movie
from plot_results import FIGURES
from prepare_experiment import HORIZONS, OPTIMIZATIONS, OUT, sha256, write_json


def load_json(path):
    return json.loads(path.read_text())


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def run_receipt(run, raw_hash):
    root = OUT/'runs'/run
    cross = root/'crossing'
    trial = load_json(cross/'trial.json')
    audit = load_json(cross/'cost_verification.json')
    truth = load_json(cross/'summary.json')
    captured = load_json(cross/'recording.json')
    yaml_config = yaml.safe_load((cross/'mpc_integration_config.yaml').read_text())
    lidar = yaml.safe_load((cross/'lidar_config.yaml').read_text())['bridge']
    n, dt = trial['horizon'], trial['dt']
    require(yaml_config['model']['horizon'] == n == lidar['horizon'] == audit['steps'] and
            yaml_config['model']['dt'] == dt == lidar['sample_period'] and
            trial['acceleration_std'] == lidar['acceleration_std'] == .4 and
            trial['speed_limit_mps'] == .28, f'Inconsistent profile for {run}')
    require(trial['odometry'] == '/ground_truth/odom' and trial['obstacle_perception'] == 'lidar_scene',
            f'Unexpected data routing for {run}')
    require((run == 'opt_multiseed_T2.0_N20') == yaml_config['solver'].get('homotopy_multiseed', False),
            f'Unexpected multiseed setting for {run}')
    require(audit['goal_reached'] is True and truth['goal_reached'] is True and
            audit['truth_within_goal_tolerance'] is True and
            0 <= truth['last_goal_distance_m'] == audit['last_truth_goal_distance_m'] <= .1 and
            captured['post_goal_sim_seconds'] >= 6. - 1e-9, f'Arrival audit failed for {run}')
    require(audit['min_cylinder_clearance_m'] == truth['dynamic_gap_estimate_m']['r3_a'] > .02 and
            audit['min_wall_clearance_m'] == truth['minimum_wall_gap_estimate_m'] > .02,
            f'Clearance audit failed for {run}')
    require(audit['cost_identity_pass_rate'] == 1.0 and audit['frames'] > 0 and
            all(0 <= audit['max_absolute_errors'][key] < tol for key, tol in TOLERANCES.items()) and
            not audit['unhandled_rejection_plan_ids'] and audit['worker_faults'] == 0,
            f'Cost or rejection audit failed for {run}')
    raw = source_movie(run)
    require(sha256(raw) == raw_hash, f'Raw capture hash mismatch for {run}')
    raw_info = probe(raw)
    require(raw_info['codec'] == 'h264' and raw_info['nb_frames'] > 0, f'Invalid raw capture for {run}')
    for name, snapshot in (('config.yaml', 'mpc_config.yaml'),
                           ('integration_config.yaml', 'mpc_integration_config.yaml'),
                           ('prediction_config.yaml', 'mpc_prediction_config.yaml'),
                           ('lidar_config.yaml', 'lidar_config.yaml')):
        current = OUT/'horizon_configs'/Path(trial['mpc_root']).name/name
        require(current.read_bytes() == (cross/snapshot).read_bytes(), f'Config snapshot mismatch for {run} / {name}')
    receipt = {'run': run, 'frames_verified': audit['frames'], 'goal_reached': True,
               'last_truth_goal_distance_m': audit['last_truth_goal_distance_m'],
               'min_cylinder_clearance_m': audit['min_cylinder_clearance_m'],
               'min_wall_clearance_m': audit['min_wall_clearance_m'],
               'cost_max_absolute_errors': audit['max_absolute_errors'],
               'raw_capture_sha256': raw_hash, 'raw_media': raw_info}
    if run in OPTIMIZATIONS:
        with (cross/'controller.jsonl').open() as stream:
            ticks = [row['steady'] for line in stream if (row := json.loads(line))['event'] == 'tick']
        with (cross/'recording.jsonl').open() as stream:
            leases = [row['data'][6]-row['data'][5] for line in stream
                      if (row := json.loads(line))['type'] == 'lease' and row['data'][3] > 0]
        cadence = statistics.median(b-a for a, b in zip(ticks, ticks[1:]))
        require(leases and max(abs(ttl-.1) for ttl in leases) < 1e-8 and abs(cadence-.05) < .005,
                f'Unexpected command timer or lease duration for {run}')
        receipt.update(model_step_s=dt, execution_prefix_s=trial['plan_steps']*dt,
                       wall_tick_interval_p50_s=cadence, positive_plan_leases=len(leases),
                       lease_duration_s=statistics.median(leases))
    return receipt


def video_receipt(entry, singles, raw_hashes):
    path = OUT/entry['file']
    require(sha256(path) == entry['sha256'], f'Packaged video hash mismatch for {path}')
    details = probe(path)
    require(all(entry[key] == value for key, value in details.items()),
            f'Probe differs from manifest for {path}')
    require(details['codec'] == 'h264' and details['pixel_format'] == 'yuv420p' and
            details['fps'] == '20/1' and details['nb_frames'] > 0 and details['resolution'] == [1280, 872],
            f'Invalid encoded stream for {path}')
    if 'run' in entry:
        one = entry['parameters']
        require(entry['source_sha256'] == raw_hashes[entry['run']] and
                one['playback_sim_speed'] == 1 and
                abs(entry['source_duration_s']*one['recording_measured_rtf']-details['duration_s']) <= .101,
                f'Time-scaling or provenance mismatch for {path}')
    else:
        ids = tuple(record['run'] for record in entry['quadrants'])
        require(ids == QUADS[path.name] and
                details['nb_frames'] == max(singles[run]['nb_frames'] for run in ids) and
                all(record['hold_frames'] + singles[record['run']]['nb_frames'] == details['nb_frames']
                    for record in entry['quadrants']), f'Incorrect quad timing for {path}')
    subprocess.run(['ffmpeg', '-nostdin', '-v', 'error', '-xerror', '-threads', '2',
                    '-i', str(path), '-f', 'null', '-'], check=True)
    print(f'Verified {path.name}', flush=True)
    return {'file': entry['file'], 'sha256': entry['sha256'], 'decoded_without_error': True, **details}


def main():
    subprocess.run([sys.executable, str(OUT/'prepare_experiment.py'), '--verify'], check=True)
    manifest = load_json(OUT/'videos_manifest.json')
    entries = manifest['videos']
    names = {f'videos/{name}' for name in (*MOVIES.values(), *QUADS)}
    on_disk = {f'videos/{path.name}' for path in (OUT/'videos').glob('*.mp4')}
    require(len(entries) == 12 and {entry['file'] for entry in entries} == names == on_disk,
            'Expected exactly ten individual videos and two quad videos')
    raw_hashes = manifest['raw_captures']
    runs = [f'T{n/10:.1f}_N{n}' for n in HORIZONS] + list(OPTIMIZATIONS)
    require(set(raw_hashes) == set(runs), 'Expected eleven raw capture hashes')
    trials = [run_receipt(run, raw_hashes[run]) for run in runs]
    for stem, count in (('sweep_summary', 8), ('optimization_summary', 3)):
        table = load_json(OUT/(stem+'.json'))
        with (OUT/(stem+'.csv')).open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        require(len(table) == len(rows) == count and all(row['acceptance_passed'] for row in table),
                f'Incomplete or failed table {stem}')
    figures = []
    for name in FIGURES:
        path = OUT/'figures'/name
        with Image.open(path) as picture:
            dpi = picture.info.get('dpi', (0, 0))
            require(picture.format == 'PNG' and min(picture.size) > 0 and
                    all(math.isclose(value, 200., abs_tol=.05) for value in dpi),
                    f'Invalid 200 dpi PNG at {path}')
            size = list(picture.size)
            picture.verify()
        with Image.open(path) as picture:
            require(any(low < high for low, high in picture.convert('RGB').getextrema()),
                    f'Blank PNG at {path}')
        figures.append({'file': f'figures/{name}', 'sha256': sha256(path), 'resolution': size, 'dpi': 200})
    singles = {entry['run']: entry for entry in entries if 'run' in entry}
    movies = [video_receipt(entry, singles, raw_hashes) for entry in entries]
    write_json(OUT/'media_verification.json', {
        'protected_files_unchanged': len(load_json(OUT/'protected_sha256.json')),
        'tracked_changes_added': False, 'trials': trials,
        'total_cost_frames': sum(row['frames_verified'] for row in trials),
        'figures': figures, 'videos': movies,
    })
    print(f'Verified {len(trials)} trials, {len(figures)} figures, and {len(movies)} full video decodes')


if __name__ == '__main__':
    main()
