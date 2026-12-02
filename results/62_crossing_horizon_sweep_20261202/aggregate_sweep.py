#!/usr/bin/env python3
"""Aggregate the eight audited crossing trials into a JSON array and a CSV."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess

from check_costs import TERMINAL, TOLERANCES
from prepare_experiment import HORIZONS, OPTIMIZATIONS, OUT, trial_profile, write_json

COSTS = {
    'J_total': 'total_cost',
    'J_goal': 'goal_cost',
    'J_control': 'control_cost',
    'lambda_R_J_risk': 'weighted_risk_cost',
    'J_slack': 'slack_cost',
    'J_slack_dyn': 'dynamic_slack_cost',
    'J_slack_static': 'static_slack_cost',
}


def json_file(path):
    return json.loads(path.read_text())


def truth_path(path):
    poses = []
    with path.open() as stream:
        for line in stream:
            event = json.loads(line)
            if event['type'] == 'odom':
                stamp = event['stamp']
                x, y = event['position']
                if not all(math.isfinite(v) for v in (stamp, x, y)):
                    raise ValueError(f'Nonfinite truth pose in {path}')
                poses.append((stamp, (x, y)))
    poses.sort(key=lambda sample: sample[0])
    if len(poses) < 2:
        raise ValueError(f'Insufficient truth odometry in {path}')
    positions = [position for _, position in poses]
    return {
        'lateral_x_min_m': min(x for x, _ in positions),
        'lateral_x_max_m': max(x for x, _ in positions),
        'path_length_m': math.fsum(math.dist(a, b) for a, b in zip(positions, positions[1:])),
    }


def terminal_statistics(path, expected_frames):
    values = {name: [] for name in TERMINAL}
    frames = 0
    with path.open(newline='') as stream:
        for row in csv.DictReader(stream):
            frames += 1
            for name in TERMINAL:
                values[name].extend(json.loads(row[name]))
    if frames != expected_frames:
        raise ValueError(f'Cost CSV has {frames} rows, expected {expected_frames}')
    counts = {len(samples) for samples in values.values()}
    if len(counts) != 1 or not all(math.isfinite(v) for samples in values.values() for v in samples):
        raise ValueError(f'Invalid dynamic-obstacle terminal samples in {path}')
    stats = {'terminal_obstacle_samples': counts.pop()}
    for name, samples in values.items():
        stats[name+'_mean'] = math.fsum(samples)/len(samples) if samples else None
        stats[name+'_max'] = max(samples) if samples else None
    return stats


def probe_video(path):
    output = subprocess.check_output(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
         'stream=codec_name,nb_frames:format=duration', '-of', 'json', str(path)], text=True)
    result = json.loads(output)
    stream = result['streams'][0]
    duration = float(result['format']['duration'])
    if stream['codec_name'] != 'h264' or int(stream['nb_frames']) < 1 or not 0 < duration < math.inf:
        raise ValueError(f'Invalid H.264 recording at {path}')
    return {'video_codec': stream['codec_name'], 'video_frames': int(stream['nb_frames']),
            'video_duration_wall_s': duration}


def summarize_run(base, steps, optimization=None):
    setup = OPTIMIZATIONS[optimization] if optimization else None
    dt = setup.dt if setup else .1
    horizon = round(steps*dt, 9)
    run = base/'runs'/(optimization or f'T{horizon:.1f}_N{steps}')
    trial_dir = run/'crossing'
    trial = json_file(trial_dir/'trial.json')
    audit = json_file(trial_dir/'cost_verification.json')
    recording = json_file(trial_dir/'recording.json')
    profile = setup.profile if setup else trial_profile(steps)
    expected = {
        'scenario': 'crossing', 'horizon': steps, 'horizon_s': horizon, 'dt': dt,
        'speed_limit_mps': .28, 'acceleration_std': .4, 'spawn': [0., -1.], 'goal': [0., 4.],
        'yaw': math.pi/2, 'rtf': profile.rtf, 'plan_steps': profile.plan_steps,
        'max_observation_age_s': profile.max_observation_age_s, 'solve_budget_s': profile.solve_budget_s,
        'max_wall_seconds': profile.max_seconds, 'odometry': '/ground_truth/odom',
        'odom_velocity_frame': 'world', 'obstacle_perception': 'lidar_scene',
    }
    if setup:
        expected.update(optimization=optimization, homotopy_multiseed=setup.multiseed)
    mismatches = [key for key, value in expected.items() if trial.get(key) != value]
    if mismatches:
        raise ValueError(f'{run.name} trial profile mismatch for {", ".join(mismatches)}')
    if audit['steps'] != steps or audit['frames'] <= 0:
        raise ValueError(f'{run.name} has invalid cost audit metadata')

    row = {
        'T_s': trial['horizon_s'], 'N': steps, 'dt_s': trial['dt'], 'rtf': trial['rtf'],
        'measured_rtf': recording['measured_rtf'], 'plan_steps': trial['plan_steps'],
        'solve_budget_s': trial['solve_budget_s'], 'max_observation_age_s': trial['max_observation_age_s'],
        **{name: audit[name] for name in (
            'goal_reached', 'arrival_sim_s', 'last_truth_goal_distance_m', 'truth_within_goal_tolerance',
            'min_cylinder_clearance_m', 'min_wall_clearance_m')},
        **truth_path(trial_dir/'recording.jsonl'),
        **{name: audit[name] for name in ('frames', 'accepted_rate', 'solver_success_rate',
                                         'cost_identity_pass_rate', 'worker_faults')},
        'unhandled_rejections': len(audit['unhandled_rejection_plan_ids']),
        'budget_candidates': audit['fallback_counts']['budget_candidate'],
        'escape_candidates': audit['fallback_counts']['escape_candidate'],
        **{f'solve_{name}_ms': audit['solver_ms'][name] for name in ('p50', 'p95', 'max')},
        'replan_hz_sim': audit['replan_hz']['sim'], 'replan_hz_wall': audit['replan_hz']['wall'],
    }
    for label, key in COSTS.items():
        for column in ('mean', 'max', 'mean_per_step', 'max_per_step'):
            row[f'{label}_{column}'] = audit['costs'][key][column]
    row.update(terminal_statistics(trial_dir/'cost_frames.csv', audit['frames']))
    row.update(probe_video(run/'videos/crossing_rviz.mp4'))
    if setup:
        row.update(run_id=optimization, homotopy_multiseed=setup.multiseed)
        with (trial_dir/'controller.jsonl').open() as stream:
            results = [event for line in stream if (event := json.loads(line))['event'] == 'result']
        homotopy = [event['homotopy'] for event in results if event.get('homotopy')]
        expected_count = sum(bool(event['theta_end']) for event in results) if setup.multiseed else 0
        if len(homotopy) != expected_count or any(frame['seeds_evaluated'] != 4 for frame in homotopy):
            raise ValueError(f'Incomplete four-seed telemetry in {run}')
        row.update(homotopy_dynamic_frames=len(homotopy),
                   homotopy_nominal_slsqp_successes=sum(frame['nominal_slsqp_success'] for frame in homotopy),
                   homotopy_polishes=sum(frame['polish_attempted'] for frame in homotopy),
                   homotopy_polish_successes=sum(frame['polish_success'] for frame in homotopy),
                   homotopy_alternative_selections=sum(frame['selected'] in ('yield', 'right', 'left')
                                                       for frame in homotopy))

    failures = []
    if (not row['goal_reached'] or not row['truth_within_goal_tolerance'] or
            row['last_truth_goal_distance_m'] is None or not 0 <= row['last_truth_goal_distance_m'] <= .1):
        failures.append('goal tolerance')
    if any(row[key] is None or not row[key] > .02
           for key in ('min_cylinder_clearance_m', 'min_wall_clearance_m')):
        failures.append('clearance')
    if (row['cost_identity_pass_rate'] != 1. or
            any(not 0 <= audit['max_absolute_errors'][key] < tolerance
                for key, tolerance in TOLERANCES.items())):
        failures.append('cost verification')
    if row['worker_faults'] or row['unhandled_rejections']:
        failures.append('worker fault or unhandled rejection')
    if recording['post_goal_sim_seconds'] is None or recording['post_goal_sim_seconds'] < 6. - 1e-9:
        failures.append('post-goal video tail')
    row['acceptance_passed'] = not failures
    row['acceptance_failures'] = ', '.join(failures)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--optimization', action='store_true', help='Aggregate the three optimization trials')
    args = parser.parse_args()
    stem = 'optimization_summary' if args.optimization else 'sweep_summary'
    trials = ([(setup.steps, name) for name, setup in OPTIMIZATIONS.items()] if args.optimization
              else [(steps, None) for steps in HORIZONS])
    rows = []
    try:
        for steps, optimization in trials:
            rows.append(summarize_run(OUT, steps, optimization))
        write_json(OUT/(stem+'.json'), rows)
        with (OUT/(stem+'.csv')).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    except (OSError, KeyError, IndexError, TypeError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'Sweep aggregation failed: {exc}\n')
    failed = [f'{row["T_s"]:.1f} s ({row["acceptance_failures"]})'
              for row in rows if not row['acceptance_passed']]
    if failed:
        parser.exit(1, 'Acceptance checks failed for '+', '.join(failed)+'\n')
    print(f'Wrote {len(rows)} verified trials to {stem}.json and {stem}.csv')


if __name__ == '__main__':
    main()
