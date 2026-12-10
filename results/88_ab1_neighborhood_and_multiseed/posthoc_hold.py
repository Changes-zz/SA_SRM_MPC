#!/usr/bin/env python3
"""Fixed-parameter, executed-trajectory audit. No ROS process or evaluator writes.

CLI: python posthoc_metrics.py TRIAL_DIR [--output PATH]
A missing/unsupported trajectory is never interpreted as collision-free. Geometry
uses the existing evaluators' 0.3 m robot / 0.2 m obstacle discs and occupied AABBs.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys
import numpy as np
from scipy.ndimage import gaussian_filter1d

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / 'sa_srm_mpc_ros/tools'))
from evaluate_wall_smoke import occupied_boxes, minimum_segment_box_distance
from risk.random_loss import random_loss
from scene1_geometry import models

GRID_DT = .05
MAX_SAMPLE_GAP = .25
RISK_PARAMETERS = dict(robot_radius=.3, obstacle_radius=.2, d_safe=.5,
                       h=.2, kappa=1., v_ref=1., direction_epsilon=1e-9)


def read_jsonl(path):
    """Retain complete lines; report truncated/malformed tails, never silently pass."""
    if not path.exists():
        return [], ['missing:' + path.name]
    rows, errors = [], []
    for i, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
            if not isinstance(row, dict):
                raise ValueError('not an object')
            rows.append(row)
        except (ValueError, TypeError) as exc:
            errors.append(f'{path.name}:{i}:{exc}')
    return rows, errors


def series(rows, value):
    """Sort, keep last repeated stamp, reject nonfinite points."""
    points = {}
    for r in rows:
        try:
            t = float(r['stamp'])
            v = np.atleast_1d(np.asarray(value(r), float))
            if np.isfinite(t) and np.all(np.isfinite(v)):
                points[t] = v
        except (KeyError, TypeError, ValueError):
            continue
    ts = np.array(sorted(points), float)
    return ts, np.array([points[t] for t in ts])


def interpolate(ts, values, grid):
    if len(ts) < 2:
        return None
    return np.column_stack([np.interp(grid, ts, values[:, i]) for i in range(values.shape[1])])


def supported(ts, grid, max_gap=MAX_SAMPLE_GAP):
    if len(ts) < 2:
        return np.zeros(len(grid), bool)
    right = np.searchsorted(ts, grid, side='right')
    idx = np.clip(right - 1, 0, len(ts) - 2)
    near = np.clip(np.searchsorted(ts, grid), 0, len(ts) - 1)
    exact = (np.abs(ts[near] - grid) < 1e-9) | (np.abs(ts[np.clip(near - 1, 0, len(ts) - 1)] - grid) < 1e-9)
    return ((grid >= ts[0] - 1e-9) & (grid <= ts[-1] + 1e-9) &
            ((ts[idx + 1] - ts[idx] <= max_gap + 1e-9) | exact))


def linear_duration_below(grid, values, threshold):
    """Integrate sub-threshold durations for piecewise-linear scalar samples.

    Returns total and continuous episode durations. NaN breaks episodes: it does
    not bridge unavailable intervals. This grid-based threshold audit does not
    bound an unsampled nonlinear minimum.
    """
    episodes, current = [], 0.
    for a, b, va, vb in zip(grid[:-1], grid[1:], values[:-1], values[1:]):
        if not np.isfinite(va) or not np.isfinite(vb):
            if current:
                episodes.append(current)
            current = 0.
            continue
        da, db = va < threshold, vb < threshold
        fraction = 1. if da and db else 0.
        if da != db:
            cut = np.clip((threshold - va) / (vb - va), 0., 1.)
            fraction = cut if da else 1. - cut
        duration = (b - a) * fraction
        if duration:
            if not da and current:
                episodes.append(current)
                current = 0.
            current += duration
        if not db:
            if current:
                episodes.append(current)
            current = 0.
    if current:
        episodes.append(current)
    return float(sum(episodes)), [float(x) for x in episodes]


def continuous_disc_gap(robot, obstacle, lo, hi, combined_radius=.5):
    """Exact minimum for piecewise-linear relative positions on common support."""
    rt, rp = robot
    ot, op = obstacle
    low, high = max(lo, rt[0], ot[0]), min(hi, rt[-1], ot[-1])
    if high <= low:
        return None
    grid = np.unique(np.r_[low, high, rt[(rt > low) & (rt < high)], ot[(ot > low) & (ot < high)]])
    r = interpolate(rt, rp[:, :2], grid) - interpolate(ot, op[:, :2], grid)
    delta = np.diff(r, axis=0)
    den = np.sum(delta * delta, axis=1)
    alpha = np.clip(np.divide(-np.sum(r[:-1] * delta, axis=1), den,
                             out=np.zeros_like(den), where=den > 0), 0., 1.)
    ok = supported(rt, grid) & supported(ot, grid)
    mid = .5 * (grid[:-1] + grid[1:])
    intervals = ok[:-1] & ok[1:] & supported(rt, mid) & supported(ot, mid)
    distances = np.linalg.norm(r[:-1] + alpha[:, None] * delta, axis=1)
    return float(np.min(distances[intervals]) - combined_radius) if np.any(intervals) else None



def filtered_derivative(values, mask):
    """Differentiate each supported contiguous block; never smooth across gaps."""
    values = np.asarray(values, float)
    answer = np.full_like(values, np.nan)
    boundaries = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    for start, stop in zip(boundaries[::2], boundaries[1::2]):
        if stop - start >= 3:
            smooth = gaussian_filter1d(values[start:stop], 1., axis=0, mode='nearest')
            answer[start:stop] = np.gradient(smooth, GRID_DT, axis=0, edge_order=2)
    return answer


def time_mean(grid, values):
    if len(grid) < 2:
        return None
    valid = np.isfinite(values[:-1]) & np.isfinite(values[1:])
    widths = np.diff(grid)
    duration = widths[valid].sum()
    return float(np.sum(.5 * (values[:-1][valid] + values[1:][valid]) * widths[valid]) / duration) if duration > 0 else None


def rms(grid, values):
    mean = time_mean(grid, np.square(values))
    return float(np.sqrt(mean)) if mean is not None else None


def compute_metrics(directory):
    root = Path(directory)
    trial = json.loads((root / 'trial.json').read_text())
    recording, errors = read_jsonl(root / 'recording.jsonl')
    trace, trace_errors = read_jsonl(root / 'controller.jsonl')
    errors += trace_errors
    odom_rows = [r for r in recording if r.get('type') == 'odom']
    robot = series(odom_rows, lambda r: r['position'][:2])
    rt, rp = robot
    requests = [r for r in trace if r.get('event') == 'request' and isinstance(r.get('ros'), (float, int))]
    first_request = min((r['ros'] for r in requests), default=None)
    goals = [r['ros'] for r in trace if r.get('event') == 'goal_reached' and isinstance(r.get('ros'), (float, int))]
    goal_stamp = min((t for t in goals if first_request is not None and t >= first_request), default=None)
    deadline = float(trial.get('timeout_ros_s', trial.get('seconds_limit_wall', trial.get('max_wall_seconds', 90))))
    out = {k: trial.get(k) for k in ('config_name', 'group', 'scenario', 'seed_id')}
    out.update(config_name=trial.get('config_name', trial.get('profile', '58_baseline')),
               trial_directory=str(root.resolve()), schema_version=1,
               first_request_ros=first_request, goal_stamp_ros=goal_stamp,
               arrived_event=goal_stamp is not None, successful_arrival=False, safe_arrival=False,
               arrival_s=None, time_penalized_s=deadline, timeout_penalty_s=deadline,
               terminal_goal_error_m=None, min_circle_gap_m=None, min_wall_gap_m=None,
               path_length_m=None, mean_speed_mps=None, low_speed_duration_s=None,
               acceleration_rms_mps2=None, angular_velocity_rms_radps=None,
               acceleration_jitter_rms_mps3=None, angular_acceleration_rms_radps2=None,
               danger_duration_s=None, danger_episode_durations_s=[],
               posthoc_risk_mean=None, posthoc_risk_peak=None, posthoc_risk_integral=None)
    valid = dict(errors=errors, robot_source='world-frame simulator odometry; not estimated localization',
                 source_stamped_truth=True, sufficient_robot_samples=len(rt) >= 2,
                 start_request_present=first_request is not None, trajectory_complete=False,
                 truth_complete=False, risk_complete=False, common_grid_coverage=0.,
                 robot_grid_coverage=0., expected_obstacle_ids=[], observed_obstacle_ids=[])
    out['validity'] = valid
    out['methodology'] = dict(grid_dt_s=GRID_DT, maximum_interpolation_gap_s=MAX_SAMPLE_GAP,
        risk_parameters=RISK_PARAMETERS,
        risk='sum per-target original risk.random_loss, same fixed parameters for every run; truth only, never prediction cost',
        static_truth_fallback='only r3_static receipt-time truth with >=2 points and position spread<=1e-9m; actual timestamp support only; dynamic receipt truth rejected',
        velocity_filter='positions interpolated to 0.05s; Gaussian sigma=1 sample (0.05s), nearest boundary; numerical gradient; no truth extrapolation',
        smoothness='a=d(speed)/dt; omega=d(unwrapped yaw)/dt; jerk=da/dt; angular acceleration=domega/dt; distinct RMS fields',
        danger='min(circle,wall) gap<0.30; linear crossing fractions on .05s grid; contiguous episodes; missing support splits episodes',
        safety='goal event plus terminal truth distance<=0.10; continuous piecewise-linear disc/box gap>=.02; complete support required',
        arrival='first controller goal_reached ROS minus first request ROS; hold audit: safety and other metrics extend through eight post-goal seconds, capped 0.1 seconds before final odometry; at least 7.75 seconds required',
        penalty='arrival if safe_arrival else fixed timeout horizon; secondary descriptive metric, not survival analysis',
        geometry='existing evaluate_wall_smoke occupied 1m AABBs and exact segment-box; piecewise-linear relative disc clearance')
    results = [r for r in trace if r.get('event') == 'result']
    elapsed = [float(r['elapsed']) * 1000 for r in results if isinstance(r.get('elapsed'), (int, float)) and np.isfinite(r['elapsed'])]
    for q in (50, 95):
        out[f'worker_p{q}_ms'] = float(np.percentile(elapsed, q)) if elapsed else None
    out['worker_max_ms'] = max(elapsed, default=None)
    out['result_count'] = len(results)
    out['acceptance_fraction'] = sum(r.get('accepted') is True for r in results) / len(results) if results else None
    explicit = [r['solver_success'] for r in results if isinstance(r.get('solver_success'), bool)]
    proxies = [r.get('status') == 0 for r in results if isinstance(r.get('status'), (float, int))]
    success_values = explicit if len(explicit) == len(results) and results else proxies
    out['raw_slsqp_success_fraction'] = float(np.mean(success_values)) if success_values else None
    out['raw_slsqp_success_basis'] = 'explicit_solver_success' if results and len(explicit) == len(results) else 'status_zero_proxy_not_explicit_solver_success'
    out['raw_slsqp_sample_count'] = len(success_values)
    budget = [bool(r.get('budget_candidate')) or 'budget_candidate' in str(r.get('message', '')) or 'budget_candidate' in str(r.get('fallback_reason', '')) or 'budget_candidate' in str(r.get('reason', '')) for r in results]
    out['budget_candidate_fraction'] = float(np.mean(budget)) if budget else None
    ticks = [r for r in trace if r.get('event') == 'watchdog_tick' and all(isinstance(r.get(k), (int, float)) for k in ('ros', 'steady'))]
    out['rtf'] = ((ticks[-1]['ros'] - ticks[0]['ros']) / (ticks[-1]['steady'] - ticks[0]['steady'])) if len(ticks) > 1 and ticks[-1]['steady'] > ticks[0]['steady'] else None
    if first_request is None or len(rt) < 2:
        return out
    lo = max(first_request, rt[0])
    end_requested = min(goal_stamp + 8.0, rt[-1] - .10) if goal_stamp is not None else rt[-1] - .10
    hi = min(end_requested, rt[-1])
    out['execution_start_ros'], out['execution_end_ros'] = lo, hi
    out['execution_duration_s'] = max(0., hi - lo)
    if hi - lo < 2 * GRID_DT:
        return out
    grid = np.arange(np.ceil((lo - 1e-9) / GRID_DT) * GRID_DT, hi + 1e-9, GRID_DT)
    if len(grid) < 3:
        return out
    position = interpolate(rt, rp, grid)
    robot_ok = supported(rt, grid)
    valid['robot_grid_coverage'] = float(np.mean(robot_ok))
    valid['trajectory_complete'] = bool(np.all(robot_ok) and rt[0] <= first_request + .05 and rt[-1] >= end_requested - .05 and (goal_stamp is None or hi >= goal_stamp + 7.75))
    terminal = interpolate(rt, rp, [goal_stamp if goal_stamp is not None else hi])[0]
    out['terminal_goal_error_m'] = float(np.linalg.norm(terminal - np.asarray(trial['goal'][:2])))
    arrived = bool(goal_stamp is not None and rt[-1] >= goal_stamp - .05 and out['terminal_goal_error_m'] <= .10)
    out['successful_arrival'] = arrived
    out['arrival_s'] = float(goal_stamp - first_request) if arrived else None
    edge_ok = robot_ok[:-1] & robot_ok[1:]
    path_grid = np.unique(np.r_[lo, hi, rt[(rt > lo) & (rt < hi)]])
    path_points = interpolate(rt, rp, path_grid)
    path_ok = supported(rt, path_grid)
    out['path_length_m'] = float(np.sum(np.linalg.norm(np.diff(path_points, axis=0), axis=1)[path_ok[:-1] & path_ok[1:] & supported(rt, .5 * (path_grid[:-1] + path_grid[1:]))]))
    velocity = filtered_derivative(position, robot_ok)
    speed = np.linalg.norm(velocity, axis=1)
    speed[~robot_ok] = np.nan
    out['mean_speed_mps'] = time_mean(grid, speed)
    out['low_speed_duration_s'], _ = linear_duration_below(grid, speed, .05)
    accel = np.gradient(speed, GRID_DT, edge_order=2)
    out['acceleration_rms_mps2'] = rms(grid, accel)
    out['acceleration_jitter_rms_mps3'] = rms(grid, np.gradient(accel, GRID_DT, edge_order=2))
    yaw_rows = series(odom_rows, lambda r: [r['yaw']])
    if len(yaw_rows[0]) > 1:
        yaw = interpolate(yaw_rows[0], np.unwrap(yaw_rows[1][:, 0])[:, None], grid)[:, 0]
        omega = filtered_derivative(yaw, robot_ok)
        omega[~robot_ok] = np.nan
        out['angular_velocity_rms_radps'] = rms(grid, omega)
        out['angular_acceleration_rms_radps2'] = rms(grid, np.gradient(omega, GRID_DT, edge_order=2))
    # Dynamic plugin truth must retain source stamps. Gazebo's truly static
    # r3_static may have only ModelStates receipt timestamps: timestamp latency
    # cannot alter a verified constant position, but we never extend its support.
    raw_truth = defaultdict(list)
    receipt_truth = defaultdict(list)
    for r in recording:
        if r.get('type') == 'truth' and r.get('frame') == 'world':
            if r.get('stamp_basis') == 'clock_at_model_states_receipt':
                receipt_truth[r.get('id')].append(r)
            else:
                raw_truth[r.get('id')].append(r)
    truth = {name: series(rows, lambda r: r['position'][:2]) for name, rows in raw_truth.items()}
    truth = {k: v for k, v in truth.items() if len(v[0]) >= 2}
    basis = {name: 'source_stamp_plugin' for name in truth}
    receipt_audit = {}
    for name, rows in receipt_truth.items():
        ts, xy = series(rows, lambda r: r['position'][:2])
        spread = float(np.max(np.linalg.norm(xy - xy[0], axis=1))) if len(ts) else None
        eligible = name == 'r3_static' and len(ts) >= 2 and spread <= 1e-9
        receipt_audit[name] = dict(samples=len(ts), maximum_position_deviation_m=spread,
                                  constant_static_verified=eligible, used_as_fallback=False)
        if name not in truth and eligible:
            truth[name] = (ts, xy)
            basis[name] = 'receipt_stamp_constant_static_verified_no_extrapolation'
            receipt_audit[name]['used_as_fallback'] = True
    valid['truth_basis_by_id'] = basis
    valid['receipt_truth_audit'] = receipt_audit
    valid['source_stamped_truth'] = all(v == 'source_stamp_plugin' for v in basis.values())
    expected = trial.get('expected_obstacle_ids', trial.get('obstacle_ids'))
    if expected is None:
        # Fixed scene generator's known model IDs; no invisible obstacle may vanish
        # just because there are zero truth rows for it.
        expected = list(models(trial['scenario']))
    valid['expected_obstacle_ids'] = expected
    valid['observed_obstacle_ids'] = sorted(truth)
    common_ok = robot_ok & np.all(np.isfinite(velocity), axis=1)
    target_positions, target_velocities, circle_curves, gaps = [], [], [], {}
    for name in expected:
        if name not in truth:
            common_ok[:] = False
            continue
        ts, xy = truth[name]
        mask = supported(ts, grid)
        common_ok &= mask
        xy_grid = interpolate(ts, xy, grid)
        vv = filtered_derivative(xy_grid, mask)
        common_ok &= np.all(np.isfinite(vv), axis=1)
        target_positions.append(xy_grid)
        target_velocities.append(vv)
        curve = np.linalg.norm(position - xy_grid, axis=1) - .5
        curve[~(robot_ok & mask)] = np.nan
        circle_curves.append(curve)
        gaps[name] = continuous_disc_gap(robot, truth[name], lo, hi)
    valid['common_grid_coverage'] = float(np.mean(common_ok))
    valid['truth_complete'] = bool(expected and set(expected) <= set(truth) and np.all(common_ok))
    out['circle_gaps_by_id_m'] = gaps
    finite_gaps = [v for v in gaps.values() if v is not None]
    out['min_circle_gap_m'] = min(finite_gaps, default=None)
    wall_curve = np.full(len(grid), np.nan)
    if (root / 'map.txt').exists():
        boxes = occupied_boxes(np.loadtxt(root / 'map.txt', dtype=int))
        if len(boxes):
            wall_curve = np.min(np.linalg.norm(np.maximum(np.maximum(boxes[None, :, :2] - position[:, None, :], position[:, None, :] - boxes[None, :, 2:]), 0.), axis=2), axis=1) - .3
            clipped_grid = np.unique(np.r_[lo, hi, rt[(rt > lo) & (rt < hi)]])
            clipped = interpolate(rt, rp, clipped_grid)
            good = supported(rt, clipped_grid)
            segments = [(a, b) for a, b, ok in zip(clipped[:-1], clipped[1:], good[:-1] & good[1:] & supported(rt, .5 * (clipped_grid[:-1] + clipped_grid[1:]))) if ok]
            wall_center = minimum_segment_box_distance(segments, boxes)
            out['min_wall_gap_m'] = wall_center - .3 if wall_center is not None else None
        else:
            valid['errors'].append('map has no occupied cells; wall clearance unavailable')
    else:
        valid['errors'].append('missing:map.txt')
    valid['wall_geometry_available'] = out['min_wall_gap_m'] is not None
    if circle_curves:
        danger = np.minimum(np.min(np.array(circle_curves), axis=0), wall_curve)
        danger[~common_ok] = np.nan
        danger_support = np.isfinite(danger[:-1]) & np.isfinite(danger[1:])
        out['danger_supported_duration_s'] = float(np.sum(np.diff(grid)[danger_support]))
        if np.any(danger_support):
            out['danger_duration_s'], out['danger_episode_durations_s'] = linear_duration_below(grid, danger, .30)
    if len(target_positions) == len(expected) and expected:
        loss = np.full(len(grid), np.nan)
        targets, target_vel = np.array(target_positions), np.array(target_velocities)
        for i in np.flatnonzero(common_ok):
            loss[i] = float(np.sum(random_loss(position[i], velocity[i], targets[:, i], target_vel[:, i], **RISK_PARAMETERS)))
        valid['risk_complete'] = bool(np.all(common_ok))
        out['posthoc_risk_mean'] = time_mean(grid, loss)
        out['posthoc_risk_peak'] = float(np.nanmax(loss)) if np.any(np.isfinite(loss)) else None
        finite = np.isfinite(loss[:-1]) & np.isfinite(loss[1:])
        out['posthoc_risk_integral'] = float(np.sum(.5 * (loss[:-1][finite] + loss[1:][finite]) * np.diff(grid)[finite])) if np.any(finite) else None
        out['risk_supported_duration_s'] = float(np.sum(np.diff(grid)[finite]))
    complete = (valid['trajectory_complete'] and valid['truth_complete'] and valid['wall_geometry_available'] and not errors)
    out['safe_arrival'] = bool(arrived and complete and out['min_circle_gap_m'] is not None and out['min_circle_gap_m'] >= .02 and out['min_wall_gap_m'] >= .02)
    out['time_penalized_s'] = out['arrival_s'] if out['safe_arrival'] else deadline
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory', type=Path)
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    result = compute_metrics(a.directory)
    target = a.output or a.directory / 'posthoc_metrics.json'
    target.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(json.dumps({k: result.get(k) for k in ('config_name', 'scenario', 'seed_id', 'safe_arrival', 'arrival_s', 'min_circle_gap_m', 'worker_p95_ms')}))


if __name__ == '__main__':
    main()
