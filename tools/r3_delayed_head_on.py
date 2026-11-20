#!/usr/bin/env python3
"""Event-driven model experiment with logged delays, not a Gazebo substitute."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'sa_srm_mpc_ros')]
from dataclasses import replace
from integration.settings import load_config
from integration.solver import IntegratedSolver
from prediction.kalman_filter import KalmanFilter, acceleration_process_covariance
from sa_srm_mpc_ros.core import Result, State, Supervisor
from sa_srm_mpc_ros.srm_shadow import align_prediction, recheck_remaining_plan


def delay_profile(path):
    events = [json.loads(line) for line in path.open()]
    values = [float(e['end_to_end']) for e in events if e.get('event') == 'result' and
              isinstance(e.get('end_to_end'), (int, float)) and 0 <= e['end_to_end'] <= .5]
    if not values:
        raise ValueError('no measured solve latencies')
    return values


def trial(seed, delays, mode, duration, speed, noise=.05):
    cfg = load_config(ROOT/'integration_config.yaml')
    assert not cfg['solver'].get('directional_seed', False) and not cfg['solver'].get('accept_status8', False)
    cfg['base'].limits['speed'] = [0., speed]
    solver = IntegratedSolver(cfg)
    sup = Supervisor(plan_steps=3, command_step=.05, expiry_margin=0., speed=(0., speed))
    rng_obs = np.random.default_rng(seed)
    rng_delay = np.random.default_rng(seed+930000)
    dt_obs = .02
    q = acceleration_process_covariance(dt_obs, cfg['filter']['acceleration_std'])
    z = np.array([4., 0.])+rng_obs.normal(0, noise, 2)
    kf = KalmanFilter([*z, 0., 0.], np.diag([.0025, .0025, 1., 1.]), q, np.eye(2)*.0025, dt_obs)
    x, y, yaw, velocity = 0., 0., 0., 0.
    cmd_v = cmd_w = 0.
    lease_end = 10.
    queue = []
    latest = None
    pending = None
    last_request = None
    request_count = rejection = retained_count = stops = faults = lease_stops = 0
    rejection_reasons = Counter()
    stale_execution = False
    recovery, stop_since = False, None
    next_fault = 5.
    samples, events = [], []
    outcome = 'time_limit'
    last_nonzero = False

    def send(t, v, w, plan=None):
        nonlocal stops, last_nonzero
        active = abs(v) > 1e-10 or abs(w) > 1e-10
        if last_nonzero and not active:
            stops += 1
        last_nonzero = active
        end = min(t+.1, sup.plan_end(plan)) if active and plan is not None else t
        if active and (plan is None or t+.1 > sup.plan_end(plan)+1e-10):
            raise AssertionError('attempt to publish beyond original deadline')
        arrival = t+(0. if mode == 'ideal' else .01)
        queue.append((arrival, end, v, w, plan.request.plan_id if plan else None))
        events.append({'event': 'command', 't': t, 'arrival': arrival, 'expiry': end, 'v': v, 'w': w})

    def stop(t, reason):
        nonlocal recovery, stop_since
        sup.invalidate(reason)
        sup.stop_command(t)
        recovery, stop_since = True, None
        send(t, 0., 0.)
        events.append({'event': 'stop', 't': t, 'reason': reason})

    for k in range(round(duration/.01)):
        elapsed = k*.01
        t, steady = 10.+elapsed, 100.+elapsed
        truth = np.array([4.-.08*elapsed, 0.])
        sup.observe_clock(t, steady)
        for item in list(queue):
            arrival, end, v, w, pid = item
            if arrival <= t+1e-9:
                queue.remove(item)
                if v == 0. and w == 0.:
                    cmd_v = cmd_w = 0.; lease_end = t
                elif t < end:
                    cmd_v, cmd_w, lease_end = v, w, end
        if t >= lease_end-1e-10:
            if cmd_v != 0. or cmd_w != 0.:
                lease_stops += 1
            cmd_v = cmd_w = 0.
        if k % 3 == 0:
            sup.set_state(State(t, steady, x, y, yaw, velocity))
        if k % 2 == 0:
            if k:
                kf.predict(); kf.update(truth+rng_obs.normal(0., noise, 2))
            latest = {'id': 'a', 'frame': 'world', 'stamp': t, 'valid_until': t+.2,
                      'stamp_basis': 'gazebo_world_update', 'valid': True, 'acceleration_std': .05,
                      'forecast_dt': .1, 'mean': kf.mean.tolist(), 'covariance': kf.cov.tolist()}
            if sup.reason == 'line search failed; retained prior plan' and sup.plan is not None:
                try:
                    safe = recheck_remaining_plan(sup.plan, sup.state, t, sup.plan_end(sup.plan),
                                                  (latest,), cfg, speed)['safe']
                except (ValueError, KeyError, TypeError):
                    safe = False
                if not safe:
                    stop(t, 'new posterior recheck failed')
        if recovery:
            if abs(velocity) <= .05 and cmd_v == 0 and cmd_w == 0:
                stop_since = t if stop_since is None else stop_since
            else:
                stop_since = None
        if pending is not None and t+1e-9 >= pending[0]:
            _, result = pending; pending = None
            was_plan = sup.plan
            if not result.accepted or not result.success:
                rejection += 1
                rejection_reasons['solver_failure'] += 1
                events.append({'event': 'solver_rejected', 't': t, 'status': result.status,
                               'fallback_reason': result.fallback_reason,
                               'first_step_slack': result.first_step_slack})
                kept = False
                if not recovery and was_plan is not None and latest is not None:
                    try:
                        proof = recheck_remaining_plan(was_plan, sup.state, t, sup.plan_end(was_plan),
                                                       (latest,), cfg, speed)
                        kept = (proof['safe'] and sup.retain_after_linesearch_failure(
                            result, t, steady, (latest,), cfg['safety']['first_step_slack_limit'],
                            was_plan, sup.state, sup.plan_end(was_plan)))
                    except (ValueError, KeyError, TypeError):
                        pass
                if kept:
                    retained_count += 1
                    events.append({'event': 'retained', 't': t, 'plan': was_plan.request.plan_id})
                else:
                    stop(t, 'solver rejection')
            elif recovery and (stop_since is None or t-stop_since < 1.):
                rejection += 1
                rejection_reasons['recovery_wait'] += 1
            else:
                last_v = sup.sent_v
                if sup.accept(result, t, steady):
                    recovery, stop_since = False, None
                    if t+.1 <= sup.plan_end(result)+1e-10:
                        omega = sup.control_at(result, t)[1]
                        send(t, last_v, omega, result)
                elif sup.reason != 'replacement too short for lease':
                    rejection += 1
                    rejection_reasons[sup.reason] += 1
                    stop(t, sup.reason)
                else:
                    rejection += 1
                    rejection_reasons['replacement too short for lease'] += 1
        if sup.plan is not None and sup.watchdog(t, steady):
            stop(t, 'plan or prediction expired')
        if k % 5 == 0:
            if sup.plan is not None and t+.1 <= sup.plan_end(sup.plan)+1e-10:
                if sup.reason == 'line search failed; retained prior plan':
                    try:
                        safe = recheck_remaining_plan(sup.plan, sup.state, t, sup.plan_end(sup.plan),
                                                      (latest,), cfg, speed)['safe']
                    except (ValueError, KeyError, TypeError):
                        safe = False
                    if not safe:
                        stop(t, 'publish recheck failed')
                if sup.plan is not None:
                    v, w = sup.tick(t, steady)
                    send(t, v, w, sup.plan)
            elif sup.plan is None and (cmd_v != 0 or cmd_w != 0):
                send(t, 0., 0.)
        state = sup.state
        if (pending is None and state is not None and latest is not None and
                (last_request is None or state.stamp > last_request+1e-9) and
                latest['stamp'] <= state.stamp and t+.1 <= latest['valid_until'] and
                sup.fresh(t, steady)):
            req = sup.request(t, steady, (4., 0.))
            if req is not None:
                req = replace(req, obstacles=(latest,), prediction_deadline=latest['valid_until'], speed_limit=speed)
                pred = align_prediction(latest, state.stamp, cfg)
                out = solver.solve([state.x, state.y, state.yaw, state.v], [4., 0.], req.previous,
                                   [pred], np.random.default_rng(20261032+seed+req.plan_id),
                                   allow_negative_initial=True, allow_above_limit_initial=True)
                inject = mode == 'delay_fault' and elapsed >= next_fault
                if inject:
                    next_fault += 5.; faults += 1
                delay = 0. if mode == 'ideal' else float(rng_delay.choice(delays))
                controls = tuple(tuple(float(v) for v in row) for row in out.controls[:3])
                result = Result(req, out.accepted and not inject, out.solver_success and not inject,
                                *controls[0], delay, status=8 if inject else out.status,
                                controls=controls, predicted=tuple(map(tuple, out.states)),
                                fallback_reason='solver_failure' if inject else out.fallback_reason,
                                first_step_slack=float(out.slack[0, 0]))
                pending = (t+delay, result)
                request_count += 1; last_request = state.stamp
        center = math.hypot(x-truth[0], y-truth[1])
        sigma = math.sqrt(max(0., float(np.linalg.eigvalsh(kf.cov[:2, :2])[-1])))
        required = .5+cfg['safety']['d_min']+math.sqrt(-2*math.log(cfg['safety']['delta']))*sigma
        samples.append({'t': elapsed, 'x': x, 'y': y, 'speed': velocity, 'cmd_v': cmd_v,
                        'distance': center, 'reference': required, 'margin': center-required,
                        'position_estimation_error': float(np.linalg.norm(kf.mean[:2]-truth)),
                        'velocity_estimation_error': float(np.linalg.norm(kf.mean[2:]-[-.08, 0.]))})
        if center <= .5:
            outcome = 'distance_abort'; break
        if math.hypot(x-4., y) <= .1 and abs(velocity) <= .05:
            outcome = 'goal'; break
        # Ideal velocity-tracking plant: only sampled publication delay and
        # lease expiry are modelled, not Gazebo inertia or slip.
        velocity = cmd_v
        x += velocity*math.cos(yaw)*.01
        y += velocity*math.sin(yaw)*.01
        yaw += cmd_w*.01
        if (cmd_v != 0 or cmd_w != 0) and t >= lease_end+1e-10:
            stale_execution = True
    return {'seed': seed, 'mode': mode, 'speed': speed, 'outcome': outcome, 'requests': request_count,
            'rejections': rejection, 'faults': faults, 'retained': retained_count, 'stops': stops,
            'lease_expiry_stops': lease_stops, 'rejection_reasons': dict(rejection_reasons), 'observation_std': noise,
            'stale_execution': stale_execution, 'samples': samples, 'events': events}


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seeds', type=int, nargs='+', default=[17, 42, 73])
    p.add_argument('--duration', type=float, default=35.)
    p.add_argument('--speed', type=float, default=.25)
    p.add_argument('--observation-noise', type=float, default=.05)
    p.add_argument('--modes', nargs='+', choices=('ideal', 'delay', 'delay_fault'),
                   default=('ideal', 'delay', 'delay_fault'))
    p.add_argument('--trace', type=Path, default=ROOT/'results/13_r3_closed_20261118/head_on_01/run/experiment/controller.jsonl')
    args = p.parse_args()
    delays = delay_profile(args.trace)
    trials = [trial(seed, delays, mode, args.duration, args.speed, args.observation_noise)
              for mode in args.modes for seed in args.seeds]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({'caveat': __doc__, 'trace': str(args.trace),
        'solve_delay_samples': delays, 'command_delay': .01, 'trials': trials}, indent=2, allow_nan=False)+'\n')
    for tr in trials:
        print(tr['mode'], tr['seed'], tr['outcome'], 'min_margin',
              round(min(x['margin'] for x in tr['samples']), 4), 'reject', tr['rejections'],
              'stops', tr['stops'], 'retained', tr['retained'], 'faults', tr['faults'],
              'expired_executed', tr['stale_execution'], flush=True)
