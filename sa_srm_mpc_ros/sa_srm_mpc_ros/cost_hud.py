"""Small read-only RViz telemetry payload; no recomputation of MPC objectives."""
import json
import math

TERMS = ('goal', 'control', 'risk', 'slack', 'total')


def horizon_description(horizon, dt, dt_schedule=None):
    """Describe the configured grid; never change the grid used by the solver."""
    steps = [dt] * horizon if dt_schedule is None else list(dt_schedule)
    if (len(steps) != horizon or any(isinstance(v, bool) or not math.isfinite(v) or v <= 0 for v in steps)):
        raise ValueError('invalid HUD prediction grid')
    groups = []
    for value in steps:
        if groups and value == groups[-1][1]:
            groups[-1][0] += 1
        else:
            groups.append([1, value])
    label = '+'.join(f'{count}×{value:g}' for count, value in groups)
    return math.fsum(steps), label


def terminal_max(values):
    """Accept explicit per-target endpoints or full per-target prediction rows."""
    try:
        endpoints = [float(v[-1] if isinstance(v, (tuple, list)) else v) for v in values]
        return max(endpoints) if endpoints and all(math.isfinite(v) and v >= 0 for v in endpoints) else None
    except (TypeError, ValueError, IndexError, OverflowError):
        return None


def terminal_telemetry(result, config=None):
    """Observe the completed request without rerunning any objective or solver."""
    sigma = terminal_max(result.sigma_end)
    theta = terminal_max(result.theta_end)
    if theta is None:
        theta = terminal_max(result.theta)
    if sigma is None:
        sigma = terminal_max(getattr(result, 'sigma', ()))
    if sigma is None and config is not None and result.request.obstacles:
        # Legacy Result does not carry full sigma. Reuse the original CV and
        # uncertainty functions, on the same request posterior/configuration.
        from .srm_shadow import align_prediction
        from risk.adaptive_theta import compute_prediction_uncertainty
        try:
            sigma = max(float(compute_prediction_uncertainty(align_prediction(
                obstacle, result.request.state.stamp, config,
                expected_acceleration_std=result.request.expected_acceleration_std,
                fixed_frame=result.request.fixed_frame)['cov_states'][-1:, :2, :2])[0])
                for obstacle in result.request.obstacles)
        except Exception:
            # Optional diagnostics must never interrupt result acceptance or
            # command publication, even if a legacy posterior is malformed.
            sigma = None
    return sigma, theta


def scene_status(scene):
    """A coasting track alone is not proof that a sensor blackout was injected."""
    if not scene or not scene.get('valid'):
        return None
    coasting = any(o.get('status') == 'coasting' for o in scene.get('obstacles', ()))
    blackout = scene.get('blackout_active') is True
    return 'BLACKOUT / COASTING' if blackout and coasting else 'BLACKOUT' if blackout else 'COASTING' if coasting else None


def cost_hud_json(costs, *, stamp, speed, elapsed, accepted, horizon, dt, plan_id,
                  dt_schedule=None, sigma_end=None, theta_end=None, status_label=None):
    payload = {'schema': 1, 'valid': False}
    try:
        raw = {key: float(dict(costs)[key]) for key in TERMS}
        n = int(horizon)
        if (isinstance(horizon, bool) or n != horizon or not 1 <= n <= 1000 or
                not all(math.isfinite(v) for v in (stamp, speed, elapsed, dt)) or
                stamp < 0 or elapsed < 0 or dt <= 0 or type(accepted) is not bool or
                not math.isfinite(n*dt) or not math.isfinite(elapsed*1000.) or
                not all(math.isfinite(v) and v >= 0 for v in raw.values()) or
                not math.isclose(sum(raw[k] for k in TERMS[:4]), raw['total'], rel_tol=1e-8, abs_tol=1e-8)):
            return json.dumps(payload)
        total_time, label = horizon_description(n, dt, dt_schedule)
        if not math.isfinite(total_time):
            return json.dumps(payload)
        payload.update(valid=True, stamp=float(stamp), speed=float(speed), solve_ms=elapsed*1000.,
                       accepted=accepted, N=n, dt=float(dt), T=total_time,
                       horizon_label=label, plan_id=int(plan_id), raw=raw)
        for name, value in (('sigma_end', sigma_end), ('theta_end', theta_end)):
            if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value >= 0:
                payload[name] = float(value)
        if 'theta_end' in payload:
            payload['theta_saturated'] = math.isclose(payload['theta_end'], 5., abs_tol=1e-8)
        if isinstance(status_label, str) and 0 < len(status_label) <= 64 and status_label.isprintable():
            payload['status_label'] = status_label
    except (KeyError, TypeError, ValueError, OverflowError):
        pass
    return json.dumps(payload, allow_nan=False, separators=(',', ':'))
