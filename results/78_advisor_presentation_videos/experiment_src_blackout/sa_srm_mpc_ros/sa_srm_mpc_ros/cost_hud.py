"""Small read-only RViz telemetry payload; no recomputation of MPC objectives."""
import json
import math

TERMS = ('goal', 'control', 'risk', 'slack', 'total')


def cost_hud_json(costs, *, stamp, speed, elapsed, accepted, horizon, dt, plan_id):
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
        payload.update(valid=True, stamp=float(stamp), speed=float(speed), solve_ms=elapsed*1000.,
                       accepted=accepted, N=n, dt=float(dt), T=n*dt, plan_id=int(plan_id), raw=raw)
    except (KeyError, TypeError, ValueError, OverflowError):
        pass
    return json.dumps(payload, allow_nan=False, separators=(',', ':'))
