"""Isolated-process ShadowEngine probe, printing JSON for the parent test."""
import json
import sys
import numpy as np
from pathlib import Path
from sa_srm_mpc_ros.worker import _preload_stage4

engine = _preload_stage4(Path(sys.argv[1]))
obstacles = []
for i, (x, y, vx, vy) in enumerate([(2.7, -1.5, 0., .3), (3.5, 1.8, -.1, -.2)]):
    obstacles.append(dict(id=str(i), frame='world', stamp=1., valid=True, valid_until=10.,
                          acceleration_std=.05, forecast_dt=.1, mean=[x,y,vx,vy],
                          covariance=np.diag([.01,.01,.01,.01]).tolist(), radius=.2))
request = dict(state=[0.,0.,0.,0.], stamp=1., goal=[4.,0.], previous=[0.,0.],
               speed_limit=1., obstacles=obstacles, seed=123, stamp_basis='lidar_scan',
               static_obstacles=[[1.2, 1.25, .2], [2., -1.25, .2]])
results = []
for k in range(10):
    request['seed'] = 123+k
    request['state'] = [0.01*k, 0., 0., .1]
    out = engine.solve(request)
    results.append(dict(accepted=out['accepted'], solver_success=out['solver_success'],
                        reason=out['fallback_reason'], elapsed=out['solve_seconds'],
                        finite=bool(np.isfinite(out['controls']).all() and np.isfinite(out['states']).all()),
                        shape=[len(out['controls']), len(out['states']), len(out['theta']), len(out['sigma'])],
                        costs=out['costs']))
print(json.dumps(results))
