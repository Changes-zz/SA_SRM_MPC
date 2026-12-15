#!/usr/bin/env python3
"""Cold-start recorded solver requests; this does not reconstruct hidden warm starts."""
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'sa_srm_mpc_ros'))
from sa_srm_mpc_ros.srm_shadow import ShadowEngine

IDS = (53, 76, 78, 115, 116, 117)
path = ROOT/'results/90_multiseed_and_stress_comparison/trials/SA_SRM_MPC_dual_stress_5501/controller.jsonl'
rows = (json.loads(line) for line in path.open())
requests = {r['plan_id']: r for r in rows if r.get('event') == 'request' and r['plan_id'] in IDS}
if set(requests) != set(IDS):
    raise ValueError('missing recorded request')
for pid in IDS:
    row = requests[pid]
    for budget in (row['solve_budget'], .5):
        engine = ShadowEngine(ROOT/'benchmarks/risk_measures/mpc_roots/SA_SRM_MPC/integration_config.yaml')
        request = {k: row[k] for k in ('state', 'goal', 'previous', 'speed_limit', 'obstacles', 'static_obstacles')}
        request.update(stamp=row['state_stamp'], stamp_basis='lidar_scan',
                       expected_acceleration_std=row['obstacles'][0]['acceleration_std'] if row['obstacles'] else None,
                       seed=int(engine.config['simulation']['sampling_seed'])+pid, solve_budget=budget)
        result = engine.solve(request)
        states = np.asarray(result['states'])
        dt = engine.config['model']['dt']
        dynamic_gap = float('inf')
        for prediction, obstacle in zip(result['predictions'], row['obstacles']):
            means = np.asarray(prediction['mean_states'])
            first = means[0, :2] - means[0, 2:4]*dt
            path = np.vstack((first, means[:3, :2]))
            r0 = states[:3, :2] - path[:3]
            delta = states[1:4, :2] - path[1:4] - r0
            den = np.sum(delta*delta, axis=1)
            fraction = np.clip(np.divide(-np.sum(r0*delta, axis=1), den,
                                        out=np.zeros_like(den), where=den > 0), 0., 1.)
            dynamic_gap = min(dynamic_gap, float(np.min(np.linalg.norm(r0 + fraction[:, None]*delta, axis=1)))
                              - engine.config['loss']['robot_radius'] - obstacle['radius'])
        from integration.evaluation import static_segment_clearance
        clearance = static_segment_clearance(states[:4], row['static_obstacles'],
                                             engine.config['loss']['robot_radius'], 0.)
        static_gap = float(np.min(clearance)) if clearance.size else float('inf')
        floor = engine.config['safety']['first_step_min_surface_gap']
        if not result['accepted'] or min(dynamic_gap, static_gap) < floor - 1e-8:
            raise AssertionError(f'unsafe or rejected plan {pid}: dynamic={dynamic_gap}, static={static_gap}')
        print(json.dumps(dict(dynamic_gap=dynamic_gap, static_gap=static_gap, plan_id=pid, budget=budget, accepted=result['accepted'],
                              solver_success=result['solver_success'], reason=result['fallback_reason'],
                              seconds=result['solve_seconds'], violation=result['violation'],
                              control=result['controls'][0])))
