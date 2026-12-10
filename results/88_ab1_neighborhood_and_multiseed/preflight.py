from pathlib import Path
import copy
import json
import math
import sys
import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT / 'sa_srm_mpc_ros'), str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine

# Variant parameters around AB1_synergy_mid:
# Fixed relative to AB1: goal_weight=8.0, R=[0.05, 0.06], D=[0.1, 0.12],
# slack_weight=2000.0, d_min=0.06, d_safe=0.65, objective_scale_mode=auto,
# yaw_rate=[-1.5, 1.5], seed_heading_tolerance=1.2
# Varied: (risk_weight, delta, v_ref, kappa)
VARIANTS = {
    'N0_AB1_anchor':     (0.6, 0.30, 1.00, 1.0),
    'N1_risk08':         (0.8, 0.30, 1.00, 1.0),
    'N2_delta025':       (0.6, 0.25, 1.00, 1.0),
    'N3_r08_d025':       (0.8, 0.25, 1.00, 1.0),
    'N4_r08_mild_brake': (0.8, 0.30, 0.35, 1.5),
    'N5_r08_d025_brake': (0.8, 0.25, 0.35, 2.0),
}

config = yaml.safe_load((ROOT / 'config.yaml').read_text())
integ = yaml.safe_load((ROOT / 'integration_config.yaml').read_text())
records = []

for name, (risk_w, delta, v_ref, kappa) in VARIANTS.items():
    p = {
        'goal': 8.0,
        'R': [0.05, 0.06],
        'D': [0.1, 0.12],
        'risk': risk_w,
        'slack': 2000.0,
        'delta': delta,
        'd_min': 0.06,
        'd_safe': 0.65,
        'v_ref': v_ref,
        'kappa': kappa,
        'mode': 'auto',
        'yaw_rate': [-1.5, 1.5],
        'seed_heading_tolerance': 1.2,
    }
    dest = OUT / 'mpc_roots' / name
    dest.mkdir(parents=True, exist_ok=True)
    for part in ('mpc', 'prediction', 'risk', 'integration', 'environment',
                 'sa_srm_mpc_gazebo', 'sa_srm_mpc_ros', 'settings.py'):
        link = dest / part
        if not link.exists():
            link.symlink_to(ROOT / part, target_is_directory=(part != 'settings.py'))
        assert link.resolve() == (ROOT / part).resolve()

    c = copy.deepcopy(config)
    i = copy.deepcopy(integ)
    c['cost'].update(goal_weight=p['goal'], control_diagonal=p['R'], change_diagonal=p['D'])
    c['limits']['yaw_rate'] = p['yaw_rate']
    c['solver']['seed_heading_tolerance'] = p['seed_heading_tolerance']
    i['risk']['weight'] = risk_w
    i['safety'].update(slack_weight=p['slack'], delta=delta, d_min=p['d_min'])
    i['loss'].update(d_safe=p['d_safe'], v_ref=v_ref, kappa=kappa)
    i['solver']['objective_scale_mode'] = p['mode']

    (dest / 'config.yaml').write_text(yaml.safe_dump(c, sort_keys=False))
    (dest / 'integration_config.yaml').write_text(yaml.safe_dump(i, sort_keys=False))

    engine = ShadowEngine(dest / 'integration_config.yaml')
    cfg = engine.config
    base = cfg['base']
    assert base.cost['goal_weight'] == p['goal']
    assert base.cost['control_diagonal'] == p['R']
    assert base.cost['change_diagonal'] == p['D']
    assert base.limits['yaw_rate'] == p['yaw_rate']
    assert base.solver['seed_heading_tolerance'] == p['seed_heading_tolerance']
    assert cfg['risk']['weight'] == risk_w
    assert cfg['safety']['slack_weight'] == p['slack']
    assert cfg['safety']['delta'] == delta
    assert cfg['safety']['d_min'] == p['d_min']
    assert cfg['safety']['first_step_slack_limit'] == 0.02
    assert cfg['safety']['first_step_min_surface_gap'] == 0.02
    assert cfg['loss']['d_safe'] == p['d_safe']
    assert cfg['loss']['v_ref'] == v_ref
    assert cfg['loss']['kappa'] == kappa
    assert cfg['solver']['objective_scale_mode'] == p['mode']
    assert c['model']['dt'] == i['model']['dt'] == cfg['model']['dt'] == 0.1
    assert c['model']['horizon'] == i['model']['horizon'] == cfg['model']['horizon'] == 20
    assert i['model']['sample_count'] == cfg['model']['sample_count'] == 64
    assert base.limits['speed'] == [0.0, 1.0]

    result = engine.solve({
        'state': [0.0, -1.0, math.pi / 2, 0.0],
        'goal': [0.0, 4.0],
        'previous': [0.0, 0.0],
        'speed_limit': 0.28,
        'stamp': 0.0,
        'obstacles': [],
        'seed': 4401,
        'static_obstacles': [],
    })
    assert result['accepted'] and result['solver_success']
    assert len(result['controls']) == 20 and all(
        math.isfinite(v) for row in result['controls'] for v in row
    )
    records.append({
        'variant': name,
        'parameters': p,
        'solver_success': result['solver_success'],
        'accepted': result['accepted'],
        'status': result['status'],
    })
    print(f'{name}: passed', flush=True)

(OUT / 'preflight.json').write_text(json.dumps(records, indent=2) + '\n')
