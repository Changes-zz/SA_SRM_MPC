"""Verify frozen inputs, treatment isolation and runtime risk semantics."""
import json
import os
import subprocess
import sys

from prepare_72 import (BASE, EXP67, EXP71, GROUPS, OUT, ROOT, SRC, VARIANTS,
                        check_hashes, design, fingerprint, integration_text, load, save, verify_frozen)


def runtime_env():
    env = os.environ.copy()
    for directory in ('tmp', 'ros_home', 'mpl', 'cache'):
        (OUT / directory).mkdir(exist_ok=True)
    env.update(PYTHONPATH=os.pathsep.join((str(SRC), str(ROOT), env.get('PYTHONPATH', ''))),
               PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               MKL_NUM_THREADS='1', TMPDIR=str(OUT / 'tmp'), ROS_HOME=str(OUT / 'ros_home'),
               MPLCONFIGDIR=str(OUT / 'mpl'), XDG_CACHE_HOME=str(OUT / 'cache'))
    return env


def import_check(env, cwd):
    code = ("from pathlib import Path; import mpc.robot_dynamics, integration.evaluation, sa_srm_mpc_ros.node; "
            "print('\\n'.join(str(Path(m.__file__).resolve()) for m in "
            "(mpc.robot_dynamics, integration.evaluation, sa_srm_mpc_ros.node)))")
    actual = subprocess.check_output([sys.executable, '-c', code], cwd=cwd, env=env, text=True).splitlines()
    assert actual == [str(SRC / p) for p in ('mpc/robot_dynamics.py', 'integration/evaluation.py',
                                             'sa_srm_mpc_ros/node.py')], actual
    return actual


def verify_configs():
    import yaml

    base = yaml.safe_load((BASE / 'integration_config.yaml').read_text())
    risk = dict(theta_min=0.0, theta_max=5.0, sigma_ref=0.5, weight=2.0)
    assert base['risk'] == risk
    assert base['solver']['objective_scale_mode'] == 'status8_retry'
    lidar = yaml.safe_load((BASE / 'lidar_config.yaml').read_text())['bridge']
    assert (lidar['segment_spacing'], lidar['max_static']) == (0.40, 64)
    overrides = {'adaptive': {}, 'theta0': {'fixed_theta': 0.0}, 'theta5': {'fixed_theta': 5.0},
                 'no_srm': {'weight': 0.0}}
    paths = {}
    for variant in VARIANTS:
        config = OUT / 'configs' / variant
        assert {p.name for p in config.iterdir()} == {p.name for p in BASE.iterdir()}
        for path in config.iterdir():
            if path.name == 'integration_config.yaml':
                assert not path.is_symlink() and path.read_text() == integration_text(variant)
                assert yaml.safe_load(path.read_text()) == dict(base, risk=risk | overrides[variant])
            else:
                assert fingerprint(path) == fingerprint(BASE / path.name)
            paths[str(path.relative_to(OUT))] = fingerprint(path)
    for group in GROUPS:
        path = OUT / f'ablation_manifest_{group}.json'
        assert load(path) == design(group)
        paths[path.name] = fingerprint(path)
    for path in (EXP67 / 'protected_sha256.json', EXP67 / 'frozen_source_sha256.json',
                 EXP67 / 'manifest_sha256.json', EXP71 / 'frozen_source_sha256.json'):
        paths[str(path)] = fingerprint(path)
    return paths


def smoke():
    import hashlib
    from unittest.mock import patch

    import numpy as np
    from integration.evaluation import CycleProblem
    from integration.solver import IntegratedSolver
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine

    request = dict(state=[0., 0., 0., .18], goal=[2., 0.], previous=[0., 0.],
                   stamp=10., speed_limit=.28, seed=20261032, static_obstacles=[],
                   obstacles=[dict(stamp=10., valid_until=11., acceleration_std=.05, valid=True,
                                   forecast_dt=.1, frame='world', mean=[.85, .20, -.12, -.15],
                                   covariance=np.diag([.0025, .0025, .01, .01]).tolist(), radius=.2)])
    samples = constraints = None
    evidence = {}
    for variant in VARIANTS:
        engine = ShadowEngine(OUT / 'configs' / variant / 'integration_config.yaml')
        assert isinstance(engine.solver, IntegratedSolver)
        contexts = []
        prepare = engine.solver.prepare_context

        def capture(*args):
            context = prepare(*args)
            contexts.append(context)
            return context

        with patch.object(engine.solver, 'prepare_context', side_effect=capture):
            result = engine.solve(request)
        context, = contexts
        theta = context.theta
        assert np.array_equal(theta, np.asarray(result['theta']))
        if variant in ('adaptive', 'no_srm'):
            assert np.all((theta > 0) & (theta < 5)) and np.all(np.diff(theta, axis=-1) > 0)
        else:
            assert np.all(theta == float(variant[-1]))
        assert samples is None or samples.tobytes() == context.samples.tobytes()
        samples = context.samples
        problem = CycleProblem(request['state'], request['goal'], request['previous'], context, engine.config)
        x = problem.pack(np.zeros((problem.n, 2)), np.zeros((1, problem.n)), [])
        margins = problem.evaluate(x)['constraint']
        assert margins.shape == (problem.n,) and np.min(margins) < 0
        assert constraints is None or np.array_equal(margins, constraints)
        constraints = margins
        if variant == 'no_srm':
            assert result['costs']['risk'] == 0.0 and result['risk_cost'] > 0.0
            costs = result['costs']
            assert costs['total'] == costs['goal'] + costs['control'] + costs['slack']
        evidence[variant] = dict(theta=theta.tolist(), weighted_risk=result['costs']['risk'],
                                 unweighted_risk=result['risk_cost'], chance_margins_m=margins.tolist(),
                                 mc_sha256=hashlib.sha256(samples.tobytes()).hexdigest())
    return evidence


def verify_gate():
    gate = load(OUT / 'preflight_passed.json')
    assert gate['passed']
    check_hashes(OUT, gate['declared_artifacts'])
    assert verify_frozen() == gate['integrity']
    return gate


def main():
    integrity = verify_frozen()
    paths = verify_configs()
    env = runtime_env()
    imports = import_check(env, OUT / 'configs/adaptive')
    # Use the verified child environment so the caller's script path cannot shadow the frozen source.
    result = subprocess.check_output([sys.executable, str(OUT / __file__), '--smoke'],
                                     cwd=OUT, env=env, text=True)
    save(OUT / 'preflight_passed.json', dict(passed=True, integrity=integrity,
         declared_artifacts=paths, frozen_imports=imports, smoke=json.loads(result)))
    print('Preflight passed. Protected files, frozen source and all four runtime treatments verified.')


if __name__ == '__main__':
    if sys.argv[1:] == ['--smoke']:
        print(json.dumps(smoke(), allow_nan=False))
    else:
        main()
