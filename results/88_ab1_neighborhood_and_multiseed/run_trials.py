from pathlib import Path
import json
import os
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'tools/scene_video'))
from view_session import allocate

entries = json.loads((OUT / 'preflight.json').read_text())
env = dict(
    os.environ,
    PYTHONPATH=str(ROOT / 'sa_srm_mpc_ros/tools') + os.pathsep + os.environ.get('PYTHONPATH', ''),
    PYTHONDONTWRITEBYTECODE='1',
    OPENBLAS_NUM_THREADS='1',
    OMP_NUM_THREADS='1',
    MKL_NUM_THREADS='1',
    ROS_LOCALHOST_ONLY='1',
    GAZEBO_MODEL_DATABASE_URI='',
)
(OUT / 'trials').mkdir(exist_ok=True)
phase = sys.argv[1]

# Build list of (variant_entry, scenario, condition, noise, delay, scan_seed, base_name)
jobs = []
if phase == 'A':
    for e in entries:
        v = e['variant']
        jobs.append((e, 'crossing', 'nominal', '0', '0', '1', f'{v}_crossing_nominal'))
        jobs.append((e, 'crossing', 'impaired', '0.01', '0.05', '4401', f'{v}_crossing_impaired'))
        jobs.append((e, 'dual', 'nominal', '0', '0', '1', f'{v}_dual_nominal'))
elif phase == 'B':
    selection = json.loads((OUT / 'selection.json').read_text())
    if not selection.get('part_a_complete'):
        raise RuntimeError('Part A is incomplete')
    for winner in selection['winners']:
        e = next(x for x in entries if x['variant'] == winner)
        for scene, cond, noise, delay, seed in [
            ('dual', 'impaired', '0.01', '0.05', '4501'),
            ('mixed', 'nominal', '0', '0', '1'),
            ('mixed', 'impaired', '0.01', '0.05', '4601'),
            ('occlusion', 'nominal', '0', '0', '1'),
            ('occlusion', 'impaired', '0.01', '0.05', '4701'),
        ]:
            jobs.append((e, scene, cond, noise, delay, seed, f'{winner}_{scene}_{cond}'))
elif phase == 'C':
    champ_info = json.loads((OUT / 'champion.json').read_text())
    champ = champ_info['champion']
    e = next(x for x in entries if x['variant'] == champ)
    multiseed_map = {
        'crossing': [4402, 4403, 4404],
        'dual': [4502, 4503, 4504],
        'mixed': [4602, 4603, 4604],
        'occlusion': [4702, 4703, 4704],
    }
    for scene, seeds in multiseed_map.items():
        for seed in seeds:
            jobs.append((
                e, scene, f'impaired_s{seed}', '0.01', '0.05', str(seed),
                f'{champ}_{scene}_impaired_s{seed}',
            ))
else:
    raise ValueError(f'Unknown phase: {phase}')

for e, scene, condition, noise, delay, scan_seed, base in jobs:
    for attempt in range(3):
        name = base + ('' if attempt == 0 else '_launch_recovery' if attempt == 1 else f'_launch_recovery_{attempt}')
        trial = OUT / 'trials' / name
        if trial.exists():
            existing = [
                json.loads(x)
                for x in (OUT / 'execution.jsonl').read_text().splitlines()
                if json.loads(x)['attempt'] == name
            ]
            if not existing:
                raise RuntimeError(f'Unrecorded attempt {name}')
            if existing[0]['runner_exit'] == 0 or existing[0]['controller_request_seen']:
                break
            continue
        domain, port, locks = allocate(OUT / 'session_locks')
        try:
            cmd = [
                sys.executable,
                str(ROOT / 'sa_srm_mpc_ros/tools/run_wall_smoke.py'),
                '--output', str(trial),
                '--mpc-root', str(OUT / 'mpc_roots' / e['variant']),
                '--scene', 'scene1',
                '--scenario', scene,
                '--mode', 'motion',
                '--seconds', '90',
                '--post-goal-seconds', '8' if scene == 'occlusion' else '0',
                '--scan-noise-std', noise,
                '--scan-delay', delay,
                '--scan-seed', scan_seed,
                '--speed-limit', '0.28',
                '--domain', str(domain),
                '--port', str(port),
            ]
            print(f'START {name}', flush=True)
            start = time.monotonic()
            with (OUT / f'{name}_runner.log').open('x') as log:
                code = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
            record = {
                'phase': phase,
                'variant': e['variant'],
                'scenario': scene,
                'condition': condition,
                'scan_seed': int(scan_seed),
                'attempt': name,
                'runner_exit': code,
                'wall_s': time.monotonic() - start,
                'command': cmd,
            }
            for label, script in [
                ('evaluate', ROOT / 'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),
                ('posthoc', ROOT / 'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py'),
            ]:
                if trial.exists():
                    with (trial / f'{label}.log').open('w') as log:
                        record[f'{label}_exit'] = subprocess.run(
                            [sys.executable, str(script), str(trial)],
                            env=env, stdout=log, stderr=subprocess.STDOUT,
                        ).returncode
            trace = (trial / 'controller.jsonl').read_text() if (trial / 'controller.jsonl').exists() else ''
            record['controller_request_seen'] = '"event": "request"' in trace
            with (OUT / 'execution.jsonl').open('a') as f:
                f.write(json.dumps(record) + '\n')
                f.flush()
                os.fsync(f.fileno())
            print(f'DONE {name} exit={code} request={record["controller_request_seen"]} wall={record["wall_s"]:.1f}s', flush=True)
        finally:
            for lock in locks:
                lock.close()
        time.sleep(2)
        if code == 0 or record['controller_request_seen']:
            break
    else:
        print(f'LAUNCH FAILED {base}', flush=True)
