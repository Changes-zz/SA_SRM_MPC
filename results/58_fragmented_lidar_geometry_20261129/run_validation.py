"""Run all 16 canonical trials, testing the previously failing mixed first."""
from pathlib import Path
import json
import os
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]
OUTPUT = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO / 'tools/scene_video'))
from view_session import allocate

domain, port, locks = allocate(REPO / 'runtime_ros/log/view_sessions')
try:
    canonical = ['crossing', 'dual', 'mixed', 'occlusion']
    for scene in ['mixed', 'dual', 'crossing', 'occlusion']:
        for group, repetitions in [('nominal', 3), ('impaired', 1)]:
            for rep in range(1, repetitions+1):
                trial = OUTPUT / group / f'{scene}_{rep:02}'
                command = [sys.executable, str(REPO / 'sa_srm_mpc_ros/tools/run_wall_smoke.py'),
                    '--output', str(trial), '--scene', 'scene1', '--scenario', scene,
                    '--mode', 'motion', '--seconds', '90', '--post-goal-seconds',
                    '8' if scene == 'occlusion' else '0', '--domain', str(domain), '--port', str(port)]
                if group == 'impaired':
                    command += ['--scan-noise-std', '.01', '--scan-delay', '.05',
                                '--scan-seed', str(4400+100*canonical.index(scene)+rep)]
                subprocess.run(command, check=True, cwd=REPO,
                    env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
                with (trial / 'evaluation.log').open('w') as log:
                    subprocess.run([sys.executable, str(REPO / 'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),
                                    str(trial)], stdout=log, stderr=subprocess.STDOUT, check=True)
                summary = json.loads((trial / 'summary.json').read_text())
                print(json.dumps(dict(trial=str(trial), **{k: summary[k] for k in [
                    'goal_reached', 'dynamic_gap_estimate_m', 'minimum_wall_gap_estimate_m',
                    'acceptance_fraction', 'solve_p95_s', 'rejection_reasons']})), flush=True)
                gaps = [v for v in summary['dynamic_gap_estimate_m'].values() if v is not None]
                if (not summary['goal_reached'] or not gaps or min(gaps) < .02 or
                        summary['minimum_wall_gap_estimate_m'] is None or summary['minimum_wall_gap_estimate_m'] < .02):
                    raise SystemExit('Failed arrival/clearance criterion; retained, remaining trials not run')
finally:
    for lock in locks:
        lock.close()
