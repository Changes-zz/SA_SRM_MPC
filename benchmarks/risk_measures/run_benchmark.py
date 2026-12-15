#!/usr/bin/env python3
"""Sequential, resumable Exp 90. Each attempt is recorded and fsynced."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'tools/scene_video'))
from view_session import allocate
METHODS = ('SA_SRM_MPC', 'Zhu2019_CC_MPC', 'Groot2021_S_MPCC', 'Hakobyan2019_CVaR_MPC', 'Hakobyan2023_DR_MPC', 'Hakobyan2023_DR_MPC_a80')
ABLATION_METHODS = ('SRM_Fixed_Low', 'SRM_Fixed_High', 'SA_SRM_NoClosing')
SEEDS = {'crossing': 4401, 'dual': 4501, 'mixed': 4601, 'occlusion': 4701}
LEDGER = OUT / 'execution.jsonl'

def records():
    if not LEDGER.exists(): return []
    return [json.loads(x) for x in LEDGER.read_text().splitlines() if x.strip()]

def environment():
    raw = subprocess.check_output(['bash', '-c', 'source "$1" && source "$2" && source "$3" && env -0', 'bash', '/opt/ros/humble/setup.bash', '/home/changes/Research/perception_ws/install/setup.bash', str(ROOT/'runtime_ros/install/setup.bash')])
    env = dict(x.split('=', 1) for x in raw.decode().split('\0') if '=' in x)
    env.update(PYTHONPATH=str(ROOT/'sa_srm_mpc_ros/tools') + os.pathsep + env.get('PYTHONPATH', ''), PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', ROS_LOCALHOST_ONLY='1', GAZEBO_MODEL_DATABASE_URI='')
    return env

def request_seen(path):
    if not path.exists(): return False
    for line in path.open():
        try:
            if json.loads(line).get('event') == 'request': return True
        except (ValueError, AttributeError): pass
    return False

def valid_outputs(trial, scenario):
    try:
        names = ['summary.json', 'posthoc_metrics.json'] + (['posthoc_hold_metrics.json'] if scenario == 'occlusion' else [])
        return all(isinstance((v := json.loads((trial/n).read_text(), parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))), dict) and bool(v) for n in names)
    except (OSError, ValueError):
        return False

def run(method, scenario, condition, seed, env):
    suffix = 'nominal_clean' if condition == 'audit' else f'{condition}_{seed}'
    base = f'{method}_{scenario}_{suffix}'
    for i in range(3):
        name = base if i == 0 else f'{base}_launch_recovery_{i}'
        trial = OUT/'trials'/name
        prior = [r for r in records() if r['attempt'] == name]
        if prior:
            if len(prior) != 1: raise RuntimeError('Duplicate ledger attempt: '+name)
            r = prior[0]
            if r['runner_exit'] == 0 or r['controller_request_seen']:
                if r['runner_exit'] or r.get('evaluate_exit') != 0 or r.get('posthoc_exit') != 0 or not all((trial/p).is_file() for p in (('summary.json','posthoc_metrics.json','posthoc_hold_metrics.json') if scenario == 'occlusion' else ('summary.json','posthoc_metrics.json'))) or (scenario == 'occlusion' and r.get('posthoc_hold_exit') != 0) or not valid_outputs(trial, scenario): raise RuntimeError('Recorded trial needs review: '+name)
                print('SKIP', name, flush=True); return
            continue
        if trial.exists() or (OUT/(name+'_runner.log')).exists(): raise RuntimeError('Unrecorded attempt needs manual recovery: '+name)
        domain, port, locks = allocate(OUT/'session_locks')
        noise, delay = {'nominal': ('0','0'), 'audit': ('0','0'), 'impaired': ('0.01','0.05'), 'moderate': ('0.025','0.08'), 'stress': ('0.04','0.12')}[condition]
        cmd = [sys.executable, str(ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py'), '--output', str(trial), '--mpc-root', str(ROOT/'benchmarks/risk_measures/mpc_roots'/method), '--scene', 'scene1', '--scenario', scenario, '--mode', 'motion', '--seconds', '90', '--post-goal-seconds', '8' if scenario == 'occlusion' else '0', '--speed-limit', '0.28', '--scan-noise-std', noise, '--scan-delay', delay, '--scan-seed', str(seed), '--domain', str(domain), '--port', str(port)]
        try:
            print('START', name, flush=True); start = time.monotonic()
            with (OUT/(name+'_runner.log')).open('x') as log:
                code = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
            rec = dict(base=base, method=method, scenario=scenario, condition=condition, scan_seed=seed, attempt=name, runner_exit=code, wall_s=time.monotonic()-start, command=cmd, controller_request_seen=request_seen(trial/'controller.jsonl'))
            for label, script in [('evaluate', ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'), ('posthoc', Path(__file__).resolve().parent/'posthoc_metrics.py')]:
                if trial.exists():
                    with (trial/(label+'.log')).open('x') as log:
                        rec[label+'_exit'] = subprocess.run([sys.executable, str(script), str(trial)], env=env, stdout=log, stderr=subprocess.STDOUT).returncode
            if scenario == 'occlusion' and trial.exists():
                with (trial/'posthoc_hold.log').open('x') as log:
                    rec['posthoc_hold_exit'] = subprocess.run([sys.executable, str(Path(__file__).resolve().parent/'posthoc_hold.py'), str(trial), '--output', str(trial/'posthoc_hold_metrics.json')], env=env, stdout=log, stderr=subprocess.STDOUT).returncode
            with LEDGER.open('a') as f:
                f.write(json.dumps(rec, allow_nan=False)+'\n'); f.flush(); os.fsync(f.fileno())
            print('DONE', name, 'exit', code, 'request', rec['controller_request_seen'], flush=True)
        finally:
            for lock in locks: lock.close()
        if code == 0 or rec['controller_request_seen']:
            if code != 0 or rec.get('evaluate_exit') != 0 or rec.get('posthoc_exit') != 0 or (scenario == 'occlusion' and rec.get('posthoc_hold_exit') != 0) or not valid_outputs(trial, scenario): raise RuntimeError('Motion or evaluation failure: '+name)
            return
        time.sleep(2)
    raise RuntimeError('Three launch failures: '+base)

def main():
    global OUT, LEDGER
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--part', choices=('occlusion_standard','standard','stress','audit','all','smoke_gate','moderate_72','stress_72','ablation_72','ablation_std_stress'), default='occlusion_standard')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--methods', help='Comma-separated method subset')
    parser.add_argument('--scenarios', help='Comma-separated scenario subset')
    args = parser.parse_args()
    defaults = {'occlusion_standard': '91_occlusion_risk_comparison',
                'smoke_gate': '92_solver_fix_smoke_gate',
                'moderate_72': '92_moderate_degradation_72',
                'stress_72': '93_stress_multiseed_72',
                'ablation_72': '95_sa_srm_ablation',
                'ablation_std_stress': '95_sa_srm_ablation'}
    if args.output is None and args.part not in defaults: parser.error('--output is required for this part')
    OUT = (args.output or ROOT/'results'/defaults[args.part]).resolve()
    LEDGER = OUT/'execution.jsonl'
    methods = args.methods.split(',') if args.methods else list(ABLATION_METHODS if args.part in ('ablation_72', 'ablation_std_stress') else ('SA_SRM_MPC',) if args.part == 'smoke_gate' else METHODS)
    scenarios = args.scenarios.split(',') if args.scenarios else (['occlusion'] if args.part == 'occlusion_standard' else list(SEEDS)[:3])
    if not methods or any(m not in METHODS + ABLATION_METHODS for m in methods): parser.error('Unknown method')
    if not scenarios or any(s not in SEEDS for s in scenarios): parser.error('Unknown scenario')
    if args.part == 'occlusion_standard' and scenarios != ['occlusion']: parser.error('occlusion_standard requires occlusion')
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT/'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        (OUT/'trials').mkdir(exist_ok=True)
        env = environment()
        if args.part in ('smoke_gate', 'moderate_72', 'stress_72', 'ablation_72', 'ablation_std_stress'):
            for scenario in scenarios:
                if scenario == 'occlusion':
                    continue
                first = SEEDS[scenario]
                if args.part == 'smoke_gate':
                    trials = [('impaired', first), ('stress', first + 1000)]
                elif args.part == 'moderate_72':
                    trials = [('moderate', first + 2000 + i) for i in range(4)]
                elif args.part == 'stress_72':
                    trials = [('stress', first + 1000 + i) for i in range(4)]
                else:
                    trials = [(condition, first + offset + i)
                              for condition, offset in (('impaired', 0), ('stress', 1000))
                              for i in range(4)]
                for condition, seed in trials:
                    for method in methods:
                        run(method, scenario, condition, seed, env)
        if args.part in ('all','audit') and 'crossing' in scenarios and 'Groot2021_S_MPCC' in methods: run('Groot2021_S_MPCC','crossing','audit',1,env)
        if args.part in ('all','standard','occlusion_standard'):
            for scenario in scenarios:
                first = SEEDS[scenario]
                seeds = [('nominal',1)] + [('impaired', n) for n in range(first,first+4)] if args.part == 'occlusion_standard' else [('impaired', n) for n in range(first+1,first+4)]
                for condition, seed in seeds:
                    for method in methods: run(method, scenario, condition, seed, env)
        if args.part in ('all','stress'):
            for scenario in scenarios:
                if scenario == 'occlusion': continue
                for method in methods: run(method, scenario, 'stress', SEEDS[scenario]+1000, env)
if __name__ == '__main__': main()
