#!/usr/bin/env python3
"""Run isolated wall trials sequentially; evaluate only after each world stops."""
import argparse
import json
import hashlib
import os
from pathlib import Path
import subprocess
import sys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--repetitions', type=int, default=3)
    p.add_argument('--scenarios', nargs='+', choices=('crossing','dual','mixed','occlusion'),
                   default=['crossing','dual','mixed','occlusion'])
    p.add_argument('--impaired', action='store_true')
    p.add_argument('--mpc-root', type=Path)
    p.add_argument('--speed-limit', type=float)
    p.add_argument('--domain', type=int, default=231)
    p.add_argument('--port', type=int, default=11451)
    p.add_argument('--resume', action='store_true', help='skip completed trials only after source hash verification')
    p.add_argument('--continue-after-failure', action='store_true', help='diagnostic simulation only; retain failed trials and run remaining cases')
    args = p.parse_args()
    if args.repetitions < 1: p.error('repetitions must be positive')
    args.output.mkdir(parents=True, exist_ok=args.resume)
    tools = Path(__file__).resolve().parent
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    for scene in args.scenarios:
        for i in range(1, args.repetitions+1):
            trial = args.output/f'{scene}_{i:02d}'
            if args.resume and (trial/'summary.json').exists():
                root=tools.parents[1]
                for name,digest in json.loads((trial/'source_sha256.json').read_text()).items():
                    if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:
                        raise SystemExit('Cannot resume with different source: '+name)
                metadata=json.loads((trial/'trial.json').read_text())
                mpc_root=(args.mpc_root or root).resolve()
                for name,digest in metadata.get('mpc_config_sha256',{}).items():
                    if hashlib.sha256((mpc_root/name).read_bytes()).hexdigest()!=digest:
                        raise SystemExit('Cannot resume with different MPC config: '+name)
                if args.speed_limit is not None and args.speed_limit != metadata['speed_limit_mps']:
                    raise SystemExit('Cannot resume with different speed limit')
                print('Retained completed trial '+str(trial),flush=True)
                continue
            cmd = [sys.executable,str(tools/'run_wall_smoke.py'),'--output',str(trial),
                '--scene','scene1','--scenario',scene,'--mode','motion','--seconds','90',
                '--post-goal-seconds', '8' if scene=='occlusion' else '0']
            cmd += ['--domain',str(args.domain),'--port',str(args.port)]
            if args.mpc_root: cmd += ['--mpc-root',str(args.mpc_root.resolve())]
            if args.speed_limit is not None: cmd += ['--speed-limit',str(args.speed_limit)]
            if args.impaired:
                cmd += ['--scan-noise-std','.01','--scan-delay','.05','--scan-seed',str(4400+100*args.scenarios.index(scene)+i)]
            subprocess.run(cmd, env=env, check=True)
            with (trial/'evaluation.log').open('w') as log:
                subprocess.run([sys.executable,str(tools/'evaluate_wall_dynamic.py'),str(trial)],
                               env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
            s = json.loads((trial/'summary.json').read_text())
            if (args.output/'STOP_AFTER_TRIAL').exists():
                print('Stopped after completed trial by STOP_AFTER_TRIAL', flush=True)
                return
            print(json.dumps({'trial':str(trial),**{k:s[k] for k in ('goal_reached','acceptance_fraction',
                'solve_p95_s','dynamic_gap_estimate_m','minimum_wall_gap_estimate_m',
                'matched_nees_95_coverage','rejection_reasons')}}),flush=True)
            gaps = [v for v in s['dynamic_gap_estimate_m'].values() if v is not None]
            if (not s['goal_reached'] or not gaps or min(gaps) < .02 or
                    s['minimum_wall_gap_estimate_m'] is None or s['minimum_wall_gap_estimate_m'] < .02):
                print('Trial failed arrival/clearance criteria; retained for diagnosis',flush=True)
                if not args.continue_after_failure:
                    raise SystemExit(1)


if __name__ == '__main__': main()
