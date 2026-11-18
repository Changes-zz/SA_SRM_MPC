"""Run the existing R1 guard with a separate read-only diagnostic process."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
PROBE = ROOT / 'results/r1_environment_stall_20261117/probe.py'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--seconds', type=float, default=90.)
    parser.add_argument('--scope', action='store_true')
    args, trial_args = parser.parse_known_args()
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=False)
    guard = probe = None; error = None; rc = None
    with (out/'guard_output.log').open('w') as glog, (out/'probe_output.log').open('w') as plog:
        try:
            guard = subprocess.Popen([sys.executable, str(ROOT/'sa_srm_mpc_gazebo/test/r1_experiment.py'),
                                      '--out', str(out/'experiment'), '--seconds', str(args.seconds), *trial_args],
                                     stdout=glog, stderr=subprocess.STDOUT, start_new_session=True)
            cmd = [sys.executable, str(PROBE), '--guard-pid', str(guard.pid), '--out', str(out/'probe.jsonl'),
                   '--seconds', str(args.seconds+20)]
            if args.scope: cmd = ['systemd-run', '--user', '--scope', '--quiet', *cmd]
            probe = subprocess.Popen(cmd, stdout=plog, stderr=subprocess.STDOUT, start_new_session=True)
            while guard.poll() is None:
                if probe.poll() is not None:
                    error = 'independent probe exited'; guard.send_signal(signal.SIGINT); break
                time.sleep(.1)
            try: rc = guard.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(guard.pid, signal.SIGKILL); rc = guard.wait(timeout=3)
        finally:
            if guard is not None and guard.poll() is None:
                guard.send_signal(signal.SIGINT)
                try: guard.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(guard.pid, signal.SIGKILL); guard.wait(timeout=3)
            if probe is not None and probe.poll() is None:
                os.killpg(probe.pid, signal.SIGINT)
                try: probe.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(probe.pid, signal.SIGKILL); probe.wait(timeout=3)
            result = {'guard_exit': rc, 'probe_exit': probe.returncode if probe else None, 'error': error}
            (out/'wrapper_summary.json').write_text(json.dumps(result, indent=2)+'\n')
            print(json.dumps(result), flush=True)
    if rc != 0 or error or probe is None or probe.returncode != 0: raise SystemExit(1)


if __name__ == '__main__': main()
