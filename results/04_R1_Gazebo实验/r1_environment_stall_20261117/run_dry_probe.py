"""Run the existing wheel-disabled trial plus one independent read-only probe."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',required=True)
    parser.add_argument('--min-seconds',type=float,default=120.)
    parser.add_argument('--seconds',type=float,default=150.)
    parser.add_argument('--probe-separate-scope',action='store_true',
                        help='run the read-only probe in a separate user systemd scope')
    parser.add_argument('--inject-guard-pause-at',type=float,default=None,
                        help='diagnostic calibration only: SIGSTOP guard during wheel-disabled run')
    args=parser.parse_args();out=Path(args.out).resolve();out.mkdir(parents=True,exist_ok=False)
    guard=probe=None;rc=None;probe_error=None;injection=None;guard_paused=False
    try:
        with (out/'guard_output.log').open('w') as glog,(out/'probe_output.log').open('w') as plog:
            guard=subprocess.Popen([sys.executable,str(ROOT/'sa_srm_mpc_gazebo/test/r1_experiment.py'),
                '--out',str(out/'experiment'),'--dry-run','--dry-min-seconds',str(args.min_seconds),
                '--seconds',str(args.seconds),'--position-tolerance','.02'],stdout=glog,stderr=subprocess.STDOUT,
                start_new_session=True)
            probe_cmd=[sys.executable,str(HERE/'probe.py'),'--guard-pid',str(guard.pid),
                '--out',str(out/'probe.jsonl'),'--seconds',str(args.seconds+20)]
            if args.probe_separate_scope:
                probe_cmd=['systemd-run','--user','--scope','--quiet',*probe_cmd]
            probe=subprocess.Popen(probe_cmd,
                stdout=plog,stderr=subprocess.STDOUT,start_new_session=True)
            started=time.monotonic()
            while guard.poll() is None:
                if probe.poll() is not None:
                    probe_error='diagnostic probe exited unexpectedly'
                    guard.send_signal(signal.SIGINT)
                    break
                if (args.inject_guard_pause_at is not None and injection is None and
                        time.monotonic()-started>=args.inject_guard_pause_at):
                    begin=time.monotonic();os.kill(guard.pid,signal.SIGSTOP);guard_paused=True
                    try:time.sleep(.6)
                    finally:os.kill(guard.pid,signal.SIGCONT);guard_paused=False
                    injection={'type':'guard_SIGSTOP','start':begin,'end':time.monotonic()}
                time.sleep(.1)
            try:rc=guard.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(guard.pid,signal.SIGKILL);rc=guard.wait(timeout=3)
    finally:
        if guard_paused and guard is not None:
            try:os.kill(guard.pid,signal.SIGCONT)
            except ProcessLookupError:pass
        if guard is not None and guard.poll() is None:
            guard.send_signal(signal.SIGINT)
            try:guard.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(guard.pid,signal.SIGKILL);guard.wait(timeout=3)
        if probe is not None and probe.poll() is None:
            os.killpg(probe.pid,signal.SIGINT)
            try:probe.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(probe.pid,signal.SIGKILL);probe.wait(timeout=3)
        result={'guard_exit':rc,'probe_exit':probe.returncode if probe else None,'probe_error':probe_error,
                'injection':injection}
        (out/'wrapper_summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
    if rc!=0 or probe_error or probe is None or probe.returncode!=0:raise SystemExit(1)

if __name__=='__main__':main()
