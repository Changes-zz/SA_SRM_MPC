import os
import subprocess
import sys
import time
import pytest

from sa_srm_mpc_ros.experiment_process import stop_process_group


def test_stop_terminates_isolated_group_and_protects_own_group():
    with pytest.raises(ValueError):
        stop_process_group(os.getpgrp())
    program = "import subprocess,time; p=subprocess.Popen(['sleep','30']); print(p.pid,flush=True); time.sleep(30)"
    process = subprocess.Popen([sys.executable, '-c', program], stdout=subprocess.PIPE,
                               text=True, start_new_session=True)
    child = int(process.stdout.readline())
    try:
        stop_process_group(process.pid)
        process.wait(timeout=3)
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            try:
                with open(f'/proc/{child}/stat') as stream:
                    state = stream.read().split()[2]
                if state == 'Z':
                    break
            except FileNotFoundError:
                break
            time.sleep(.02)
        else:
            pytest.fail('child process survived group termination')
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
