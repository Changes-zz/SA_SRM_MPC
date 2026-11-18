"""Emergency teardown of an explicitly isolated experiment process group."""
import os
import signal


def stop_process_group(leader_pid):
    if os.getpgid(leader_pid) != leader_pid or leader_pid == os.getpgrp():
        raise ValueError('experiment must be an independent process-group leader')
    os.killpg(leader_pid, signal.SIGTERM)
