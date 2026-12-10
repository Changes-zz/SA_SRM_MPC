"""Emergency teardown of an explicitly isolated experiment process group."""
import os
import signal


def stop_process_group(leader_pid):
    if os.getpgid(leader_pid) != leader_pid or leader_pid == os.getpgrp():
        raise ValueError('experiment must be an independent process-group leader')
    os.killpg(leader_pid, signal.SIGTERM)


class LeaseAudit:
    """Independent, fail-closed correlation of a command with its trace lease."""
    def __init__(self, correlation_timeout=0.04):
        from collections import deque
        self.records = deque(maxlen=16)
        self.command = None
        self.deadline = None
        self.correlation_timeout = correlation_timeout

    def _match(self):
        if self.command is None:
            return
        v, omega, received = self.command
        matches = [r for r in self.records if r.get('event') == 'tick' and
                   r.get('plan_id') is not None and r.get('expires') is not None and
                   abs(r['v']-v) < 1e-8 and abs(r['omega']-omega) < 1e-8 and
                   0 <= received-r['published_steady'] < .08]
        if matches:
            self.deadline = max(matches, key=lambda r:r['published_steady'])['expires']

    def command_received(self, v, omega, steady):
        if v == 0. and omega == 0.:
            self.command = self.deadline = None
        else:
            self.command = (v, omega, steady)
            self.deadline = None
            self._match()

    def trace_received(self, record):
        if record.get('event') == 'tick':
            self.records.append(record)
            if self.deadline is None:
                self._match()

    def check(self, steady, ros):
        if self.command is None:
            return None
        if self.deadline is None:
            if steady-self.command[2] >= self.correlation_timeout:
                return 'nonzero command lacks matching plan lease'
        elif ros >= self.deadline:
            return 'nonzero command persisted past plan expiry'
        return None


class BoundaryAudit:
    """Fail-closed audit of a single ordered execution-boundary event stream.

    Unlike LeaseAudit this never correlates the arrival times of /clock and
    Twist. It detects missing observations and evaluates the Gazebo timestamp
    carried by the boundary event itself. A caller must stop the isolated
    experiment on any returned error and also enforce an observation timeout.
    """
    def __init__(self):
        self.last_seq = None
        self.last_steady = None

    def observe(self, event):
        import math
        seq = event.get('event_seq')
        steady, sim = event.get('steady'), event.get('sim')
        if (not isinstance(seq, int) or isinstance(seq, bool) or seq <= 0 or
                not isinstance(steady, (float, int)) or not math.isfinite(steady) or
                not isinstance(sim, (float, int)) or not math.isfinite(sim) or sim < 0):
            return 'invalid boundary event'
        if self.last_seq is not None and seq != self.last_seq + 1:
            return 'missing or reordered boundary event'
        if self.last_steady is not None and steady < self.last_steady:
            return 'boundary steady clock moved backward'
        self.last_seq, self.last_steady = seq, steady
        if event.get('zero_joint_targets_issued') and event.get('zero_joint_targets_accepted') is not True:
            return 'zero joint target rejected'
        if event.get('wheel_enabled'):
            expiry = event.get('expires')
            stamp = event.get('state_stamp')
            if (event.get('event') != 'wheel_apply' or not event.get('gate_active') or
                    not isinstance(expiry, (int, float)) or not math.isfinite(expiry) or
                    not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or
                    abs(expiry - stamp - .1) > 1e-8 or sim >= expiry):
                return 'invalid or expired wheel target'
        if event.get('event') == 'boundary_transition' and event.get('reason') == 'expired':
            if not event.get('zero_joint_targets_issued') or event.get('zero_joint_targets_accepted') is not True:
                return 'expiry lacks accepted zero target'
        return None

    def check_timeout(self, now, timeout=.2):
        import math
        if (not isinstance(now, (float, int)) or not math.isfinite(now) or
                not math.isfinite(timeout) or timeout <= 0 or self.last_steady is None or
                now < self.last_steady or now - self.last_steady >= timeout):
            return 'boundary observation timeout'
        return None
