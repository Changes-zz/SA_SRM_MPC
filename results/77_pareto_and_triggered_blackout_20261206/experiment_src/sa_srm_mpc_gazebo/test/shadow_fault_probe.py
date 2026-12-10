"""Inject real worker hang and controller death while wheel output is locked."""
import json
import os
from pathlib import Path
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sa_srm_mpc_ros.experiment_process import BoundaryAudit


def processes():
    for item in Path('/proc').iterdir():
        if not item.name.isdigit():
            continue
        try:
            args = (item / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            yield int(item.name), args
        except (OSError, ProcessLookupError):
            continue


def children_of(pid):
    result = set()
    for task in Path(f'/proc/{pid}/task').glob('*/children'):
        try:
            result.update(int(x) for x in task.read_text().split())
        except OSError:
            continue
    return result


class Observer(Node):
    def __init__(self, output):
        super().__init__('shadow_fault_observer')
        self.out = open(output, 'w', buffering=1)
        self.last_seq = None
        self.audit = BoundaryAudit()
        self.zeros = 0
        self.twists = 0
        self.create_subscription(Twist, '/jackal/cmd_vel', self.twist, 10)
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.event,
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def twist(self, msg):
        assert msg.linear.x == 0. and msg.angular.z == 0.
        self.twists += 1

    def event(self, msg):
        e = json.loads(msg.data)
        assert self.audit.observe(e) is None, 'boundary audit failed'
        if self.last_seq is not None:
            assert e['event_seq'] == self.last_seq + 1, 'missing boundary observation'
        self.last_seq = e['event_seq']
        assert e['dry_run'] and not e['wheel_enabled']
        if e['zero_joint_targets_issued']:
            assert e['zero_joint_targets_accepted']
            self.zeros += 1
        self.out.write(json.dumps(e) + '\n')

    def wait(self, predicate, seconds=10):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.01)
            if predicate():
                return
        raise AssertionError('timed out during injected fault')


def main():
    trace_path = Path(sys.argv[1])
    rclpy.init()
    node = Observer(sys.argv[2])
    worker = None
    controller = None
    try:
        def controller_pid():
            found = [pid for pid, cmd in processes() if '/sa_srm_mpc_ros/safe_mpc_controller' in cmd
                     and 'python' in cmd and pid != os.getpid()]
            return found[0] if len(found) == 1 else None

        node.wait(lambda: controller_pid() is not None and node.twists > 10 and node.zeros > 10)
        controller = controller_pid()
        def worker_pid():
            kids = children_of(controller)
            found = [pid for pid, cmd in processes() if pid in kids and 'multiprocessing.spawn' in cmd]
            return found[0] if len(found) == 1 else None

        node.wait(lambda: worker_pid() is not None)
        worker = worker_pid()
        before = node.zeros
        os.kill(worker, signal.SIGSTOP)
        node.out.write(json.dumps({'event': 'worker_sigstop', 'pid': worker, 'steady': time.monotonic()}) + '\n')
        node.wait(lambda: trace_path.exists() and 'worker timeout' in trace_path.read_text(), seconds=8)
        assert node.zeros > before + 20
        # Confirm the controller process itself, not a general ROS process, is killed.
        before = node.zeros
        os.kill(controller, signal.SIGKILL)
        node.out.write(json.dumps({'event': 'controller_sigkill', 'pid': controller, 'steady': time.monotonic()}) + '\n')
        node.wait(lambda: node.zeros > before + 30, seconds=4)
        node.out.write(json.dumps({'result': 'PASS', 'worker_timeout': True,
                                   'zero_targets_after_controller_crash': node.zeros - before,
                                   'shadow_twists': node.twists}) + '\n')
        print('PASS: real worker SIGSTOP timed out; real controller SIGKILL; dry-run boundary stayed zero')
    finally:
        if worker is not None and controller is not None and worker in children_of(controller):
            try:
                os.kill(worker, signal.SIGCONT)
            except ProcessLookupError:
                pass
        node.out.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
