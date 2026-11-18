"""Read-only, independent ROS and /proc timing probe for isolated dry runs.

This is diagnostic only: it publishes no commands and never substitutes for
the experiment's existing execution-boundary safety audit.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

PROC=Path('/proc')


def text(path):
    try:
        return path.read_text().strip()
    except (OSError,UnicodeError):
        return None


def tasks(guard_pid):
    nodes={}
    for p in PROC.iterdir():
        if not p.name.isdigit(): continue
        try:
            raw=(p/'stat').read_text();end=raw.rfind(')');parts=raw[end+2:].split()
            nodes[int(p.name)]={'ppid':int(parts[1]),'state':parts[0],
                'utime_ticks':int(parts[11]),'stime_ticks':int(parts[12]),
                'processor':int(parts[36]),'comm':raw[raw.find('(')+1:end]}
        except (OSError,ValueError,IndexError):
            continue
    selected={guard_pid}
    while True:
        children={pid for pid,x in nodes.items() if x['ppid'] in selected}
        extra=children-selected
        if not extra:break
        selected.update(extra)
    data=[]
    for pid in sorted(selected):
        if pid not in nodes:continue
        p=PROC/str(pid); entry={'pid':pid,**nodes[pid]}
        cmd=text(p/'cmdline') or ''
        entry['role']=('guard' if pid==guard_pid else 'gazebo' if 'gzserver' in cmd or entry['comm']=='gzserver'
                       else 'controller' if 'safe_mpc_controller' in cmd else 'child')
        entry['wchan']=text(p/'wchan')
        entry['schedstat']=text(p/'schedstat')
        entry['cgroup']=text(p/'cgroup')
        groups=(entry['cgroup'] or '').splitlines()
        unified=next((line[3:] for line in groups if line.startswith('0::/')),None)
        if unified is not None:
            group=Path('/sys/fs/cgroup')/unified.lstrip('/')
            entry['cpu_max']=text(group/'cpu.max')
            entry['cpu_stat']=text(group/'cpu.stat')
            entry['cpu_pressure']=text(group/'cpu.pressure')
        status=text(p/'status') or ''
        entry['context_switches']=[line for line in status.splitlines() if 'ctxt_switches' in line]
        data.append(entry)
    return data


class Probe(Node):
    def __init__(self):
        super().__init__('r1_diagnostic_probe')
        self.clock=self.event=self.odom=None
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock,'/clock',self.on_clock,qos)
        self.create_subscription(String,'/sa_srm_mpc/lease_events',self.on_event,qos)
        self.create_subscription(Odometry,'/ground_truth/odom',self.on_odom,10)

    def on_clock(self,m):
        self.clock={'received':time.monotonic(),'sim':m.clock.sec+m.clock.nanosec*1e-9}

    def on_event(self,m):
        try:
            e=json.loads(m.data)
            self.event={'received':time.monotonic(),'source':e.get('steady'),'sim':e.get('sim'),
                        'seq':e.get('event_seq'),'event':e.get('event'),'reason':e.get('reason')}
        except (ValueError,TypeError):
            self.event={'received':time.monotonic(),'invalid':True}

    def on_odom(self,m):
        self.odom={'received':time.monotonic(),'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--guard-pid',type=int,required=True)
    parser.add_argument('--out',required=True);parser.add_argument('--seconds',type=float,default=160.)
    a=parser.parse_args(); stop=False
    def halt(*_):
        nonlocal stop
        stop=True
    rclpy.init();signal.signal(signal.SIGINT,halt);signal.signal(signal.SIGTERM,halt)
    node=Probe();records=[];start=time.monotonic();last_heartbeat=0.;last_system=0.
    own_cgroup=text(PROC/'self/cgroup')
    try:
        while not stop and time.monotonic()-start<a.seconds:
            rclpy.spin_once(node,timeout_sec=.005)
            now=time.monotonic()
            if now-last_heartbeat>=.05:
                row={'mono':now,'wall':time.time(),'boot':time.clock_gettime(time.CLOCK_BOOTTIME),
                     'cpu_process':time.process_time(),'cpu_thread':time.thread_time(),
                     'clock':node.clock,'event':node.event,'odom':node.odom,
                     'probe_cgroup':own_cgroup}
                if now-last_system>=.25:
                    row['tasks']=tasks(a.guard_pid)
                    row['pressure']={k:text(PROC/'pressure'/k) for k in ('cpu','io','memory')}
                    row['loadavg']=text(PROC/'loadavg')
                    row['cpustat']=text(PROC/'stat').splitlines()[0]
                    last_system=now
                records.append(row);last_heartbeat=now
    finally:
        out=Path(a.out);out.parent.mkdir(parents=True,exist_ok=True)
        with out.open('w') as stream:
            for r in records:stream.write(json.dumps(r)+'\n')
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
