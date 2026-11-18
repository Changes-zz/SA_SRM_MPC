"""Isolated no-motion ROS/Gazebo shadow timing run with bounded group teardown."""
import json, math, os, signal, socket, subprocess, sys, time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

root=Path(__file__).resolve().parents[3]
out=root/'results/stage1_r1_optimization_20261114/shadow';out.mkdir(exist_ok=True)
if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '214':
    raise RuntimeError('requires isolated domain 214 and ROS_LOCALHOST_ONLY=1')
with socket.socket() as sock:sock.bind(('127.0.0.1',14591))

class Guard(Node):
    def __init__(self):
        super().__init__('sa_shadow_guard');self.start=time.monotonic();self.odom=None;self.cmd=None;self.clock=None
        self.cmd_count=0;self.odom_count=0;self.clock_count=0;self.issue=None;self.first_xy=None;self.max_d=0.;self.max_speed=0.;self.observed_publishers=set()
        self.create_subscription(Twist,'/jackal/cmd_vel',self.on_cmd,10)
        self.create_subscription(Odometry,'/ground_truth/odom',self.on_odom,10)
        self.create_subscription(Clock,'/clock',self.on_clock,QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    def on_clock(self,m):self.clock=time.monotonic();self.clock_count+=1
    def on_cmd(self,m):
        self.cmd=time.monotonic();self.cmd_count+=1
        if not all(math.isfinite(x) for x in (m.linear.x,m.angular.z)) or abs(m.linear.x)>1e-10 or abs(m.angular.z)>1e-10:self.issue='nonzero or invalid shadow command'
    def on_odom(self,m):
        self.odom=time.monotonic();self.odom_count+=1;p=m.pose.pose.position;v=m.twist.twist.linear
        if self.first_xy is None:self.first_xy=(p.x,p.y)
        d=math.hypot(p.x-self.first_xy[0],p.y-self.first_xy[1]);speed=math.hypot(v.x,v.y)
        self.max_d=max(self.max_d,d);self.max_speed=max(self.max_speed,speed)
        if not all(math.isfinite(x) for x in (p.x,p.y,speed)) or d>.2 or speed>.35:self.issue='shadow safety envelope exceeded'

def live_group(group):
    pids=[]
    for entry in os.listdir('/proc'):
        if not entry.isdigit():continue
        try:
            pid=int(entry)
            if os.getpgid(pid)==group and Path(f'/proc/{pid}/stat').read_text().split()[2]!='Z':pids.append(pid)
        except (FileNotFoundError,ProcessLookupError,PermissionError):pass
    return pids

rclpy.init();guard=Guard()
# Discover any existing participant before starting the isolated launch.
end=time.monotonic()+1
while time.monotonic()<end:rclpy.spin_once(guard,timeout_sec=.05)
if guard.count_publishers('/jackal/cmd_vel') or guard.count_publishers('/clock') or guard.count_subscribers('/jackal/cmd_vel') > 1:
    raise RuntimeError('existing command or clock publisher in test domain')
cmd=['ros2','launch','sa_srm_mpc_ros','r1_gazebo.launch.py',f'stage1_root:={root}',
     'gui:=false','enable_control:=true','shadow_mode:=true','goal_x:=0.2','goal_y:=0.0',f'trace_path:={out}/trace.jsonl']
process=None;issues=[];remaining=[]
try:
    with (out/'launch.log').open('w') as log:
        process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        started=time.monotonic()
        while time.monotonic()-started<22:
            rclpy.spin_once(guard,timeout_sec=.05);now=time.monotonic()
            pubs=guard.get_publishers_info_by_topic('/jackal/cmd_vel')
            guard.observed_publishers.update(p.node_namespace.rstrip('/')+'/'+p.node_name for p in pubs)
            if len(pubs)>1:guard.issue='competing command publisher'
            if process.poll() is not None:guard.issue='launch exited unexpectedly'
            if now-started>10 and (guard.odom is None or guard.clock is None or guard.cmd is None):guard.issue='missing ROS data or control publisher'
            if guard.odom is not None and now-guard.odom>.5:guard.issue='odometry lost'
            if guard.cmd is not None and now-guard.cmd>.5:guard.issue='command publisher stopped'
            if guard.issue:issues.append(guard.issue);break
finally:
    if process is not None:
        try:os.killpg(process.pid,signal.SIGTERM)
        except ProcessLookupError:pass
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:pass
        deadline=time.monotonic()+3
        while time.monotonic()<deadline and live_group(process.pid):time.sleep(.05)
        remaining=live_group(process.pid)
        if remaining:
            issues.append('process group failed SIGTERM cleanup')
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            deadline=time.monotonic()+3
            while time.monotonic()<deadline and live_group(process.pid):time.sleep(.05)
            remaining=live_group(process.pid)
    report={'issues':issues,'odom_count':guard.odom_count,'cmd_count':guard.cmd_count,'clock_count':guard.clock_count,
            'publishers':sorted(guard.observed_publishers),'max_displacement_m':guard.max_d,'max_speed_m_s':guard.max_speed,
            'remaining_processes':remaining}
    (out/'guard.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    guard.destroy_node();rclpy.shutdown()
