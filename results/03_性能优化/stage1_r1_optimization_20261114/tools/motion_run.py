"""Bounded 0.2 m simulation with independent, fail-closed motion monitor."""
import csv,json,math,os,signal,socket,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sa_srm_mpc_ros.experiment_process import LeaseAudit

root=Path(__file__).resolve().parents[3]
out=root/'results/stage1_r1_optimization_20261114/d2_short';out.mkdir(exist_ok=True)
trace=out/'trace.jsonl'
if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='214':
    raise RuntimeError('requires dedicated local-only test domain 214')
with socket.socket() as sock:sock.bind(('127.0.0.1',14591))

class Guard(Node):
    def __init__(self):
        super().__init__('sa_motion_guard');self.start=time.monotonic();self.last_odom=None;self.last_cmd=None;self.last_clock=None
        self.ros=0.;self.issue=None;self.current=(0.,0.);self.samples=[];self.cmds=[];self.first_xy=None;self.max_d=0.;self.max_speed=0.
        self.observed_publishers=set();self.lease=LeaseAudit();self.current_speed=0.;self.current_distance=None;self.settle_started=None;self.success=False
        self.create_subscription(Twist,'/jackal/cmd_vel',self.on_cmd,10)
        self.create_subscription(Odometry,'/ground_truth/odom',self.on_odom,10)
        self.create_subscription(Clock,'/clock',self.on_clock,QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    def on_clock(self,m):
        self.last_clock=time.monotonic();self.ros=m.clock.sec+m.clock.nanosec*1e-9
    def on_cmd(self,m):
        now=time.monotonic();self.last_cmd=now;v=m.linear.x;w=m.angular.z;self.current=(v,w)
        self.cmds.append((now,self.ros,v,w));self.lease.command_received(v,w,now)
        if not all(math.isfinite(x) for x in (v,w)) or v<0 or v>.12 or abs(w)>.6:self.issue='command outside short-test safety envelope'
    def on_odom(self,m):
        now=time.monotonic();self.last_odom=now;p=m.pose.pose.position;q=m.pose.pose.orientation;tw=m.twist.twist.linear
        if self.first_xy is None:self.first_xy=(p.x,p.y)
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        v=math.cos(yaw)*tw.x+math.sin(yaw)*tw.y;speed=math.hypot(tw.x,tw.y)
        distance=math.hypot(p.x-.2,p.y);d=math.hypot(p.x-self.first_xy[0],p.y-self.first_xy[1])
        self.max_d=max(self.max_d,d);self.max_speed=max(self.max_speed,speed);self.current_speed=speed;self.current_distance=distance
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        self.samples.append((now,self.ros,stamp,p.x,p.y,yaw,v,speed,distance))
        if not all(math.isfinite(x) for x in (p.x,p.y,yaw,speed)) or speed>.18 or d>.25:self.issue='odometry outside short-test safety envelope'

def live_group(group):
    result=[]
    for entry in os.listdir('/proc'):
        if not entry.isdigit():continue
        try:
            pid=int(entry)
            if os.getpgid(pid)==group and Path(f'/proc/{pid}/stat').read_text().split()[2]!='Z':result.append(pid)
        except (FileNotFoundError,ProcessLookupError,PermissionError):pass
    return result

def save_csv(path,header,rows):
    with path.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)

rclpy.init();g=Guard()
end=time.monotonic()+1
while time.monotonic()<end:rclpy.spin_once(g,timeout_sec=.05)
if g.count_publishers('/jackal/cmd_vel') or g.count_publishers('/clock') or g.count_subscribers('/jackal/cmd_vel') > 1:
    raise RuntimeError('test domain already in use')
cmd=['ros2','launch','sa_srm_mpc_ros','r1_gazebo.launch.py',f'stage1_root:={root}',
     'gui:=false','enable_control:=true','shadow_mode:=false','goal_x:=0.2','goal_y:=0.0',f'trace_path:={trace}']
process=None;issues=[];remaining=[];trace_pos=0;last_trace_time=None;goal_latched=False;goal_latched_at=None
try:
    with (out/'launch.log').open('w') as log:
        process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        began=time.monotonic()
        while time.monotonic()-began<55:
            rclpy.spin_once(g,timeout_sec=.01);now=time.monotonic()
            pubs=g.get_publishers_info_by_topic('/jackal/cmd_vel')
            g.observed_publishers.update(p.node_namespace.rstrip('/')+'/'+p.node_name for p in pubs)
            if len(pubs)>1:g.issue='competing command publisher'
            if process.poll() is not None:g.issue='launch exited unexpectedly'
            if now-began>10 and (g.last_odom is None or g.last_clock is None or g.last_cmd is None):g.issue='missing ROS input or output'
            if g.last_odom is not None and now-g.last_odom>.3:g.issue='odometry lost'
            if g.last_clock is not None and now-g.last_clock>.3:g.issue='clock lost'
            if g.last_cmd is not None and now-g.last_cmd>.2:g.issue='command publisher lost'
            if trace.exists():
                with trace.open() as f:
                    f.seek(trace_pos)
                    while True:
                        pos=f.tell();line=f.readline()
                        if not line or not line.endswith('\n'):
                            trace_pos=pos;break
                        event=json.loads(line);g.lease.trace_received(event);last_trace_time=now
                        if event['event']=='goal_reached':
                            goal_latched=True;goal_latched_at=now
            lease_issue=g.lease.check(now,g.ros)
            if lease_issue:g.issue=lease_issue
            if goal_latched:
                if g.current==(0.,0.) and g.current_speed<=.02:
                    if g.settle_started is None:g.settle_started=now
                    if now-g.settle_started>=1.:g.success=True;break
                else:
                    g.settle_started=None
                    if g.current!=(0.,0.) and now-goal_latched_at>.03:g.issue='nonzero command after goal latch'
            if g.issue:issues.append(g.issue);break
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
            issues.append('process group SIGTERM cleanup failed')
            try:os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError:pass
            deadline=time.monotonic()+3
            while time.monotonic()<deadline and live_group(process.pid):time.sleep(.05)
            remaining=live_group(process.pid)
    save_csv(out/'odom.csv',['steady','ros_now','stamp','x','y','yaw','forward_twist','speed','goal_distance'],g.samples)
    save_csv(out/'cmd.csv',['steady','ros_now','v','omega'],g.cmds)
    report={'success':g.success,'issues':issues,'goal_latched':goal_latched,'last_goal_distance':g.current_distance,
            'max_displacement_m':g.max_d,'max_speed_m_s':g.max_speed,'odom_count':len(g.samples),'cmd_count':len(g.cmds),
            'nonzero_cmd_count':sum(abs(row[2])>1e-10 or abs(row[3])>1e-10 for row in g.cmds),
            'publishers':sorted(g.observed_publishers),'remaining_processes':remaining}
    (out/'guard.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    g.destroy_node();rclpy.shutdown()
