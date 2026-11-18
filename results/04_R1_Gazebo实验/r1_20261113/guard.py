"""Stop the entire isolated simulation on envelope or control ownership violation."""
import json, math, os, signal, sys, time
import rclpy
from rclpy.node import Node
from sa_srm_mpc_ros.experiment_process import stop_process_group
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class Guard(Node):
    def __init__(self):
        super().__init__('r1_experiment_guard')
        self.start = time.monotonic(); self.last_odom=None; self.last_cmd=None
        self.odom_count=0; self.cmd_count=0; self.maximum_speed=0; self.maximum_displacement=0
        self.issue=None; self.initial=None
        self.create_subscription(Odometry, '/ground_truth/odom', self.odom, 10)
        self.create_subscription(Twist, '/jackal/cmd_vel', self.cmd, 10)
    def odom(self, m):
        self.last_odom=time.monotonic(); self.odom_count+=1
        p=m.pose.pose.position; v=m.twist.twist.linear
        if self.initial is None:self.initial=(p.x,p.y)
        displacement=math.hypot(p.x-self.initial[0], p.y-self.initial[1])
        speed=math.hypot(v.x,v.y)
        self.maximum_displacement=max(self.maximum_displacement,displacement); self.maximum_speed=max(self.maximum_speed,speed)
        if not all(math.isfinite(x) for x in (p.x,p.y,speed)) or displacement>.35 or speed>.4:self.issue='odometry safety envelope exceeded'
    def cmd(self,m):
        self.last_cmd=time.monotonic();self.cmd_count+=1
        if not math.isfinite(m.linear.x) or abs(m.linear.x)>.35 or not math.isfinite(m.angular.z):self.issue='command safety envelope exceeded'

rclpy.init(); node=Guard(); deadline=node.start+20
while time.monotonic()<deadline and node.issue is None:
    rclpy.spin_once(node,timeout_sec=.05)
    t=time.monotonic()
    if t-node.start>8 and node.last_odom is None:node.issue='missing odometry'
    if node.last_odom is not None and t-node.last_odom>.5:node.issue='odometry stopped'
    if t-node.start>10 and node.last_cmd is None:node.issue='missing controller command'
    if node.last_cmd is not None and t-node.last_cmd>.5:node.issue='controller command stopped'
    if node.count_publishers('/jackal/cmd_vel')>1:node.issue='competing command publisher'
report={'issue':node.issue,'odom_count':node.odom_count,'cmd_count':node.cmd_count,'max_speed':node.maximum_speed,'max_displacement':node.maximum_displacement,'duration':time.monotonic()-node.start}
print(json.dumps(report,indent=2),flush=True)
if node.issue:
    target = int(sys.argv[1])
    stop_process_group(target)
node.destroy_node();rclpy.shutdown()
