import json, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

class Probe(Node):
    def __init__(self):
        super().__init__('r1_interface_probe')
        self.times = {k: [] for k in ('clock','odom','cmd','tf','tf_static')}
        self.samples = []
        self.edges = {}
        self.create_subscription(Clock, '/clock', lambda m:self.times['clock'].append(time.monotonic()), QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/ground_truth/odom', self.odom, 10)
        self.create_subscription(Twist, '/jackal/cmd_vel', lambda m:self.times['cmd'].append(time.monotonic()), 10)
        self.create_subscription(TFMessage, '/tf', lambda m:self.tf(m,'tf'), 10)
        static = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, '/tf_static', lambda m:self.tf(m,'tf_static'), static)
    def odom(self,m):
        self.times['odom'].append(time.monotonic())
        p=m.pose.pose.position; q=m.pose.pose.orientation; t=m.twist.twist.linear
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if len(self.samples) < 10:
            self.samples.append(dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,frame=m.header.frame_id,child=m.child_frame_id,x=p.x,y=p.y,yaw=yaw,twist_x=t.x,twist_y=t.y))
    def tf(self,m,key):
        self.times[key].append(time.monotonic())
        for x in m.transforms:self.edges[x.header.frame_id+' -> '+x.child_frame_id]=self.edges.get(x.header.frame_id+' -> '+x.child_frame_id,0)+1

rclpy.init(); n=Probe(); start=time.monotonic()
while time.monotonic()-start < 10:rclpy.spin_once(n, timeout_sec=.1)
def qos(info):
    q=info.qos_profile
    return dict(node=info.node_namespace+info.node_name, reliability=str(q.reliability),durability=str(q.durability),depth=q.depth)
report={'topics':dict(n.get_topic_names_and_types()),'publishers':{t:[qos(i) for i in n.get_publishers_info_by_topic(t)] for t in ['/clock','/ground_truth/odom','/jackal/cmd_vel','/tf','/tf_static']},'subscribers':{t:[qos(i) for i in n.get_subscriptions_info_by_topic(t)] for t in ['/jackal/cmd_vel']},'rates_wall_hz':{k:(len(v)-1)/(v[-1]-v[0]) if len(v)>1 else 0 for k,v in n.times.items()},'counts':{k:len(v) for k,v in n.times.items()},'tf_edges':n.edges,'odometry_samples':n.samples}
print(json.dumps(report,indent=2)); n.destroy_node();rclpy.shutdown()
