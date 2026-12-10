"""Independent ROS subscriber records receive timestamps and graph counts."""
import argparse
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import String

class Probe(Node):
    def __init__(self, path):
        super().__init__('r1_source_diagnostic')
        self.out=open(path,'w',buffering=1)
        self.counts={'clock':0,'odom':0,'boundary':0}
        qos=QoSProfile(depth=1000,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock,'/clock',self.clock,qos)
        self.create_subscription(Odometry,'/ground_truth/odom',self.odom,10)
        self.create_subscription(String,'/sa_srm_mpc/lease_events',self.boundary,qos)
    def emit(self, topic, **kw):
        self.counts[topic]+=1
        self.out.write(json.dumps(dict(topic=topic,received=time.monotonic(),**kw))+'\n')
    def clock(self,m): self.emit('clock',sim=m.clock.sec+m.clock.nanosec*1e-9)
    def odom(self,m): self.emit('odom',sim=m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
    def boundary(self,m):
        e=json.loads(m.data); self.emit('boundary',sim=e.get('sim'),source=e.get('steady'),seq=e.get('event_seq'),enabled=e.get('wheel_enabled'),dry=e.get('dry_run'))

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=120);a=p.parse_args()
    rclpy.init();n=Probe(a.output);end=time.monotonic()+a.seconds;last=0
    try:
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.01)
            now=time.monotonic()
            if now-last>=1:
                n.out.write(json.dumps({'topic':'graph','received':now,'counts':n.counts.copy(),
                    'publishers':{t:n.count_publishers(t) for t in ('/clock','/ground_truth/odom','/sa_srm_mpc/lease_events')}})+'\n');last=now
    except KeyboardInterrupt:
        pass
    finally:
        n.out.close();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
