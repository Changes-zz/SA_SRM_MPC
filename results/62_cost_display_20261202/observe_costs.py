"""Read-only receipt of the actual RViz cost marker topic during a smoke run."""
from pathlib import Path
import json
import signal
import sys
import time
import rclpy
from visualization_msgs.msg import Marker

out=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent/'marker_receipts.jsonl'
rclpy.init()
node=rclpy.create_node('cost_display_observer')
stop=False

def interrupt(*args):
 global stop
 stop=True
signal.signal(signal.SIGINT,interrupt)
signal.signal(signal.SIGTERM,interrupt)
with out.open('x') as log:
 def receive(msg):
  log.write(json.dumps(dict(stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
   frame=msg.header.frame_id,ns=msg.ns,id=msg.id,action=msg.action,text=msg.text,
   lifetime_s=msg.lifetime.sec+msg.lifetime.nanosec*1e-9,font_height=msg.scale.z,
   position=[msg.pose.position.x,msg.pose.position.y,msg.pose.position.z]))+'\n')
  log.flush()
 node.create_subscription(Marker,'/sa_srm_mpc/risk_marker',receive,20)
 end=time.monotonic()+180
 while not stop and rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node();rclpy.try_shutdown()
