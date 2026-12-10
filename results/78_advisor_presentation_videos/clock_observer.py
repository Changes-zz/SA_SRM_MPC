"""Read-only clock/wall/steady anchors for simulation-time video resampling."""
import json,sys,time
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); node=Node('advisor_video_clock_observer'); out=open(sys.argv[1],'x',buffering=1); last=-1.
def cb(msg):
 global last
 ros=msg.clock.sec+msg.clock.nanosec*1e-9
 if ros-last>=.019 or ros<last:
  out.write(json.dumps(dict(ros=ros,steady=time.monotonic(),wall=time.time()))+'\n');last=ros
node.create_subscription(Clock,'/clock',cb,qos_profile_sensor_data)
try:rclpy.spin(node)
except KeyboardInterrupt:pass
finally:out.close();node.destroy_node();rclpy.try_shutdown()
