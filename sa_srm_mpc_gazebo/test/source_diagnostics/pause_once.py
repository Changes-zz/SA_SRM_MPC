"""Pause physics briefly for diagnostic calibration; no robot controls."""
import json
import sys
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty

rclpy.init();node=Node('r1_pause_calibration');times={}
try:
    pause=node.create_client(Empty,'/pause_physics'); resume=node.create_client(Empty,'/unpause_physics')
    if not pause.wait_for_service(timeout_sec=5) or not resume.wait_for_service(timeout_sec=5): raise RuntimeError('physics services unavailable')
    times['pause_request']=time.monotonic();future=pause.call_async(Empty.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=5)
    if not future.done() or future.exception(): raise RuntimeError('pause failed')
    times['pause_response']=time.monotonic();time.sleep(.8)
    times['resume_request']=time.monotonic();future=resume.call_async(Empty.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=5)
    if not future.done() or future.exception(): raise RuntimeError('resume failed')
    times['resume_response']=time.monotonic()
finally:
    with open(sys.argv[1],'w') as out:json.dump(times,out,indent=2)
    node.destroy_node();rclpy.try_shutdown()
