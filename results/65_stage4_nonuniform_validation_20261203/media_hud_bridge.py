"""Read-only tail of actual live nonuniform result telemetry into RViz HUD."""
from pathlib import Path
import argparse,json,time
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,ReliabilityPolicy
p=argparse.ArgumentParser();p.add_argument('--trace',type=Path,required=True);p.add_argument('--receipts',type=Path,required=True);a=p.parse_args()
rclpy.init();node=rclpy.create_node('nonuniform_cost_hud_observer');pub=node.create_publisher(String,'/sa_srm_mpc/cost_hud',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
offset=0;speed=0.
try:
 with a.receipts.open('x') as receipt:
  while rclpy.ok():
   if a.trace.exists():
    with a.trace.open() as f:
     f.seek(offset)
     while True:
      start=f.tell();line=f.readline()
      if not line or not line.endswith('\n'):offset=start;break
      e=json.loads(line)
      if e['event']=='state':speed=e['v']
      if e['event']=='result':
       d=dict(schema=1,valid=True,accepted=bool(e['accepted']),N=20,dt=.1,T=3.2,dt_schedule=[.1]*8+[.2]*12,
        stamp=e['ros'],speed=speed,solve_ms=e['elapsed']*1000,plan_id=e['plan_id'],raw=e['costs'])
       assert abs(sum(d['raw'][k] for k in ('goal','control','risk','slack'))-d['raw']['total'])<1e-5
       data=json.dumps(d,separators=(',',':'),allow_nan=False);pub.publish(String(data=data));receipt.write(data+'\n');receipt.flush()
   rclpy.spin_once(node,timeout_sec=.015)
except KeyboardInterrupt:pass
finally:node.destroy_node();rclpy.try_shutdown()
