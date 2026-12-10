#!/usr/bin/env python3
"""ROS wall-clock lease test on an audit Twist topic, never a base topic."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool,Float64MultiArray
    from sa_srm_mpc_ros.lease_protocol import ShadowLeaseEncoder
    args.output.mkdir(parents=True,exist_ok=False)
    env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='228',
             ROS_LOG_DIR=str(args.output.resolve()/'ros_logs'))
    os.environ.update({k:env[k] for k in ('ROS_LOCALHOST_ONLY','ROS_DOMAIN_ID','ROS_LOG_DIR')})
    log=(args.output/'adapter.log').open('w')
    process=subprocess.Popen(['ros2','run','sa_srm_mpc_ros','lease_to_cmd_vel','--ros-args',
        '-p','deployment:=real','-p','drive_enabled:=true','-p','operator_confirmed:=true',
        '-p','estop_available:=true','-p','speed_limit:=0.3',
        '-p','cmd_topic:=/sa_srm_mpc/link_probe/cmd_vel',
        '-p','lease_topic:=/sa_srm_mpc/link_probe/lease',
        '-p','estop_topic:=/sa_srm_mpc/link_probe/estop',
        '-p','drive_event_topic:=/sa_srm_mpc/link_probe/events'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=Node('lease_wall_clock_probe');received=[]
    node.create_subscription(Twist,'/sa_srm_mpc/link_probe/cmd_vel',lambda m:received.append((time.monotonic(),m.linear.x,m.angular.z)),100)
    lease=node.create_publisher(Float64MultiArray,'/sa_srm_mpc/link_probe/lease',1)
    estop=node.create_publisher(Bool,'/sa_srm_mpc/link_probe/estop',1)
    encoder=ShadowLeaseEncoder(session=470047)
    def ros():return node.get_clock().now().nanoseconds*1e-9
    def send(data):lease.publish(Float64MultiArray(data=data))
    def spin(duration,zero=False):
        end=time.monotonic()+duration
        while time.monotonic()<end:
            estop.publish(Bool(data=False))
            if zero:send(encoder.zero(0,ros()))
            rclpy.spin_once(node,timeout_sec=.01)
    summary={}
    try:
        spin(2.,zero=True)
        if process.poll() is not None:raise RuntimeError('adapter exited')
        now=ros();start=time.monotonic()
        request=SimpleNamespace(epoch=0,plan_id=1,state=SimpleNamespace(stamp=now-.01))
        packet=encoder.command(0,now,request,.2,.1,now+.3)
        send(packet);spin(.25)
        movement=[r for r in received if r[0]>=start and r[1]!=0.]
        if not movement:raise RuntimeError('wall-clock lease was never forwarded')
        stopped=next((r for r in received if r[0]>movement[-1][0] and r[1]==0.),None)
        if stopped is None:raise RuntimeError('expired lease did not produce zero')
        stop_delay=stopped[0]-start
        send(packet);spin(.05)
        replay_movement=any(r[1]!=0. for r in received if r[0]>=start+.25)
        summary={'passed':stop_delay<=.12 and not replay_movement,
            'nonzero_forwarded':bool(movement),'zero_after_publish_s':stop_delay,
            'expired_packet_replay_moved':replay_movement,
            'clock':'system ROS wall clock','output_topic':'/sa_srm_mpc/link_probe/cmd_vel',
            'physical_drive_connected':False}
    finally:
        send(encoder.zero(0,ros()));spin(.03)
        node.destroy_node();rclpy.try_shutdown()
        try:os.killpg(process.pid,signal.SIGINT)
        except ProcessLookupError:pass
        try:process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close()
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    if not summary.get('passed'):raise SystemExit(1)


if __name__=='__main__':main()
