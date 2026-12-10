#!/usr/bin/env python3
"""One isolated standard-drive/encoder-odom mixed smoke; preserves raw evidence."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def record(output, seconds):
    import rclpy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from moving_lidar_record import Recorder
    rclpy.init();node=Recorder(str(output),['r3_a','r3_static'])
    def odom(msg):
        p,q,v=msg.pose.pose.position,msg.pose.pose.orientation,msg.twist.twist.linear
        node.write({'type':'encoder_odom','stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            'frame':msg.header.frame_id,'child':msg.child_frame_id,'position':[p.x,p.y],
            'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
            'velocity_child':[v.x,v.y]})
    node.subs.append(node.create_subscription(Odometry,'/odom',odom,100))
    node.subs.append(node.create_subscription(Twist,'/cmd_vel',lambda m:node.write({
        'type':'cmd_vel','stamp':node.get_clock().now().nanoseconds*1e-9,'steady':time.monotonic(),
        'v':m.linear.x,'omega':m.angular.z}),100))
    node.subs.append(node.create_subscription(String,'/sa_srm_mpc/lease_events',
        lambda m:node.write({'type':'drive_event',**json.loads(m.data)}),
        QoSProfile(depth=2000,reliability=ReliabilityPolicy.BEST_EFFORT)))
    end=time.monotonic()+seconds
    try:
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        node.out.close();node.destroy_node();rclpy.try_shutdown()


def normalize_for_evaluation(output):
    """Convert a derived copy to world; original odom-frame observations remain intact."""
    import numpy as np
    import shutil
    folder=output/'evaluation_world';folder.mkdir()
    for filename in ('trial.json','map.txt','controller.jsonl'):
        shutil.copyfile(output/filename,folder/filename)
    # Spawn is (0,-1), yaw pi/2. This known fixture transform is not fed to control.
    rotation=np.array([[0.,-1.],[1.,0.]])
    transform=np.zeros((4,4));transform[:2,:2]=transform[2:,2:]=rotation
    with (folder/'recording.jsonl').open('w') as f:
        for line in (output/'recording.jsonl').read_text().splitlines():
            r=json.loads(line)
            if r['type']=='scene' and r.get('frame')=='odom':
                r['frame']='world'
                for o in r.get('obstacles',[])+r.get('static_track_estimates',[]):
                    o['frame']='world';m=transform@np.asarray(o['mean']);m[:2]+=[0.,-1.]
                    o['mean']=m.tolist();o['covariance']=(transform@np.asarray(o['covariance'])@transform.T).tolist()
                r['static_obstacles']=[[*((rotation@np.array(o[:2]))+[0.,-1.]),o[2]] for o in r.get('static_obstacles',[])]
            f.write(json.dumps(r)+'\n')
    from evaluate_wall_dynamic import evaluate
    summary=evaluate(folder)
    (folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--seconds',type=float,default=100.)
    p.add_argument('--effective-wheel-separation',type=float,default=.37559)
    p.add_argument('--record-only',action='store_true');p.add_argument('--noise',type=float,default=.01)
    args=p.parse_args()
    if args.record_only:return record(args.output,args.seconds)
    if not all(math.isfinite(x) and x>0 for x in (args.seconds,args.effective_wheel_separation)) or not math.isfinite(args.noise) or args.noise<0:
        p.error('invalid duration, wheel separation or noise')
    root=Path(__file__).resolve().parents[2];output=args.output.resolve()
    lock=open('/tmp/sa_wall_232_11472.lock','w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    output.mkdir(parents=True,exist_ok=False)
    import shutil
    shutil.copyfile(root/'sa_srm_mpc_gazebo/maps/scene1.txt',output/'map.txt')
    metadata={'scene':'scene1','scenario':'mixed','mode':'motion','spawn':[0.,-1.],'goal':[0.,4.],
        'yaw':math.pi/2,'seconds_limit_wall':args.seconds,'speed_limit_mps':.3,'robot_radius_m':.3,
        'solve_budget_s':.15,'scan_impairment':{'noise_std_m':args.noise,'delay_sim_s':0.,'seed':4701},
        'deployment':'real','localization':'encoder /odom; child twist; fixed_frame=odom',
        'effective_wheel_separation_m':args.effective_wheel_separation,
        'execution':'standard gazebo_ros_diff_drive + lease_to_cmd_vel',
        'truth_usage':'offline evaluation only'}
    (output/'trial.json').write_text(json.dumps(metadata,indent=2)+'\n')
    sources=[]
    for directory in ('sa_srm_mpc_ros/sa_srm_mpc_ros','sa_srm_mpc_ros/launch','sa_srm_mpc_gazebo/launch'):
        sources.extend((root/directory).glob('*.py'))
    (output/'source_sha256.json').write_text(json.dumps({str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},indent=2)+'\n')
    env=dict(os.environ,ROS_DOMAIN_ID='232',ROS_LOCALHOST_ONLY='1',GAZEBO_MASTER_URI='http://127.0.0.1:11472',
        ROS_LOG_DIR=str(output/'ros_logs'),GAZEBO_LOG_PATH=str(output/'gazebo_logs'),
        OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONPATH=f'{root/"sa_srm_mpc_ros"}:{root}:'+os.environ.get('PYTHONPATH',''))
    commands=[([sys.executable,__file__,'--record-only','--output',str(output/'recording.jsonl'),
                '--seconds',str(args.seconds+20)],'recorder.log'),
        (['ros2','launch','sa_srm_mpc_gazebo','realistic_wall.launch.py',f'stage1_root:={root}',
          f'trace_path:={output/"controller.jsonl"}',f'scan_noise_std:={args.noise}',
          f'effective_wheel_separation:={args.effective_wheel_separation}'],'launch.log')]
    children=[];logs=[];outcome='timed_out'
    try:
        for command,name in commands:
            log=(output/name).open('w');logs.append(log)
            children.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        end=time.monotonic()+args.seconds
        while time.monotonic()<end:
            if any(c.poll() is not None for c in children):outcome='process_exited';break
            trace=output/'controller.jsonl'
            if trace.exists() and '"event": "goal_reached"' in trace.read_text():outcome='goal_reached';break
            time.sleep(.25)
    finally:
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
            for c in children:
                try:os.killpg(c.pid,sig)
                except ProcessLookupError:pass
            end=time.monotonic()+(4. if sig==signal.SIGINT else 1.)
            while time.monotonic()<end and any(c.poll() is None for c in children):time.sleep(.1)
        for c in children:c.wait()
        for log in logs:log.close()
        (output/'outcome.json').write_text(json.dumps({'outcome':outcome,'returncodes':[c.returncode for c in children]},indent=2)+'\n')
    if (output/'controller.jsonl').exists():
        summary=normalize_for_evaluation(output)
        (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({'output':str(output),'outcome':outcome}),flush=True)
    if outcome!='goal_reached':raise SystemExit(1)


if __name__=='__main__':main()
