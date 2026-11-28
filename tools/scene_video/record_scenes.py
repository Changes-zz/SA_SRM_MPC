#!/usr/bin/env python3
"""Record the existing scene viewer, with the user-approved camera and both apps.

Run from a sourced ROS environment on the X11 desktop. No simulation or controller
parameters are changed. Only this recorder's child viewer processes are stopped. The video places
RViz over the Gazebo window, matching the requested floating-window layout.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ.update(ROS_DOMAIN_ID='230', ROS_LOCALHOST_ONLY='1',
                  GAZEBO_MASTER_URI='http://127.0.0.1:11473',
                  OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
import rclpy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
import x11_layout as ui

ROOT = Path(__file__).resolve().parents[2]

def camera():
    p, y = 1.52, 1.5708
    q = (-math.sin(p/2)*math.sin(y/2), math.sin(p/2)*math.cos(y/2),
         math.cos(p/2)*math.sin(y/2), math.cos(p/2)*math.cos(y/2))
    message = ('camera {name:"gzclient_camera" projection_type:"orthographic" '
               'pose {position {x:-0.6 y:1.5 z:20} '
               'orientation {x:%s y:%s z:%s w:%s}}}') % q
    subprocess.run(['gz', 'topic', '-p', '/gazebo/default/gui', '-m', message],
                   check=True, capture_output=True, timeout=10)

def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=12)
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait(timeout=5)

def record(scene, output):
    dest = output / scene
    dest.mkdir(parents=True, exist_ok=True)
    movie = dest / (scene+'_gazebo_rviz.mp4')
    if movie.exists():
        raise RuntimeError('Refusing to overwrite '+str(movie))
    viewer = encoder = None
    node = rclpy.create_node('scene_video_recorder')
    models, odoms = [], []
    def on_models(msg):
        models[:] = msg.name
    def on_odom(msg):
        p = msg.pose.pose.position
        odoms.append([msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9, p.x, p.y])
    node.create_subscription(ModelStates, '/gazebo/model_states', on_models, 10)
    node.create_subscription(Odometry, '/ground_truth/odom', on_odom, 10)
    print('START', scene, flush=True)
    try:
        with (dest/'viewer.log').open('w') as log:
            viewer = subprocess.Popen(['bash', 'tools/view_gazebo_scene.sh', scene],
                                      cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
        expected = {'r3_a'} | ({'r3_b'} if scene=='dual' else set()) | ({'r3_static'} if scene=='mixed' else set())
        end = time.monotonic()+60
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.1)
            if viewer.poll() is not None:
                raise RuntimeError('Viewer exited; see viewer.log')
            if expected.issubset(models) and 'fael_jackal' in models:
                break
        else:
            raise RuntimeError('Models did not spawn: '+str(models))
        end = time.monotonic()+30
        while time.monotonic()<end:
            g,r = ui.windows()
            if g and r:
                break
            time.sleep(.3)
        else:
            raise RuntimeError('GUI windows missing')
        ui.layout()
        time.sleep(2)
        # Close the observed Displays dock, keeping RViz's full render view.
        ui.click(1822,177)
        time.sleep(.5)
        camera()
        time.sleep(1)
        # Capture only application windows, excluding other desktop content.
        for label,w in [('gazebo',g),('rviz',r)]:
            subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-f','x11grab',
                '-window_id',hex(w),'-draw_mouse','0','-i',os.environ.get('DISPLAY',':1'),
                '-frames:v','1','-y',str(dest/(label+'_start.png'))],check=True)
        filters = (
            '[0:v]setsar=1[g];'
            '[1:v]scale=500:684,setsar=1[r];'
            '[g][r]overlay=15:90,'
            "drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:"
            f"text='{scene.upper()} | GAZEBO + RVIZ':x=560:y=100:fontsize=24:fontcolor=white:box=1:boxcolor=black@0.65[v]")
        enc_log = (dest/'ffmpeg.log').open('w')
        command=['ffmpeg','-hide_banner','-loglevel','warning','-y']
        for w in [g,r]:
            command += ['-thread_queue_size','256','-f','x11grab','-framerate','15',
                        '-window_id',hex(w),'-draw_mouse','0','-i',os.environ.get('DISPLAY',':1')]
        command += ['-filter_complex_threads','1','-filter_complex',filters,'-map','[v]',
                    '-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','20',
                    '-pix_fmt','yuv420p','-r','15','-movflags','+faststart',str(movie)]
        encoder=subprocess.Popen(command,stdout=enc_log,stderr=subprocess.STDOUT)
        time.sleep(2)
        if encoder.poll() is not None:
            raise RuntimeError('Encoder failed; see ffmpeg.log')
        starts = sorted((ROOT/'runtime_ros/log').glob('scene_view_'+scene+'_*'),key=lambda p:p.stat().st_mtime)
        log_dir=starts[-1]
        trace=log_dir/'controller.jsonl'
        # Keep physics running continuously; do not interrupt the drive lease clock.
        odoms.clear()
        begin=time.monotonic(); goal_time=None; goal_event=None; offset=0
        while time.monotonic()-begin<180:
            rclpy.spin_once(node,timeout_sec=.05)
            if encoder.poll() is not None or viewer.poll() is not None:
                raise RuntimeError('Recording process ended unexpectedly')
            if trace.exists():
                with trace.open() as f:
                    f.seek(offset)
                    for line in f:
                        try:event=json.loads(line)
                        except ValueError:continue
                        if event.get('event')=='goal_reached' and goal_time is None:
                            goal_time=time.monotonic();goal_event=event
                            print('GOAL',scene,event,flush=True)
                    offset=f.tell()
            if goal_time is not None and time.monotonic()-goal_time>6:
                break
        else:
            raise RuntimeError('Goal not reached in 180 seconds')
        stop(encoder);encoder=None;enc_log.close()
        meta={'scene':scene,'movie':str(movie),'viewer_log_dir':str(log_dir),
              'goal_reached':goal_event,'camera':{'projection':'orthographic','xyz':[-.6,1.5,20],
              'rpy':[0,1.52,1.5708]},'fps':15,'resolution':[1350,1450],
              'odom_samples':len(odoms),'first_odom':odoms[0] if odoms else None,
              'last_odom':odoms[-1] if odoms else None,'wall_seconds':time.monotonic()-begin}
        (dest/'recording.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
        print('DONE',scene,movie,flush=True)
    finally:
        stop(encoder)
        stop(viewer)
        node.destroy_node()
        time.sleep(2)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scenes',nargs='*',choices=['mixed','crossing','dual','occlusion'],default=['mixed','crossing','dual','occlusion'])
    p.add_argument('--output',type=Path,default=ROOT/'results/48_scene_videos_20261127')
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    rclpy.init()
    try:
        for scene in args.scenes:record(scene,args.output)
    finally:rclpy.shutdown()
if __name__=='__main__':main()
