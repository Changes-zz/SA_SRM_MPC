"""Isolated no-MPC / wheel-disabled layered source diagnosis."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--seconds',type=float,default=100.);p.add_argument('--calibration',choices=('pause','subscriber_stop'))
    a=p.parse_args(); out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=False)
    base=Path('/home/changes/科研/algorithms_ws/src/dynamic_obstacles_sim/gazebo/dynamic_obstacles_empty.world')
    world=base.read_text().replace('<world name="default">','<world name="default">\n    <plugin name="r1_world_probe" filename="libworld_probe.so"/>',1)
    (out/'instrumented.world').write_text(world)
    env=os.environ.copy();env['R1_WORLD_TRACE']=str(out/'world.jsonl');env['R1_RCL_TRACE']=str(out/'rcl_publish.jsonl')
    # The wrapper injects only gzserver. Python/rclpy processes must not inherit the shim.
    env['PATH']='/tmp/r1_source_diagnostics/bin:'+env.get('PATH','')
    env['GAZEBO_PLUGIN_PATH']='/tmp/r1_source_diagnostics:'+env.get('GAZEBO_PLUGIN_PATH','')
    launch=probe=native=None;files=[];rc=None; error=None
    try:
        for name in ('launch.log','ros_errors.log','native.jsonl','native_errors.log'):
            files.append((out/name).open('w'))
        launch=subprocess.Popen(['ros2','launch',str(ROOT/'sa_srm_mpc_gazebo/launch/lease_dry_run.launch.py'),
                'enable_shadow_controller:=false','world:='+str(out/'instrumented.world')],
                stdout=files[0],stderr=subprocess.STDOUT,env=env,start_new_session=True)
        env_probe=os.environ.copy()
        probe=subprocess.Popen([sys.executable,str(HERE/'ros_subscriber.py'),'--output',str(out/'ros_received.jsonl'),
                                '--seconds',str(a.seconds)],stdout=files[1],stderr=subprocess.STDOUT,env=env_probe,start_new_session=True)
        time.sleep(3)
        native=subprocess.Popen(['/tmp/r1_source_diagnostics/native_stats'],stdout=files[2],stderr=files[3],env=env_probe,start_new_session=True)
        end=time.monotonic()+a.seconds-3
        inject_at=time.monotonic()+10; injected=False; injection=None
        while time.monotonic()<end:
            if a.calibration and not injected and time.monotonic()>=inject_at:
                injected=True
                if a.calibration=='pause':
                    injector=subprocess.run([sys.executable,str(HERE/'pause_once.py'),str(out/'injection.json')],
                                            stdout=subprocess.DEVNULL,stderr=files[1],timeout=15,env=env_probe)
                    if injector.returncode: error='pause calibration failed'; break
                else:
                    start=time.monotonic();os.kill(probe.pid,signal.SIGSTOP)
                    try:time.sleep(.8)
                    finally:os.kill(probe.pid,signal.SIGCONT)
                    (out/'injection.json').write_text(json.dumps({'stop':start,'continue':time.monotonic()}))
            if launch.poll() is not None or probe.poll() is not None or native.poll() is not None:
                error='a diagnostic or launch process exited early'; break
            time.sleep(.1)
    finally:
        if native and native.poll() is None: native.send_signal(signal.SIGINT)
        if probe and probe.poll() is None: probe.send_signal(signal.SIGINT)
        if launch and launch.poll() is None: launch.send_signal(signal.SIGINT)
        for proc in (native,probe,launch):
            if proc:
                try:proc.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3)
        for f in files:f.close()
        summary={'error':error,'launch_exit':launch.returncode if launch else None,
                 'probe_exit':probe.returncode if probe else None,'native_exit':native.returncode if native else None}
        (out/'run.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary),flush=True)
    if error or launch is None or launch.returncode not in (0,-2) or native is None or native.returncode != 0:
        raise SystemExit(1)
if __name__=='__main__':main()
