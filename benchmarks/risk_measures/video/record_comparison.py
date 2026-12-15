#!/usr/bin/env python3
"""Record sequential native RViz trials; resume only verified completed runs."""
import argparse
import ctypes
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import yaml
from common import ROOT, METHODS, CONDITIONS, DEFAULT_OUTPUT, seeds_arg, lines
sys.path.insert(0, str(ROOT/'tools/scene_video'))
from view_session import allocate

def environment():
    raw=subprocess.check_output(['bash','-c','source "$1" && source "$2" && source "$3" && env -0','bash','/opt/ros/humble/setup.bash','/home/changes/Research/perception_ws/install/setup.bash',str(ROOT/'runtime_ros/install/setup.bash')])
    env=dict(x.split('=',1) for x in raw.decode().split('\0') if '=' in x)
    for name in ('DISPLAY','XAUTHORITY'):
        if name in os.environ: env[name]=os.environ[name]
        else: env.pop(name,None)
    env.update(PYTHONPATH=str(ROOT/'sa_srm_mpc_ros/tools')+os.pathsep+env.get('PYTHONPATH',''), PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', ROS_LOCALHOST_ONLY='1', GAZEBO_MODEL_DATABASE_URI='')
    return env

def request_seen(path):
    try: return any(e.get('event')=='request' for e in lines(path))
    except (OSError, ValueError, AttributeError): return False

def valid(dest):
    try:
        if (dest/'native_rviz.mp4').stat().st_size <= 10000: return False
        frames=lines(dest/'capture_frames.jsonl'); events=lines(dest/'trial/controller.jsonl')
        return bool(frames and events and any(e.get('event')=='request' for e in events) and all(isinstance(json.loads((dest/'trial'/p).read_text(), parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x))),dict) for p in ('summary.json','posthoc_metrics.json')))
    except (OSError, ValueError, AttributeError): return False

def stop(proc):
    if proc is None: return
    for sig, timeout in ((signal.SIGINT,60),(signal.SIGTERM,5),(signal.SIGKILL,3)):
        if proc.poll() is not None: return
        try: os.killpg(proc.pid,sig)
        except ProcessLookupError: return
        try: proc.wait(timeout=timeout); return
        except subprocess.TimeoutExpired: pass

def find_window(pid, env):
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True,env=env)
    for line in tree.splitlines():
        if 'RViz' not in line: continue
        match=re.search(r'0x[0-9a-fA-F]+',line)
        if not match: continue
        wid=match.group(); prop=subprocess.run(['xprop','-id',wid,'_NET_WM_PID'],capture_output=True,text=True,env=env).stdout
        if re.search(r'=\s*'+str(pid)+r'\b',prop): return wid

def wait_window(proc, env, width, height):
    wid=None
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        if proc.poll() is not None: raise RuntimeError('RViz exited before window appeared')
        wid=find_window(proc.pid,env)
        if wid: break
        time.sleep(.2)
    if not wid: raise RuntimeError('RViz window missing')
    x=ctypes.CDLL('libX11.so.6'); x.XOpenDisplay.restype=ctypes.c_void_p
    x.XRaiseWindow.argtypes=[ctypes.c_void_p,ctypes.c_ulong]; x.XFlush.argtypes=[ctypes.c_void_p]; x.XCloseDisplay.argtypes=[ctypes.c_void_p]
    d=x.XOpenDisplay(env.get('DISPLAY','').encode() or None)
    if not d: raise RuntimeError('Cannot open X display')
    try: x.XRaiseWindow(d,int(wid,16)); x.XFlush(d)
    finally: x.XCloseDisplay(d)
    deadline=time.monotonic()+10
    while time.monotonic()<deadline:
        if proc.poll() is not None: raise RuntimeError('RViz exited during resize')
        info=subprocess.check_output(['xwininfo','-id',wid],text=True,env=env)
        w=re.search(r'Width:\s*(\d+)',info); h=re.search(r'Height:\s*(\d+)',info)
        if w and h and int(w.group(1))>=width-100 and int(h.group(1))>=height-100: return wid
        time.sleep(.2)
    raise RuntimeError('RViz window did not reach requested size')

def append_ledger(path, record):
    with path.open('a') as f:
        f.write(json.dumps(record,allow_nan=False)+'\n'); f.flush(); os.fsync(f.fileno())

def attempt(a, dest, scene, seed, method, base_env):
    dest.mkdir(parents=True)
    record=dict(scenario=scene,seed=seed,method=method,condition=a.condition,settings={k:getattr(a,k) for k in ('seconds','post_goal_seconds','speed_limit','fps','window_width','window_height')},controller_request_seen=False,completed=False)
    children=[]; logs=[]; locks=[]
    try:
        domain,port,locks=allocate(a.output/'session_locks')
        env=dict(base_env,ROS_DOMAIN_ID=str(domain),GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',ROS_LOG_DIR=str(dest/'ros'),GAZEBO_LOG_PATH=str(dest/'gazebo'))
        rv=yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text())
        rv['Panels']=[]; rv['Window Geometry']=dict(Width=a.window_width,Height=a.window_height,X=20,Y=40)
        (dest/'native.rviz').write_text(yaml.safe_dump(rv,sort_keys=False))
        def launch(name, cmd):
            log=(dest/(name+'.log')).open('w'); logs.append(log)
            p=subprocess.Popen([str(c) for c in cmd],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True); children.append(p); return p
        viz=launch('visualization',['ros2','launch','sa_srm_mpc_gazebo','lidar_visualization.launch.py','rviz:=false','odom_topic:=/ground_truth/odom','prediction_steps:=20','obstacle_height:=0.7'])
        rviz=launch('rviz',['rviz2','-d',dest/'native.rviz','--ros-args','-p','use_sim_time:=true'])
        wid=wait_window(rviz,env,a.window_width,a.window_height)
        if viz.poll() is not None: raise RuntimeError('visualization launch exited')
        cap=launch('capture',[sys.executable,'-B',Path(__file__).with_name('capture_window.py'),wid,dest,'--fps',a.fps])
        time.sleep(1)
        if cap.poll() is not None: raise RuntimeError('capture exited during startup')
        noise,delay=CONDITIONS[a.condition]
        cmd=[sys.executable,'-B',ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py','--output',dest/'trial','--mpc-root',ROOT/'benchmarks/risk_measures/mpc_roots'/method,'--scene','scene1','--scenario',scene,'--mode','motion','--seconds',a.seconds,'--post-goal-seconds',a.post_goal_seconds,'--scan-noise-std',noise,'--scan-delay',delay,'--scan-seed',seed,'--speed-limit',a.speed_limit,'--domain',domain,'--port',port]
        record.update(domain=domain,port=port,window=wid,command=list(map(str,cmd)))
        runner=launch('runner',cmd)
        while runner.poll() is None:
            if any(p.poll() is not None for p in (rviz,viz,cap)): raise RuntimeError('visualization or capture exited during trial')
            time.sleep(.5)
        record['runner_exit']=runner.returncode
        stop(cap); children.remove(cap)
        if cap.returncode != 0: raise RuntimeError(f'capture exited {cap.returncode}')
        stop(rviz); children.remove(rviz); stop(viz); children.remove(viz)
        for label,script in (('evaluate',ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),('posthoc',ROOT/'benchmarks/risk_measures/posthoc_metrics.py')):
            with (dest/(label+'.log')).open('w') as log:
                record[label+'_exit']=subprocess.run([sys.executable,'-B',str(script),str(dest/'trial')],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
        record['controller_request_seen']=request_seen(dest/'trial/controller.jsonl')
        record['completed']=record['runner_exit']==0 and record['evaluate_exit']==0 and record['posthoc_exit']==0 and valid(dest)
        if not record['completed']: raise RuntimeError('Trial or evaluation failed validation')
    except Exception as exc:
        record['error']=repr(exc)
    finally:
        for proc in reversed(children): stop(proc)
        for log in logs: log.close()
        for lock in locks: lock.close()
        record['controller_request_seen']=request_seen(dest/'trial/controller.jsonl')
    return record

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=DEFAULT_OUTPUT); p.add_argument('--condition',choices=CONDITIONS,default='moderate'); p.add_argument('--scenarios',default='crossing,dual,mixed'); p.add_argument('--seeds'); p.add_argument('--methods',default=','.join(METHODS)); p.add_argument('--seconds',type=float,default=90); p.add_argument('--post-goal-seconds',type=float,default=2); p.add_argument('--speed-limit',type=float,default=.28); p.add_argument('--fps',type=float,default=20); p.add_argument('--window-width',type=int,default=1920); p.add_argument('--window-height',type=int,default=1050); p.add_argument('--dry-run',action='store_true')
    a=p.parse_args(); a.output=a.output.resolve()
    try: seeds=seeds_arg(a.seeds)
    except ValueError as e: p.error(str(e))
    scenes=a.scenarios.split(','); methods=a.methods.split(',')
    if any(s not in seeds for s in scenes): p.error('A seed is required for each scenario')
    if any(m not in METHODS for m in methods): p.error('Unknown method')
    if a.fps<=0 or a.seconds<=0 or a.window_width<100 or a.window_height<100: p.error('Invalid dimensions, fps, or duration')
    print(f'Output: {a.output}\nCondition: {a.condition}; noise/delay: {CONDITIONS[a.condition]}',flush=True)
    for s in scenes:
        for m in methods: print(f'PLAN {s} {seeds[s]} {m} {a.output / "runs" / f"{s}_s{seeds[s]}_{m}"}',flush=True)
    if a.dry_run: return
    a.output.mkdir(parents=True,exist_ok=True)
    with (a.output/'recorder.lock').open('a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: raise RuntimeError('Another recorder holds recorder.lock')
        ledger=a.output/'execution.jsonl'; prior=lines(ledger) if ledger.exists() else []
        env=environment()
        for scene in scenes:
            for method in methods:
                seed=seeds[scene]; name=f'{scene}_s{seed}_{method}'; dest=a.output/'runs'/name
                matching=[r for r in prior if r.get('name')==name]
                settings={k:getattr(a,k) for k in ('seconds','post_goal_seconds','speed_limit','fps','window_width','window_height')}
                if matching and matching[-1].get('completed') and matching[-1].get('condition')==a.condition and matching[-1].get('settings')==settings and valid(dest): print('SKIP',name,flush=True); continue
                if (matching and (matching[-1].get('controller_request_seen') or matching[-1].get('completed'))) or (dest.exists() and request_seen(dest/'trial/controller.jsonl')): raise RuntimeError('Recorded trial requires review: '+name)
                for _ in range(3):
                    if dest.exists():
                        i=1
                        while dest.with_name(name+f'_failed_attempt_{i}').exists(): i+=1
                        dest.rename(dest.with_name(name+f'_failed_attempt_{i}'))
                    print('START',name,flush=True); rec=attempt(a,dest,scene,seed,method,env); rec['name']=name
                    append_ledger(ledger,rec); prior.append(rec)
                    if rec['completed']: print('DONE',name,flush=True); break
                    print('FAILED',name,rec.get('error'),flush=True)
                    if rec['controller_request_seen']: raise RuntimeError('Trial failed after controller request: '+name)
                else: raise RuntimeError('Three startup failures: '+name)

if __name__=='__main__': main()
