from pathlib import Path
import os, sys, time, json, subprocess, signal, re, ctypes
import yaml

R = Path(__file__).resolve().parents[2]
P = Path(__file__).resolve().parent
sys.path.insert(0, str(R / 'tools/scene_video'))
from view_session import allocate

def stop(p):
    for sig, timeout in [(signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
        try: os.killpg(p.pid, sig)
        except ProcessLookupError: return
        try: p.wait(timeout=timeout)
        except subprocess.TimeoutExpired: continue
        try: os.killpg(p.pid, signal.SIGTERM)
        except ProcessLookupError: pass
        return

def window(pid):
    for line in subprocess.check_output(['xwininfo', '-root', '-tree'], text=True).splitlines():
        if 'RViz' not in line: continue
        match = re.search(r'0x[0-9a-fA-F]+', line)
        if not match: continue
        wid = match.group()
        prop = subprocess.run(['xprop', '-id', wid, '_NET_WM_PID'], capture_output=True, text=True).stdout
        if re.search(r'=\s*'+str(pid)+r'\b', prop): return wid

def run(scene, variant):
    name = variant+'_'+scene
    dest = P/'runs'/name
    dest.mkdir(parents=True, exist_ok=False)
    domain, port, locks = allocate(P/'session_locks')
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
        GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_MODEL_DATABASE_URI='',
        ROS_LOG_DIR=str(dest/'ros'), GAZEBO_LOG_PATH=str(dest/'gazebo'),
        OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
        PYTHONDONTWRITEBYTECODE='1', PYTHONPATH=str(R/'sa_srm_mpc_ros/tools')+os.pathsep+os.environ.get('PYTHONPATH',''))
    rv = yaml.safe_load((R/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text())
    rv['Panels'] = []
    rv['Window Geometry'] = dict(Width=1920, Height=1050, X=20, Y=40)
    (dest/'native.rviz').write_text(yaml.safe_dump(rv, sort_keys=False))
    children=[]; logs=[]; commands={}
    def launch(name, cmd):
        commands[name]=list(map(str,cmd)); f=(dest/(name+'.log')).open('x'); logs.append(f)
        p=subprocess.Popen(commands[name], cwd=R, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(p); return p
    try:
        print('START',name,flush=True)
        launch('visualization',['ros2','launch','sa_srm_mpc_gazebo','lidar_visualization.launch.py','rviz:=false','odom_topic:=/ground_truth/odom','prediction_steps:=20','obstacle_height:=0.7'])
        rvproc=launch('rviz',['rviz2','-d',str(dest/'native.rviz'),'--ros-args','-p','use_sim_time:=true'])
        wid=None
        for _ in range(150):
            if rvproc.poll() is not None: raise RuntimeError('RViz exited')
            wid=window(rvproc.pid)
            if wid: break
            time.sleep(.2)
        if not wid: raise RuntimeError('RViz window missing')
        x=ctypes.CDLL('libX11.so.6'); x.XOpenDisplay.restype=ctypes.c_void_p
        d=x.XOpenDisplay(None); x.XRaiseWindow.argtypes=[ctypes.c_void_p,ctypes.c_ulong]; x.XFlush.argtypes=[ctypes.c_void_p]
        x.XRaiseWindow(d,int(wid,16)); x.XFlush(d); time.sleep(1)
        cap=launch('capture',[sys.executable,'-B',str(R/'results/78_advisor_presentation_videos/capture_window.py'),wid,str(dest)])
        time.sleep(1)
        if cap.poll() is not None: raise RuntimeError('capture exited')
        root=R/'results/85_triple_ratio_and_bubble_tuning/mpc_roots'/variant
        runner=launch('runner',[sys.executable,'-B',str(R/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(dest/'trial'),'--mpc-root',str(root),'--scene','scene1','--scenario',scene,'--mode','motion','--seconds','90','--post-goal-seconds','2','--scan-noise-std','0.01','--scan-delay','0.05','--scan-seed',str({'crossing':4401, 'dual':4501, 'mixed':4601}[scene]),'--speed-limit','0.28','--domain',str(domain),'--port',str(port)])
        (dest/'commands.json').write_text(json.dumps(dict(commands=commands,domain=domain,port=port,window=wid),indent=2)+'\n')
        while runner.poll() is None:
            if rvproc.poll() is not None or cap.poll() is not None: raise RuntimeError('RViz or capture exited during run')
            time.sleep(.5)
        code=runner.returncode
        stop(cap); children.remove(cap)
        trial=dest/'trial'
        for label, script in [('evaluation',R/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),('posthoc',R/'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py')]:
            if trial.exists():
                with (dest/(label+'.log')).open('x') as f:
                    subprocess.run([sys.executable,'-B',str(script),str(trial)],cwd=R,env=env,stdout=f,stderr=subprocess.STDOUT)
        print('DONE',name,'runner',code,flush=True)
    except Exception as e:
        (dest/'failure.txt').write_text(repr(e)+'\n'); print('FAILED',name,repr(e),flush=True)
    finally:
        for p in reversed(children): stop(p)
        for f in logs: f.close()
        for lock in locks: lock.close()

if __name__=='__main__':
    for scene in ('crossing','dual','mixed'):
        for variant in ('AB1_synergy_mid',):
            run(scene,variant)
