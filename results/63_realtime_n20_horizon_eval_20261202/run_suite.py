"""Twelve serial, headless normal trials. Preserve all outcomes; no retries selected."""
from pathlib import Path
from contextlib import ExitStack
import json, os, subprocess, sys, time, shutil, signal
import numpy as np
from prepare import OUT,ROOT,setup,save
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
from ament_index_python.packages import get_package_prefix

def stop(p):
    for sig,wait in ((signal.SIGINT,8),(signal.SIGTERM,3),(signal.SIGKILL,2)):
        try: os.killpg(p.pid,sig)
        except ProcessLookupError: return
        try: p.wait(timeout=wait)
        except subprocess.TimeoutExpired: continue
        try: os.killpg(p.pid,0)
        except ProcessLookupError: return

def run(dt,scene,domain,port):
    dest=OUT/'nominal'/f'dt{dt:.2f}'/f'{scene}_01'
    if dest.exists():
        print('EXISTS',dest,flush=True);return
    dest.mkdir(parents=True)
    cfg=OUT/'configs'/f'dt{dt:.2f}'
    for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
        shutil.copyfile(cfg/name,dest/('mpc_'+name))
    shutil.copyfile(cfg/'lidar_config.yaml',dest/'lidar_config.yaml')
    shutil.copyfile(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dest/'map.txt')
    trial=dict(scene='scene1',scenario=scene,mode='motion',spawn=[0.,-1.],goal=[0.,4.],
        robot_radius_m=.3,speed_limit_mps=.28,dt=dt,horizon=20,horizon_s=20*dt,rtf=1.,plan_steps=3,
        solve_budget_s=.15,max_observation_age_s=.3,scan_impairment=dict(noise_std_m=0.,delay_sim_s=0.,seed=1))
    save(dest/'trial.json',trial)
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',
        GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',
        ROS_LOG_DIR=str(dest/'ros'),GAZEBO_LOG_PATH=str(dest/'gazebo'),
        OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',
        CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib'),
        CASTOR_EXP_RTF='1.0',CASTOR_EXP_PLAN_STEPS='3',CASTOR_EXP_LIDAR_STEADY_AGE='.3')
    env['PYTHONPATH']=str(OUT/'experiment_src')+':'+str(ROOT)+':'+env.get('PYTHONPATH','')
    env['AMENT_PREFIX_PATH']=str(OUT/'launch_overlay')+':'+env.get('AMENT_PREFIX_PATH','')
    names=['r3_a']+(['r3_b'] if scene=='dual' else [])+(['r3_static'] if scene=='mixed' else [])
    tools=ROOT/'sa_srm_mpc_ros/tools'
    commands=[('recorder',[sys.executable,str(tools/'moving_lidar_record.py'),'--output',str(dest/'recording.jsonl'),'--names',*names,'--seconds','160']),
        ('simulation',['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',
        f'stage1_root:={cfg}',f'world:={OUT/"scene1_rtf10.world"}',f'lidar_config:={cfg/"lidar_config.yaml"}',
        f'scenario:={scene}','solve_budget:=0.15','speed_limit:=0.28','dry_run:=false','shadow_mode:=false','gui:=false',f'trace_path:={dest/"controller.jsonl"}'])]
    print('START',dt,scene,flush=True)
    outcome='timed_out';started=time.monotonic(); goal_wall=None
    with ExitStack() as stack:
        children=[]
        for name,cmd in commands:
            log=stack.enter_context((dest/f'{name}.log').open('w'))
            p=subprocess.Popen(cmd,cwd=cfg,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            children.append(p);stack.callback(stop,p)
        while time.monotonic()-started<140:
            if any(p.poll() is not None for p in children):outcome='process_exited';break
            trace=dest/'controller.jsonl'
            if trace.exists() and '"event": "goal_reached"' in trace.read_text():
                if goal_wall is None: goal_wall=time.monotonic();outcome='goal_reached'
                if time.monotonic()-goal_wall> (8 if scene=='occlusion' else 2): break
            time.sleep(.25)
    save(dest/'outcome.json',dict(outcome=outcome,wall_seconds=time.monotonic()-started))
    with (dest/'evaluation.log').open('w') as log:
        result=subprocess.run([sys.executable,str(tools/'evaluate_wall_dynamic.py'),str(dest)],env=env,stdout=log,stderr=subprocess.STDOUT)
    print('DONE',dt,scene,outcome,'eval',result.returncode,flush=True)

def main():
    setup()
    domain,port,locks=allocate(OUT/'session_locks')
    try:
        # Most constrained scene first, then every configuration/scene once.
        for dt in (.1,.15,.2):
            for scene in ('dual','mixed','crossing','occlusion'): run(dt,scene,domain,port)
    finally:
        for lock in locks:lock.close()
if __name__=='__main__': main()
