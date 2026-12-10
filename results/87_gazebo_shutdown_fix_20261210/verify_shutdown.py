from pathlib import Path
import json, os, subprocess, sys, time

root = Path(__file__).resolve().parents[2]
out = Path(__file__).resolve().parent
sys.path.insert(0, str(root/'tools/scene_video'))
from view_session import allocate

env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1',
           OMP_NUM_THREADS='1', MKL_NUM_THREADS='1', ROS_LOCALHOST_ONLY='1',
           GAZEBO_MODEL_DATABASE_URI='', PYTHONPATH=str(root/'sa_srm_mpc_ros/tools')+os.pathsep+os.environ.get('PYTHONPATH',''))
results = []
for i in range(1, 4):
    domain, port, locks = allocate(out/'session_locks')
    trial = out / f'crossing_{i}'
    cmd = [sys.executable, '-B', str(root/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),
           '--output', str(trial), '--mpc-root', str(root/'results/85_triple_ratio_and_bubble_tuning/mpc_roots/AB1_synergy_mid'),
           '--scene','scene1','--scenario','crossing','--mode','motion','--seconds','60',
           '--scan-noise-std','0.01','--scan-delay','0.05','--scan-seed','4401',
           '--speed-limit','0.28','--domain',str(domain),'--port',str(port)]
    print('START',i,flush=True)
    try:
        with (out/f'runner_{i}.log').open('x') as log:
            code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
        text=(trial/'launch.log').read_text()
        result={'run':i,'runner_exit':code,'outcome':json.loads((trial/'outcome.json').read_text()),
                'gazebo_clean_exit':'[INFO] [gzserver-1]: process has finished cleanly' in text,
                'gazebo_thread_error':'trying joining itself' in text,
                'gazebo_abnormal_exit':any('gzserver-1' in line and ('process has died' in line or 'terminate called' in line) for line in text.splitlines())}
        results.append(result)
        print('DONE',json.dumps(result),flush=True)
    finally:
        for lock in locks: lock.close()
    time.sleep(1)
(out/'verification.json').write_text(json.dumps(results,indent=2)+'\n')
