"""Record three independent dual runs, preserving every attempt and exit code."""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess
import sys

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
source=[ROOT/p for p in ('config.yaml','integration_config.yaml','prediction_config.yaml',
 'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml',
 'sa_srm_mpc_gazebo/launch/lidar_visualization.launch.py','tools/scene_video/record_rviz_scenes.py')]
for folder in ('integration','mpc','environment','prediction','risk','sa_srm_mpc_ros/sa_srm_mpc_ros'):
 source.extend((ROOT/folder).glob('*.py'))
(OUT/'source_before.json').write_text(json.dumps({str(p.relative_to(ROOT)):
 hashlib.sha256(p.read_bytes()).hexdigest() for p in source},indent=2)+'\n')
results=[]
stopping=False
proc=None
def request_stop(signum, frame):
 global stopping
 stopping=True
 if proc is not None and proc.poll() is None:
  proc.send_signal(signal.SIGINT)
signal.signal(signal.SIGTERM,request_stop)
signal.signal(signal.SIGINT,request_stop)
for rep in range(1,4):
 dest=OUT/f'run_{rep:02}'
 cmd=[sys.executable,str(ROOT/'tools/scene_video/record_rviz_scenes.py'),'dual',
 '--output',str(dest),'--speed-limit','.28','--prediction-steps','20']
 print(f'BEGIN DUAL RUN {rep}/3',flush=True)
 with (OUT/f'run_{rep:02}.log').open('x') as log:
  proc=subprocess.Popen(cmd,cwd=ROOT,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),
   stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
  for line in proc.stdout:
   log.write(line);log.flush();print(f'RUN {rep}: {line}',end='',flush=True)
  code=proc.wait()
 results.append(dict(run=rep,exit_code=code,output=str(dest)))
 (OUT/'completion.json').write_text(json.dumps(results,indent=2)+'\n')
 print(f'END DUAL RUN {rep}: exit={code}',flush=True)
 if stopping:
  raise SystemExit('Stopped by user; current attempt preserved')
if any(r['exit_code'] for r in results):
 raise SystemExit('Some recordings failed; all attempts preserved; inspect completion.json')
