"""Eight separate display runs, preserved regardless of result; produce four comparisons."""
from pathlib import Path
import json,os,sys,time
import rclpy
from prepare import OUT,ROOT,SCENES,PROFILE,save,sha,source_hashes
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
from media_record_rviz import record

def main():
 d=json.loads((OUT/'decisions.json').read_text())
 assert d['safety_16_of_16'] and d['runtime_passes']==16 and d['integrity_passed'] and d['cost_recomputation_passed'],'Media gate not passed'
 assert source_hashes()==json.loads((OUT/'frozen_source_sha256.json').read_text())
 domain,port,locks=allocate(OUT/'media_locks');os.environ.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
 media=OUT/'media_runs';media.mkdir(exist_ok=True);os.environ['ROS_LOG_DIR']=str(media/'observer_ros')
 save(OUT/'media_plan.json',dict(status='recording',scenes=list(SCENES),profiles=[PROFILE,'uniform_2.0s'],
  baseline='Current frozen58 policy with uniform grid; separate fresh display run, not historical58 trial replay',
  no_selected_retries=True,formal_matrix_unchanged=True,domain=domain,port=port,
  HUD='Native RViz overlay; nonuniform metadata read-only bridge from actual live result log; old floating cost marker disabled',
  display_package='Isolated optional-schema extension, no mainline build/install changes',
  source=source_hashes()))
 rclpy.init()
 try:
  for scene in SCENES:
   for profile in (PROFILE,'uniform_2.0s'):
    output=media/profile;output.mkdir(exist_ok=True)
    try:
     record(scene,output,port,mpc_root=OUT/'configs'/profile, max_seconds=90.,lidar_config=OUT/'configs'/profile/'lidar_config.yaml')
     status='recorded'
    except Exception as e:
     status=f'failed: {type(e).__name__}: {e}'
     print('MEDIA ATTEMPT RETAINED',scene,profile,status,flush=True)
    with (OUT/'media_execution.jsonl').open('a') as f:f.write(json.dumps(dict(scene=scene,profile=profile,status=status))+'\n')
 finally:
  rclpy.try_shutdown()
  for lock in locks:lock.close()
 print('All8 separate media attempts retained',flush=True)
if __name__=='__main__':main()
