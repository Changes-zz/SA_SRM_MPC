"""Freeze phase-stratified paired trial inputs before seeing any new outcomes."""
import csv,json,math,sys,importlib.util
import numpy as np
from prepare import OUT,ROOT,SCENES,save,sha
sys.path.insert(0,str(OUT/'experiment_src/scene_tools'))
_spec=importlib.util.spec_from_file_location('frozen_scene1_geometry67',OUT/'experiment_src/scene_tools/scene1_geometry.py')
_geometry=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(_geometry)
position,models,validate_geometry=_geometry.position,_geometry.models,_geometry.validate_geometry
from evaluate_wall_smoke import occupied_boxes,segment_box_distance
MASTER=20261204;K=10

def build():
 boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int));paths=validate_geometry(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt')
 entries=[]
 for si,scene in enumerate(SCENES):
  permutation=np.random.default_rng(np.random.SeedSequence([MASTER,si,314])).permutation(K)
  for seed_id in range(K):
   rng=np.random.default_rng(np.random.SeedSequence([MASTER,si,seed_id]));stratum=int(permutation[seed_id])
   variation=dict(phase_stratum=stratum,phase_offset_rad=float((stratum+rng.random())*2*math.pi/K),speed_multiplier=float(rng.uniform(.8,1.2)),start_delay_s=float(rng.uniform(0,3)))
   spawn=[float(rng.uniform(-.2,.2)),float(-1+rng.uniform(-.15,.15))];yaw=float(math.pi/2+rng.uniform(-.2,.2))
   obstacle={n:position(scene,n,0.,variation) for n in models(scene)}
   wall=min(segment_box_distance(spawn,spawn,b)-.3 for b in boxes)
   circle=min(np.linalg.norm(np.array(spawn)-xy)-.5 for xy in obstacle.values())
   assert wall>=.02 and circle>=.02
   base=dict(seed_id=seed_id,scenario=scene,spawn=spawn,yaw=yaw,goal=[0.,4.],variation=variation,
    gazebo_seed=int(rng.integers(1,2**31-1)),scan_seed=int(rng.integers(1,2**31-1)),risk_sampling_seed=20261032,
    geometry_check=dict(initial_wall_gap_m=float(wall),initial_circle_gap_m=float(circle),spatial_path_wall_gap_m=float(paths[scene])))
   for group in ('nominal','impaired'):
    entries.append(dict(**base,trial_id=f'{scene}_seed{seed_id:02}_{group}',group=group,
      scan_impairment=dict(noise_std_m=0. if group=='nominal' else .01,delay_sim_s=0. if group=='nominal' else .05,seed=base['scan_seed'])))
 # Interleave scenes within each seed, reducing single-scene temporal blocks.
 order={s:i for i,s in enumerate(SCENES)};entries.sort(key=lambda e:(e['seed_id'],order[e['scenario']],e['group']))
 return dict(schema=1,master_seed=MASTER,seeds_per_scene=K,scenes=list(SCENES),entries=entries,
  actual_first_batch=dict(config_name='58_baseline',group='nominal',trials=40),
  fixed_baseline=dict(T_s=2.,N=20,dt_s=.1,speed_limit_mps=.28,measurement_std_m=.1,acceleration_std_mps2=.4,RTF=1.,solve_budget_s=.15,prediction_solve_cap_s=.085,observation_age_s=.3),
  sensor_note='Nominal means no added relay impairment; original simulated ray sensor retains intrinsic Gaussian std0.008m. Gazebo seed explicitly forwarded.',
  phase_note='10 equal phase strata sampled once per scene; stratification does not guarantee specific encounter categories or statistical significance.',
  delay_note='Hold phase-offset position until start_delay, then cosine motion. Activation can have a velocity jump; no hidden ramp added.',
  repeatability_note='Scenario/seed inputs are deterministic and paired. ROS scheduling and closed-loop scan consumption still prevent bitwise identical trajectories.')
if __name__=='__main__':
 result=build();p=OUT/'trials_manifest.json'
 if p.exists():assert json.loads(p.read_text())==result,'Frozen manifest would change'
 else:save(p,result)
 with (OUT/'trials_manifest.csv').open('w',newline='') as f:
  rows=[dict(seed_id=e['seed_id'],scenario=e['scenario'],group=e['group'],phase_stratum=e['variation']['phase_stratum'],phase_offset_rad=e['variation']['phase_offset_rad'],speed_multiplier=e['variation']['speed_multiplier'],start_delay_s=e['variation']['start_delay_s'],spawn_x=e['spawn'][0],spawn_y=e['spawn'][1],spawn_yaw=e['yaw'],gazebo_seed=e['gazebo_seed'],scan_seed=e['scan_seed']) for e in result['entries']]
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 save(OUT/'manifest_sha256.json',dict(path='trials_manifest.json',sha256=sha(p),frozen_before_simulation=True))
 print('Frozen80 paired scenario cells; first batch40 nominal; all spawn/path geometry checks pass')
