import importlib.util,json,math,sys
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(OUT));sys.path.insert(0,str(OUT/'experiment_src/scene_tools'))
from make_manifest import build,models,position

def test_frozen_paired_manifest():
 data=build();assert data==json.loads((OUT/'trials_manifest.json').read_text())
 assert len(data['entries'])==80
 for scene in data['scenes']:
  nom=[e for e in data['entries'] if e['scenario']==scene and e['group']=='nominal']
  assert sorted(e['variation']['phase_stratum'] for e in nom)==list(range(10))
  for e in nom:
   other=next(o for o in data['entries'] if o['scenario']==scene and o['seed_id']==e['seed_id'] and o['group']=='impaired')
   for k in ('variation','spawn','yaw','gazebo_seed','scan_seed'):assert e[k]==other[k]
   assert min(e['geometry_check'].values())>=.02

def test_original_geometry_exact_and_speed_scaling():
 root=OUT.parents[1];spec=importlib.util.spec_from_file_location('original_geometry67',root/'sa_srm_mpc_ros/tools/scene1_geometry.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
 for scene in ('crossing','dual','mixed','occlusion'):
  for name in models(scene):
   for t in (0.,.1,3.,20.,100.):
    assert position(scene,name,t)==m.position(scene,name,t)
    assert np.allclose(position(scene,name,t,dict(phase_offset_rad=0,speed_multiplier=1,start_delay_s=0)),m.position(scene,name,t),atol=1e-14)
   for speed in (.8,1.2):
    var=dict(phase_offset_rad=1.2,speed_multiplier=speed,start_delay_s=1.3)
    assert position(scene,name,0,var)==position(scene,name,1.3,var)
    for t in (2.,5.,15.):
     eps=1e-5;v=np.linalg.norm(np.subtract(position(scene,name,t+eps,var),position(scene,name,t-eps,var)))/(2*eps)
     assert v <= (0 if name=='r3_static' else (.45 if scene=='occlusion' else .25)*speed)+1e-8
