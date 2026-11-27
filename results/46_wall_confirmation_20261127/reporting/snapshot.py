#!/usr/bin/env python3
import hashlib,json,shutil
from pathlib import Path
r=Path(__file__).resolve().parents[1];root=r.parents[1];dest=r/'snapshot_final'
dest.mkdir(exist_ok=False)  # Never overwrite the frozen trial version.
selected=json.loads((r/'selection.json').read_text())['selected_min_circle_fit_points']
reference=json.loads((r/'comparison'/f'min{selected}'/'restored_occlusion_shadow/source_sha256.json').read_text())
files=set(reference)
for base in ['sa_srm_mpc_ros/tools','sa_srm_mpc_gazebo/launch','sa_srm_mpc_gazebo/config','sa_srm_mpc_gazebo/maps','sa_srm_mpc_gazebo/worlds']:
 files.update(str(p.relative_to(root)) for p in (root/base).rglob('*') if p.is_file() and '__pycache__' not in str(p))
files.update(['settings.py','tests/test_integration_solver.py','sa_srm_mpc_ros/test/test_lidar_tracks.py','tests/test_extractor_sparse_circle.py','runtime_ros/src/obstacle_detector/src/obstacle_extractor.cpp','runtime_ros/src/obstacle_detector/include/obstacle_detector/obstacle_extractor.h'])
manifest={}
for name in sorted(files):
 p=root/name
 if not p.exists():continue
 target=dest/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
 manifest[name]=hashlib.sha256(p.read_bytes()).hexdigest()
(dest/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print('Frozen files:',len(manifest))
