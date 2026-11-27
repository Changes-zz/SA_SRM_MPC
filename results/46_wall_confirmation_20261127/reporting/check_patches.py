#!/usr/bin/env python3
from pathlib import Path
import subprocess,tempfile,shutil,json,hashlib
r=Path(__file__).resolve().parents[1];repo=r.parents[1]
upstream=Path('/home/changes/Research/perception_ws/src/obstacle_detector_2')
patches=['first_point','circle_curvature','circle_residual','circle_duplicates','sparse_circle']
files=['src/obstacle_extractor.cpp','include/obstacle_detector/obstacle_extractor.h']
with tempfile.TemporaryDirectory(prefix='sa45_patch_') as d:
 d=Path(d)
 for name in files:
  p=d/name;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(upstream/name,p)
 logs=[]
 for name in patches:
  patch=repo/f'sa_srm_mpc_ros/tools/obstacle_extractor_{name}.patch'
  logs.append(subprocess.run(['patch','-p1','-d',str(d)],input=patch.read_text(),text=True,capture_output=True,check=True).stdout)
 match={name:(d/name).read_bytes()==(repo/'runtime_ros/src/obstacle_detector'/name).read_bytes() for name in files}
 result={'patches':patches,'matches_runtime':match,'all_match':all(match.values()),'logs':logs}
 (r/'patch_validation.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
 if not all(match.values()):raise SystemExit(1)
