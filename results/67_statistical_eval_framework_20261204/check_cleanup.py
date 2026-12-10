"""Find only experiment-owned children by their dedicated ROS_LOG_DIR."""
from pathlib import Path
import json,os
OUT=Path(__file__).resolve().parent
remaining=[]
for p in Path('/proc').iterdir():
 if not p.name.isdigit() or int(p.name)==os.getpid():continue
 try:
  env=p.joinpath('environ').read_bytes().split(b'\0');ros=next((v.split(b'=',1)[1].decode() for v in env if v.startswith(b'ROS_LOG_DIR=')),None)
  if ros and Path(ros).is_relative_to(OUT):
   cmd=p.joinpath('cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace');remaining.append(dict(pid=int(p.name),command=cmd,ros_log_dir=ros))
 except (OSError,ValueError):continue
(OUT/'cleanup.json').write_text(json.dumps(dict(remaining_owned_children=remaining,clean=not remaining,scope='Only processes whose ROS_LOG_DIR is inside this experiment; no unrelated process signals sent'),indent=2)+'\n')
print(json.dumps({'remaining_owned_children':len(remaining)}));assert not remaining
