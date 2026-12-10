import json,os
from pathlib import Path
p=Path(__file__).resolve().parent/'cleanup.json';d=json.loads(p.read_text());found=[]
for proc in Path('/proc').iterdir():
 if not proc.name.isdecimal() or int(proc.name)==os.getpid():continue
 try:
  args=(proc/'cmdline').read_bytes().decode(errors='replace').split('\0');exe=Path(args[0]).name if args else ''
  if exe in ('gzserver','gzclient','ros2','safe_mpc_controller') or any('moving_lidar_record.py' in x or 'scene1_obstacles.py' in x for x in args):
   found.append(dict(pid=int(proc.name),command=' '.join(args).strip()))
 except (OSError,IndexError):pass
d.update(global_matching_processes=found,global_matching_process_count=len(found),clean=d.get('clean',False) and not found);p.write_text(json.dumps(d,indent=2)+'\n');print(json.dumps(d,indent=2))
