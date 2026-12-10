from pathlib import Path
import difflib
from prepare import ROOT,SRC,OUT
parts=[];changed=[]
for p in sorted(SRC.rglob('*.py')):
 if p.is_symlink() or '__pycache__' in p.parts:continue
 rel=p.relative_to(SRC)
 base=ROOT/rel if rel.parts[0]!='sa_srm_mpc_ros' else ROOT/'sa_srm_mpc_ros'/rel
 assert base.exists(),base
 old=base.read_text().splitlines(True);new=p.read_text().splitlines(True)
 if old!=new:
  changed.append(str(rel));parts.extend(difflib.unified_diff(old,new,fromfile='main/'+str(base.relative_to(ROOT)),tofile='experiment_src/'+str(rel)))
(OUT/'experimental_diff.patch').write_text(''.join(parts))
print('Isolated changed Python files:',len(changed),', '.join(changed))
