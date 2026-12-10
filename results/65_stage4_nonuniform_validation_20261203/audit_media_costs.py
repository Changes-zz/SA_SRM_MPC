"""Apply the same independent five-cost reconstruction to all8 fresh display runs."""
import csv,json,sys
from prepare import OUT,PROFILE,SCENES,save
from audit_costs import audit,ABS_TOL
reports=[];frames=[]
for scene in SCENES:
 for profile in ('uniform_2.0s',PROFILE):
  report,rows=audit(OUT/'media_runs'/profile/scene);reports.append(report);frames+=rows
  print(report['trial'],len(rows),'frames, errors',len(report['errors']),flush=True)
result=dict(passed=len(reports)==8 and all(r['passed'] for r in reports),trials=len(reports),checked_frames=len(frames),reports=reports,absolute_tolerances=ABS_TOL,
 scope='Independent display runs only, separate from formal16 matrix; startup/layout preflights not acceptance runs.')
save(OUT/'media_cost_recomputation.json',result)
if frames:
 with (OUT/'media_cost_recomputation_frames.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(frames[0]));w.writeheader();w.writerows(frames)
print('All8 display costs:',result['passed'],len(frames),'frames')
sys.exit(0 if result['passed'] else 1)
