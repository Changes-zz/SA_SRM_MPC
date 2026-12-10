from pathlib import Path
import json,subprocess,hashlib,os
from PIL import Image
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1]
rows=json.loads((OUT/'trial_metrics.json').read_text()); good=rows
post=subprocess.check_output(['git','diff','--binary'],cwd=ROOT); (OUT/'post_run_tracked.diff').write_bytes(post)
pre=(OUT/'pre_run_tracked.diff').read_bytes()
images={}
for p in sorted((OUT/'figures').glob('*.png')):
 try:
  with Image.open(p) as image:image.verify()
  images[p.name]=True
 except Exception:images[p.name]=False
# Inspect /proc directly so the inspection command does not match itself.
residual=[]
for d in Path('/proc').iterdir():
 if not d.name.isdigit() or int(d.name)==os.getpid():continue
 try:
  args=(d/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace').strip()
  if args and any(k in args for k in ('gzserver','gzclient','sa_srm_mpc','obstacle_extractor')):residual.append({'pid':int(d.name),'args':args})
 except (OSError,ProcessLookupError):pass
checks=[]
for r in good:
 d=OUT/'trials'/r['attempt'];checks.append({'variant':r['variant'],'condition':r['condition'],'scenario':r['scenario'],'attempt':r['attempt'],'active_rtf':r['active_rtf'],'logs_complete':all((d/f).is_file() and (d/f).stat().st_size>0 for f in ('controller.jsonl','recording.jsonl','trial.json','outcome.json','posthoc_metrics.json','launch.log','recorder.log')),'trajectory_complete':r['valid_trajectory'],'truth_complete':r['valid_truth'],'risk_complete':r['valid_risk']})
v={'completed_encounters':len(good),'expected_completed_encounters':32,'all_32_completed':len(good)==32 and len({(r['variant'],r['scenario'],r['condition']) for r in good})==32 and all(r['runner_exit']==0 for r in good),'all_rtf_at_least_098':len(good)==32 and all(r['active_rtf'] is not None and r['active_rtf']>=.98 for r in good),'all_logs_and_truth_complete':len(good)==32 and all(c['logs_complete'] and c['trajectory_complete'] and c['truth_complete'] and c['risk_complete'] for c in checks),'trials':checks,'images_decodable':images,'all_expected_images_decodable':len(images)==2 and all(images.values()),'tracked_diff_byte_identical':pre==post,'pre_diff_sha256':hashlib.sha256(pre).hexdigest(),'post_diff_sha256':hashlib.sha256(post).hexdigest(),'residual_matching_processes':residual}
(OUT/'verification.json').write_text(json.dumps(v,indent=2)+'\n')
print(json.dumps({k:x for k,x in v.items() if k not in ('trials','residual_matching_processes')},indent=2));print('residual',residual)
