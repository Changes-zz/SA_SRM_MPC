from pathlib import Path
import json, shutil, hashlib
import yaml
P=Path(__file__).resolve().parent; B=P.parent/'67_statistical_eval_framework_20261204'
manifest=json.loads((B/'trials_manifest.json').read_text()); wanted={('crossing',3),('dual',2),('dual',6),('mixed',8)}
cells=[x for x in manifest['entries'] if (x['scenario'],x['seed_id']) in wanted and x['group'] in ('nominal','impaired')]
assert len(cells)==8 and len({(x['scenario'],x['seed_id'],x['group']) for x in cells})==8
variants={'adaptive':{},'theta0':{'fixed_theta':0.0},'theta5':{'fixed_theta':5.0},'no_srm':{'weight':0.0}}
rows=[]
for variant,changes in variants.items():
 dest=P/'configs'/variant
 if not dest.exists():shutil.copytree(B/'configs/58_baseline',dest,symlinks=True)
 config=dest/'integration_config.yaml';doc=yaml.safe_load(config.read_text());doc['risk'].update(changes);config.write_text(yaml.safe_dump(doc,sort_keys=False,allow_unicode=True))
 for c in cells:
  x=dict(c);x['trial_id']=c['trial_id']+'_'+variant;x['variant']=variant;rows.append(x)
assert len(rows)==32
(P/'probe_manifest.json').write_text(json.dumps({'selection':'Four preselected nominal failures to probe near encounters, not representative or independent confirmation','entries':rows},indent=2,ensure_ascii=False))
print('Frozen',len(rows),'cells')
