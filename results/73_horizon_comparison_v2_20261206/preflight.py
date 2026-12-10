from pathlib import Path
import hashlib,json,subprocess,yaml
from prepare import OUT,ROOT,SRC,PROFILES
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()=='0841bbeb49f18f0a405f744d948e733063c74faf'
assert subprocess.check_output(['git','status','--porcelain=v1','--untracked-files=no'],cwd=ROOT,text=True)==''
assert '75 passed' in (OUT/'gates.log').read_text()
assert '601 passed' in (OUT/'unit_tests.log').read_text()
assert '4 passed' in (OUT/'telemetry_test.log').read_text()
for name,h in PROFILES.items():
 assert len(h)==20 and h[:3]==[.1]*3 and all(a<=b for a,b in zip(h,h[1:])) and all(abs(x/.1-round(x/.1))<1e-12 for x in h)
 cfg=yaml.safe_load((OUT/'configs'/name/'integration_config.yaml').read_text());base=yaml.safe_load((ROOT/'integration_config.yaml').read_text())
 assert cfg['risk']==base['risk']=={'theta_min':0.,'theta_max':5.,'sigma_ref':.5,'weight':2.}
 assert cfg['solver']['objective_scale_mode']=='status8_retry'
 assert cfg['safety']['slack_weight']==5000.
 assert cfg['model']['horizon']==20 and cfg['model']['dt']==.1
 lidar=yaml.safe_load((OUT/'configs'/name/'lidar_config.yaml').read_text())['bridge']
 assert (lidar['acceleration_std'],lidar['segment_spacing'],lidar['max_static'],lidar['horizon'],lidar['sample_period'])==(.4,.4,64,20,.1)
entries=json.loads((OUT/'trials_manifest.json').read_text())['entries'];assert len(entries)==56 and len({e['trial_id'] for e in entries})==56
paths=[p for p in SRC.rglob('*.py') if not p.is_symlink() and '__pycache__' not in p.parts]
paths += [p for p in (OUT/'configs').rglob('*.yaml') if p.is_file() and not p.is_symlink()]
paths += [OUT/x for x in ('trials_manifest.json','schedules.json','scene1_rtf10.world','run_73.py','posthoc_metrics.py')]
hashes={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
(OUT/'preflight_passed.json').write_text(json.dumps({'passed':True,'baseline':'0841bbeb49f18f0a405f744d948e733063c74faf','math_gates':'75 passed','unit_tests':'601 passed; root-specific closed-loop test uses isolated T2.0 config root','telemetry':'4 passed','hashes':hashes},indent=2)+'\n')
print('Preflight mathematical, telemetry, unit, config and tracked-file checks passed.')
