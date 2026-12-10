from pathlib import Path
import hashlib,json,subprocess,yaml
O=Path(__file__).resolve().parent;R=O.parents[1];P=R/'results/73_horizon_comparison_v2_20261206'
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=R,text=True).strip()=='0841bbeb49f18f0a405f744d948e733063c74faf'
assert not subprocess.check_output(['git','status','--porcelain=v1','--untracked-files=no'],cwd=R,text=True)
for f,expected in [('run_unit_tests.py.log','601 passed'),('test_gates.py.log','75 passed'),('dual_tests.log','5 passed')]:assert expected in (O/f).read_text(),f
assert json.loads((O/'stage_a_offline_gate.json').read_text())['frame_count']==20
m=json.loads((O/'trials_manifest.json').read_text());assert len(m['entries'])==28
for v in m['variants']:
 c=yaml.safe_load((O/'configs'/v/'integration_config.yaml').read_text())
 if v=='T2.0_dual_homotopy':assert c['solver']['dual_homotopy_seed'] and c['risk']['sigma_ref']==.5 and 'dt_schedule' not in c['model']
 else:assert not c['solver']['dual_homotopy_seed'] and c['risk']['sigma_ref']==.75 and c['model']['dt_schedule']==[.1]*10+[.2]*10
files=[p for p in (O/'experiment_src').rglob('*.py') if not p.is_symlink() and '__pycache__' not in p.parts]
files += [p for p in (O/'configs').rglob('*.yaml') if p.is_file() and not p.is_symlink()]
files += [O/x for x in ('trials_manifest.json','schedules.json','scene1_rtf10.world','run_75.py','posthoc_metrics.py')]
hashes={str(p.relative_to(O)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(O/'preflight_passed.json').write_text(json.dumps({'passed':True,'hashes':hashes},indent=2)+'\n')
print('preflight passed')
