#!/usr/bin/env python3
"""Gate release on recorded hard criteria; optionally sync the real template."""
import argparse,hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
r=Path(__file__).resolve().parents[1];repo=r.parents[1]
p=argparse.ArgumentParser();p.add_argument('--sync-real',action='store_true');args=p.parse_args()
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
a=read(r/'assessment.json');selection=read(r/'selection.json');n=selection['selected_min_circle_fit_points'];checks={}
for g in ('final','impaired'):
 checks[g+'_complete']=a[g]['complete'];checks[g+'_hard_pass']=a[g]['all_hard_pass']
 for k in ('source_consistent','config_consistent','library_consistent'):checks[g+'_'+k]=a[g][k]
checks['selected_shadow_hard_pass']=len(a['comparison'][str(n)])==2 and all(t['hard_pass'] for t in a['comparison'][str(n)].values())
paths=[p.parent for g in ('final','impaired') for p in (r/g).glob('*/summary.json')]
refs=[read(p/'source_sha256.json') for p in paths];cfg=[(p/'lidar_config.yaml').read_bytes() for p in paths];libs=[read(p/'trial.json')['detector_library_sha256'] for p in paths]
checks['same_source_across_16']=len(refs)==16 and all(x==refs[0] for x in refs)
checks['same_config_across_16']=len(cfg)==16 and len(set(cfg))==1
checks['same_library_across_16']=len(libs)==16 and len(set(libs))==1
checks['current_controller_matches_trials']=bool(refs) and all(sha(repo/name)==digest for name,digest in refs[0].items())
checks['current_profile_matches_trials']=bool(cfg) and (repo/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_bytes()==cfg[0]
checks['selected_shadow_matches_formal']=bool(refs) and bool(cfg) and bool(libs) and all(read(r/'comparison'/f'min{n}'/name/'source_sha256.json')==refs[0] and (r/'comparison'/f'min{n}'/name/'lidar_config.yaml').read_bytes()==cfg[0] and read(r/'comparison'/f'min{n}'/name/'trial.json')['detector_library_sha256']==libs[0] for name in ('restored_occlusion_shadow','noisy_shadow'))
restored=read(r/'solver_restoration.json');checks['solver_exactly_results43']=sha(repo/'integration/solver.py')==restored['sha256']
unit=None
if (r/'pytest.xml').exists():
 suites=ET.parse(r/'pytest.xml').getroot();suites=[suites] if suites.tag=='testsuite' else list(suites)
 unit={k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
checks['regressions_passed']=unit is not None and unit['tests']>0 and unit['failures']==unit['errors']==unit['skipped']==0
manifest=read(r/'snapshot_final/manifest.json');changed=[name for name,digest in manifest.items() if sha(repo/name)!=digest]
allowed='sa_srm_mpc_gazebo/config/lidar_real.yaml'
checks['frozen_control_resources_unchanged']=all(name==allowed for name in changed)
sealed=all(checks.values());real_sync=None
if args.sync_real:
 if not sealed:raise SystemExit('Hard gates are not all met; real profile was not changed')
 target=repo/allowed;old=target.read_bytes();real=yaml.safe_load(old);sim=yaml.safe_load((repo/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text())
 mappings={key:real['bridge'][key] for key in ('odom_topic','odom_velocity_frame') if key in real['bridge']}
 real['extractor']=sim['extractor'];real['bridge']={**sim['bridge'],**mappings};real['tracker']=sim['tracker']
 # Existing measurement_std_m was an unmeasured template value. Keep the
 # provisional algorithm noise value consistent until real calibration.
 real['sensor_template']['measurement_std_m']=real['bridge']['measurement_std']
 text='# Simulation-validated algorithm profile, 2026-11-27. Real input/TF/noise calibration is still required.\n# Evidence: results/46_wall_confirmation_20261127/release.json; two-hit track confirmation.\n'+yaml.safe_dump(real,sort_keys=False,allow_unicode=True)
 target.write_text(text)
 real_sync={'source_profile':'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml','target_profile':allowed,
  'old_sha256':hashlib.sha256(old).hexdigest(),'new_sha256':sha(target),'algorithm_blocks_synced':['extractor','bridge','tracker'],
  'input_mappings_preserved':{'scan_topic':real['scan_topic'],**mappings},'measurement_std_m_provisional':real['bridge']['measurement_std'],
  'hardware_dry_run_performed':False}
 (r/'real_sync.json').write_text(json.dumps(real_sync,ensure_ascii=False,indent=2)+'\n')
elif (r/'real_sync.json').exists():real_sync=read(r/'real_sync.json')
result={'sealed':sealed,'scope':'scene1 normal wall/cylinder simulation, 0.4 m/s requested cap, 12 nominal + 4 light impairment; user criteria 2026-11-27',
 'checks':checks,'unit_tests':unit,'selected_min_circle_fit_points':n,'acceptance_is_diagnostic_only':True,
 'failed_trials':{g:{k:t['hard_failures'] for k,t in a[g]['runs'].items() if t['hard_failures']} for g in ('final','impaired')},
 'real_sync':real_sync,'hardware_dry_run_performed':False}
result['frozen_files']=len(manifest)
result['intentional_post_validation_resource_changes']=[name for name,digest in manifest.items() if sha(repo/name)!=digest]
if (r/'process_cleanup.json').exists():result['process_cleanup']=read(r/'process_cleanup.json')
if (r/'doc_links.log').exists():
 import re
 match=re.search(r'links_checked (\d+) missing (\d+)',(r/'doc_links.log').read_text())
 if match:result['documentation_links']={'checked':int(match[1]),'missing':int(match[2])}
if (r/'patch_validation.json').exists():result['patch_rebuild_matches_runtime']=read(r/'patch_validation.json')['all_match']
if (r/'real_profile_check.json').exists():result['real_profile_verification']=read(r/'real_profile_check.json')
(r/'release.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2))
