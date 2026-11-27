from pathlib import Path
import json,hashlib,shutil
import xml.etree.ElementTree as ET
root=Path.cwd();data=root/'results/44_wall_dynamic_completion_20261126'
read=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
a=read(data/'assessment.json');snapshot=data/'snapshots/candidate'
manifest=read(data/'snapshot_manifest.json')
nominal=read(data/'final/crossing_01/source_sha256.json')
noise=read(data/'impaired/crossing_01/source_sha256.json')
restored=read(data/'restored/occlusion_01/source_sha256.json')
rollback=read(data/'rollback.json')
xml=ET.parse(data/'tests.xml').getroot();suites=list(xml.iter('testsuite'))
tests={k:sum(int(s.attrib.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
assert tests['tests']==455 and not any(tests[k] for k in ('failures','errors','skipped'))
assert all(a[g]['complete'] and a[g]['source_consistent'] and a[g]['config_consistent'] and a[g]['detector_consistent'] for g in a)
assert nominal==noise
assert all(sha(snapshot/p)==h for p,h in nominal.items())
assert all(sha(snapshot/p)==h for p,h in manifest.items())
assert all(sha(root/p)==h for p,h in restored.items())
assert all(sha(root/p)==h for p,h in rollback['sha256'].items())
assert all(sha(root/'results/43_wall_dynamic_fix_20261126/snapshots/final_control'/p)==h for p,h in rollback['sha256'].items())
noise_source=read(data/'noise_transport_source.json')
assert sha(data/noise_source['path'])==noise_source['sha256']
for name in a['impaired']['runs']:
 trial=read(data/'impaired'/name/'trial.json')
 assert trial['sha256']['sa_srm_mpc_ros/tools/scan_impairment.py']==noise_source['sha256']
 assert a['impaired']['runs'][name]['scan_transport']['published']>50
 assert a['impaired']['runs'][name]['scan_transport']['dropped']==0
# Keep the actually retained control version separately from the failed candidate.
current=data/'snapshots/restored'
for p in list(restored)+['sa_srm_mpc_ros/tools/scene1_geometry.py','sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml']:
 target=current/p;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/p,target)
result={'completed_date_local':'2026-11-27','candidate_motion_trials':12,'candidate_impaired_trials':4,
 'restored_motion_occlusion_trials':3,'restored_repeated_occlusion_shadow':True,
 'retained_repeated_occlusion_capture_passed':read(data/'occlusion_shadow_assessment.json')['gates_passed'],
 'retained_repeated_occlusion_active_max_s':read(data/'occlusion_shadow_assessment.json')['maximum_active_latency_s'],
 'tests_after_rollback':tests,'test_warnings':3,'candidate_control_same_across_nominal_and_noise':True,
 'candidate_control_matches_snapshot':True,'all_snapshot_hashes_match':True,'restored_trials_match_current_control':True,
 'rollback_matches_previous_frozen_solver_config_node':True,'noise_transport_verified':True,
 'groups':{g:{k:v for k,v in x.items() if k!='runs'} for g,x in a.items()},
 'formal_wall_dynamic_acceptance':False,'current_solver_candidate_enabled':False,
 'full_four_scenario_suite_after_rollback':'not performed; only L-wall motion and repeated shadow revalidated',
 'remaining':['negative estimated clearance in solver candidate','low crossing/mixed adoption',
 'partial-occlusion circle extraction latency up to 1.9 s','noise static/dynamic classification',
 'extended-gate/new-UID subcase is unit-covered but lacks per-event measured gate/UID verification; repeated shadow reconciliations zero',
 'finite lost-hypothesis retirement is not evidence of free space behind walls']}
(data/'validation.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
