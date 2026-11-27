#!/usr/bin/env python3
import hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET
r=Path(__file__).resolve().parents[1];repo=r.parents[1]
manifest=json.loads((r/'snapshot_final/manifest.json').read_text())
changed=[name for name,digest in manifest.items() if hashlib.sha256((repo/name).read_bytes()).hexdigest()!=digest]
groups={};all_source=[];all_configs=[];all_libs=[]
for group,expected in [('final',12),('impaired',4)]:
 trials=sorted(p.parent for p in (r/group).glob('*/summary.json'))
 source=[json.loads((p/'source_sha256.json').read_text()) for p in trials];configs=[(p/'lidar_config.yaml').read_bytes() for p in trials]
 libs=[json.loads((p/'trial.json').read_text())['detector_library_sha256'] for p in trials]
 all_source+=source;all_configs+=configs;all_libs+=libs
 groups[group]={'completed':len(trials),'expected':expected,'source_consistent':bool(source) and all(s==source[0] for s in source),
  'config_consistent':bool(configs) and len(set(configs))==1,'detector_library_consistent':bool(libs) and len(set(libs))==1}
xml=r/'pytest.xml';tests=None
if xml.exists():
 suites=ET.parse(xml).getroot();suites=[suites] if suites.tag=='testsuite' else list(suites)
 tests={k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
assessment=json.loads((r/'assessment.json').read_text())
failed={name:t['hard_failures'] for g in ('final','impaired') for name,t in assessment[g]['runs'].items() if t['hard_failures']}
acceptance_below_90=[name for g in ('final','impaired') for name,t in assessment[g]['runs'].items() if not t['acceptance_target_met']]
result={'groups':groups,'same_source_across_16':len(all_source)==16 and all(s==all_source[0] for s in all_source),
 'same_config_across_16':len(all_configs)==16 and len(set(all_configs))==1,'same_detector_across_16':len(all_libs)==16 and len(set(all_libs))==1,
 'frozen_files':len(manifest),'current_files_changed_from_snapshot':changed,'unit_tests':tests,'hard_failures':failed,
 'acceptance_below_90':acceptance_below_90,'sealed':False,'hardware_dry_run':'not_performed_no_accessible_hardware_inputs',
 'note':'Current workspace retains this explicitly experimental candidate. Failed simulation data are not a release or hardware-motion authorization.'}
if (r/'process_cleanup.json').exists(): result['process_cleanup']=json.loads((r/'process_cleanup.json').read_text())
if (r/'doc_links.log').exists():
 import re
 text=(r/'doc_links.log').read_text();m=re.search(r'links_checked (\d+) missing (\d+)',text)
 if m:result['documentation_links']={'checked':int(m[1]),'missing':int(m[2])}
if (r/'patch_validation.json').exists():result['patch_rebuild_matches_runtime']=json.loads((r/'patch_validation.json').read_text())['all_match']
(r/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2))
