#!/usr/bin/env python3
"""Aggregate recorded wall suites with explicit gates and occlusion bookkeeping."""
import argparse
from collections import Counter
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text())


def response(trial, summary):
    timeline = read(trial/'occlusion_timeline.json')
    limits = summary['speed_limit_events']
    out = []
    for transition in summary['wall_visibility_transitions']:
        if not transition['visible']: continue
        stamp = transition['stamp']
        capture = next((r['stamp'] for r in timeline if r['stamp'] >= stamp and r['matched'] and r['status']=='active'), None)
        previous = [r for r in limits if r['ros'] <= stamp]
        base = not previous or previous[-1]['target_limit'] >= .4-1e-9
        recovered = stamp if base else next((r['ros'] for r in limits if r['ros'] >= stamp and r['target_limit'] >= .4-1e-9), None)
        is_reappearance=any(r['stamp']<stamp and r['wall_visible'] for r in timeline)
        prior_active=any(r['stamp']<stamp and r['matched'] and r['status']=='active' for r in timeline)
        out.append({'is_reappearance':is_reappearance,'had_prior_active':prior_active,'wall_reappearance_stamp':stamp,'active_latency_s':None if capture is None else capture-stamp,
                    'cap_already_base':base,'cap_recovery_latency_s':None if recovered is None else recovered-stamp})
    return out


def audit(trial, summary):
    counts = Counter()
    scenes = []
    for line in (trial/'recording.jsonl').read_text().splitlines():
        row = json.loads(line)
        if row.get('type') != 'scene': continue
        scenes.append(row)
        counts['lost_aged_out'] += len(row.get('lost_aged_out_ids',[]))
        counts['lost_reconciled'] += len(row.get('lost_reconciled_ids',[]))
    responses = response(trial,summary) if summary['scenario']=='occlusion' else []
    failures, notes = [], []
    if not summary['goal_reached']: failures.append('arrival')
    gaps = summary['dynamic_gap_estimate_m']
    if not gaps or any(g is None or g < .02 for g in gaps.values()): failures.append('dynamic_clearance')
    if summary['minimum_wall_gap_estimate_m'] is None or summary['minimum_wall_gap_estimate_m'] < .02: failures.append('wall_clearance')
    if summary['acceptance_fraction'] is None or summary['acceptance_fraction'] < .95: failures.append('acceptance_below_95')
    if summary['solve_p95_s'] is None or summary['solve_p95_s'] > .15: failures.append('p95_budget')
    for key in ('static_capacity_omitted','dynamic_capacity_omitted','unmatched_dynamic_samples','visible_raw_split'):
        if summary['perception_counts'].get(key,0): failures.append(key)
    if summary['matched_nees_95_coverage'] is None or summary['matched_nees_95_coverage'] < .9: failures.append('matched_nees_coverage')
    if responses:
        if not any(r['is_reappearance'] and r['had_prior_active'] for r in responses):
            failures.append('no_reappearance_after_prior_active_track')
        last = responses[-1]
        if last['active_latency_s'] is None or last['active_latency_s'] > 1.: failures.append('last_reappearance_capture')
        if last['cap_recovery_latency_s'] is None or last['cap_recovery_latency_s'] > 1.: failures.append('last_reappearance_cap')
        if last['cap_already_base']: notes.append('cap_was_already_base_before_last_reappearance')
    elif summary['scenario']=='occlusion': failures.append('missing_real_wall_reappearance')
    transport = None
    impairment = read(trial/'trial.json').get('scan_impairment',{})
    if impairment.get('noise_std_m',0.) or impairment.get('delay_sim_s',0.):
        for line in (trial/'launch.log').read_text().splitlines():
            if 'SCAN_IMPAIRMENT ' in line:
                try: transport=json.loads(line.split('SCAN_IMPAIRMENT ',1)[1])
                except ValueError: pass
        if transport is None or transport.get('published',0)<50 or transport.get('dropped',0):
            failures.append('noise_transport_unverified')
    return {'scan_transport':transport, 'gates_passed':not failures,'failed_gates':failures,'notes':notes,
            'occlusion_responses':responses,'lost_counts':dict(counts)}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);args=p.parse_args()
    result={}
    for group in ('final','impaired','restored'):
        runs={}
        for trial in sorted((args.directory/group).glob('*')):
            if not (trial/'summary.json').exists():continue
            s=read(trial/'summary.json');runs[trial.name]={'summary':s,**audit(trial,s)}
        hashes=[read(args.directory/group/name/'source_sha256.json') for name in runs]
        configs=[(args.directory/group/name/'lidar_config.yaml').read_bytes() for name in runs]
        libraries=[read(args.directory/group/name/'trial.json')['detector_library_sha256'] for name in runs]
        scenes=('occlusion',) if group=='restored' else ('crossing','dual','mixed','occlusion')
        expected={f'{scene}_{i:02d}' for scene in scenes
                  for i in range(1,2 if group=='impaired' else 4)}
        result[group]={'runs':runs,'count':len(runs), 'complete':set(runs)==expected,
            'source_consistent':bool(hashes) and all(h==hashes[0] for h in hashes),
            'config_consistent':bool(configs) and all(c==configs[0] for c in configs),
            'detector_consistent':bool(libraries) and len(set(libraries))==1,
            'passed':set(runs)==expected and all(r['gates_passed'] for r in runs.values())}
    shadow_path=args.directory/'restored_occlusion_shadow'
    if (shadow_path/'summary.json').exists():
        summary=read(shadow_path/'summary.json');shadow=audit(shadow_path,summary)
        repeated=[r for r in shadow['occlusion_responses'] if r['is_reappearance'] and r['had_prior_active']]
        shadow['summary']=summary;shadow['shadow_has_no_goal_requirement']=True
        shadow['failed_gates']=[x for x in shadow['failed_gates'] if x!='arrival']
        shadow['repeated_reappearances']=len(repeated)
        latencies=[r['active_latency_s'] for r in repeated if r['active_latency_s'] is not None]
        shadow['maximum_active_latency_s']=max(latencies) if latencies else None
        if len(repeated)<2:shadow['failed_gates'].append('insufficient_reappearances')
        if any(r['active_latency_s'] is None or r['active_latency_s']>1.+1e-9 for r in repeated):
            shadow['failed_gates'].append('repeated_reappearance_capture_above_1s')
        shadow['gates_passed']=not shadow['failed_gates']
        (args.directory/'occlusion_shadow_assessment.json').write_text(json.dumps(shadow,indent=2)+'\n')
    (args.directory/'assessment.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({g:{k:v for k,v in x.items() if k!='runs'} for g,x in result.items()},indent=2))


if __name__=='__main__':main()
