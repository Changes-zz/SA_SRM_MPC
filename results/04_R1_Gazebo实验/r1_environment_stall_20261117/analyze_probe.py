"""Summarize independent diagnostic samples without inferring missing events."""
import json
from pathlib import Path
import sys

import numpy as np

p=Path(sys.argv[1]);rows=[json.loads(s) for s in (p/'probe.jsonl').open()]
guard=json.load((p/'experiment/summary.json').open())
health=json.load((p/'experiment/observer_health.json').open())
events=[json.loads(s) for s in (p/'experiment/boundary.jsonl').open()]
gaps=[]
for a,b in zip(rows,rows[1:]):
    wall=b['mono']-a['mono']
    if wall>=.2:
        gaps.append({'start_mono':a['mono'],'end_mono':b['mono'],'duration':wall,
                     'wall_delta':b['wall']-a['wall'],'boot_delta':b['boot']-a['boot'],
                     'cpu_delta':b['cpu_process']-a['cpu_process'],
                     'before_clock':a.get('clock'),'after_clock':b.get('clock'),
                     'before_event':a.get('event'),'after_event':b.get('event')})
intervals=np.diff([r['mono'] for r in rows])
clock=[r['clock'] for r in rows if r['clock']]
event=[r['event'] for r in rows if r['event'] and 'source' in r['event'] and r['event']['source'] is not None]
system=[r for r in rows if 'tasks' in r]
roles=sorted({x['role'] for r in system for x in r['tasks']})
result={'probe_count':len(rows),'probe_interval_p95':float(np.percentile(intervals,95)),
        'probe_interval_p99':float(np.percentile(intervals,99)),
        'probe_interval_max':float(np.max(intervals)),'probe_gaps_at_least_200ms':gaps,
        'boottime_minus_monotonic_variation':max(r['boot']-r['mono'] for r in rows)-min(r['boot']-r['mono'] for r in rows),
        'sampled_roles':roles,'last_clock':clock[-1] if clock else None,'last_boundary':event[-1] if event else None,
        'observed_boundary_source_delay_max':max((r['received']-r['source'] for r in event),default=None),
        'guard':guard,'health_last':health[-1] if health else None,
        'guard_max_loop':max((r['loop_max_s'] for r in health),default=None),
        'guard_max_spin':max((r['spin_max_s'] for r in health),default=None),
        'guard_max_reader_wall':max((r.get('reader_wall_max_s',0) for r in health),default=None),
        'guard_event_sequence_gaps':sum(b['event_seq']!=a['event_seq']+1 for a,b in zip(events,events[1:])),
        'number_boundary_events':len(events)}
(p/'probe_summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k not in ('guard','health_last')},indent=2))
