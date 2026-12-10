#!/usr/bin/env python3
"""Report completed cells and matched paired deltas only, without significance tests."""
from pathlib import Path
import json,csv,math
P=Path(__file__).resolve().parent
manifest=json.loads((P/'probe_manifest.json').read_text())['entries']; receipt=P/'trial_execution.jsonl'
finished={x['trial_id']:x for x in (json.loads(l) for l in receipt.read_text().splitlines())} if receipt.exists() else {}
keys=['arrived_event','safe_arrival','arrival_s','time_penalized_s','min_circle_gap_m','min_wall_gap_m','posthoc_risk_peak','posthoc_risk_integral','path_length_m','low_speed_duration_s','angular_velocity_rms_radps']
rows=[]
for c in manifest:
 if c['trial_id'] not in finished:continue
 f=P/'trials'/c['trial_id']/'posthoc_metrics.json'
 if not f.exists():continue
 m=json.loads(f.read_text());row={k:c[k] for k in ['trial_id','scenario','seed_id','group','variant']};row.update({k:m.get(k) for k in keys});row['validity_errors']=';'.join(m.get('validity',{}).get('errors',[]));rows.append(row)
if rows:
 with (P/'completed_metrics.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
lookup={(x['scenario'],x['seed_id'],x['group'],x['variant']):x for x in rows}; paired=[]
for x in rows:
 if x['variant']=='adaptive':continue
 a=lookup.get((x['scenario'],x['seed_id'],x['group'],'adaptive'))
 if not a:continue
 d={k:x[k] for k in ['scenario','seed_id','group','variant']}
 for k in keys:
  v=x[k];base=a[k]
  d[k+'_delta_vs_adaptive']=(float(v)-float(base)) if isinstance(v,(int,float)) and isinstance(base,(int,float)) and math.isfinite(v) and math.isfinite(base) else None
 paired.append(d)
if paired:
 with (P/'paired_deltas.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=paired[0]);w.writeheader();w.writerows(paired)
print(json.dumps({'frozen_cells':len(manifest),'completed_receipts':len(finished),'posthoc_rows':len(rows),'completed_pairs':len(paired)},ensure_ascii=False))
