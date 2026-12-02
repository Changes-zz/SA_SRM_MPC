"""Check actual displayed values against the accepted final-plan cost telemetry."""
from pathlib import Path
import json
import math

OUT=Path(__file__).resolve().parent
rows=[json.loads(l) for l in (OUT/'font_smoke/crossing/controller.jsonl').read_text().splitlines()]
accepted=[r for r in rows if r.get('event')=='result' and r.get('accepted') and r.get('costs')]
texts=set()
for r in accepted:
 c=r['costs']
 assert math.isclose(c['total'],sum(c[k] for k in ('goal','control','risk','slack')),rel_tol=1e-8,abs_tol=1e-8)
 texts.add('\n'.join(('MPC costs',*(f'{label}: {c[key]:.4g}' for label,key in (
  ('Goal','goal'),('Control','control'),('Risk (weighted)','risk'),('Slack','slack'),('TOTAL','total'))))))
markers=[json.loads(l) for l in (OUT/'font_marker_receipts.jsonl').read_text().splitlines()]
assert markers and accepted
for m in markers:
 assert m['action']==0 and m['text'] in texts
 assert m['font_height']==.24 and m['lifetime_s']==.4
 assert 'SRM sum' not in m['text']
receipt=dict(accepted_cost_records=len(accepted),actual_marker_messages=len(markers),
 font_height_m=.24,marker_expiry_s=.4,all_values_match_final_plans=True,
 old_srm_text_removed=True,weighted_four_term_sum_verified=True)
(OUT/'display_audit.json').write_text(json.dumps(receipt,indent=2)+'\n')
print(json.dumps(receipt))
