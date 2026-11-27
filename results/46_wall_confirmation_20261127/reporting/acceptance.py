"""Diagnostic adoption split by submitted-state speed, never a release gate."""
from collections import Counter
import json,math

def split(trial):
 rows=[json.loads(l) for l in (trial/'controller.jsonl').read_text().splitlines()]
 requests={r['plan_id']:r for r in rows if r.get('event')=='request'}
 stats={name:{'accepted':0,'rejected':0,'reasons':Counter(),'fallback_reasons':Counter()} for name in ('waiting','moving','unassociated')}
 for row in rows:
  if row.get('event')!='result':continue
  req=requests.get(row.get('plan_id'));v=req.get('state',[None]*4)[3] if req else None
  key='unassociated' if not isinstance(v,(int,float)) or not math.isfinite(v) else 'waiting' if abs(v)<.05 else 'moving'
  bucket=stats[key];bucket['accepted' if row.get('accepted') else 'rejected']+=1
  if not row.get('accepted'):
   bucket['reasons'][row.get('reason','unspecified')]+=1;bucket['fallback_reasons'][row.get('fallback_reason','unspecified')]+=1
 for bucket in stats.values():
  total=bucket['accepted']+bucket['rejected'];bucket['total']=total;bucket['acceptance_fraction']=bucket['accepted']/total if total else None
  bucket['reasons']=dict(bucket['reasons']);bucket['fallback_reasons']=dict(bucket['fallback_reasons'])
 return {'basis':'request.state[3], abs(v)<0.05 m/s waiting; results without matching request reported separately','buckets':stats}
