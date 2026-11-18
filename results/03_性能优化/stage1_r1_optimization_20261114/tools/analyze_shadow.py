import collections,json
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[1]
def stats(a):
    a=np.asarray(a,dtype=float)
    if not len(a):return None
    return dict(count=len(a),mean_ms=float(a.mean()*1000),p95_ms=float(np.percentile(a,95)*1000),p99_ms=float(np.percentile(a,99)*1000),max_ms=float(a.max()*1000))
def analyze(name):
    folder=root/name
    rows=[json.loads(x) for x in (folder/'trace.jsonl').read_text().splitlines()]
    all_ticks=[x for x in rows if x['event']=='tick'];cut=all_ticks[0]['steady']+2
    ticks=[x for x in all_ticks if x['steady']>=cut];res=[x for x in rows if x['event']=='result' and x['steady']>=cut]
    req=[x for x in rows if x['event']=='request' and x['steady']>=cut]
    odom=[x for x in rows if x['event']=='odom_received' and x['steady']>=cut]
    valid=[x for x in res if x['worker_started'] is not None and x['worker_finished'] is not None and x['parent_received'] is not None]
    accepted=[x for x in res if x['accepted']]
    first_pub=[]
    for r in accepted:
        candidates=[t for t in ticks if t['plan_id']==r['plan_id'] and t['published_steady']>=r['steady']]
        if candidates:first_pub.append(candidates[0]['published_steady']-r['steady'])
    lengths=[b['published_steady']-a['published_steady'] for a,b in zip(ticks,ticks[1:])]
    report={'results':len(res),'accepted':len(accepted),'acceptance':len(accepted)/len(res) if res else 0,
      'late_accepted':sum(r['ros']>=r['expires'] or r['end_to_end']>.1 for r in accepted),
      'positive_candidate_ticks':sum(t['candidate_v']>.001 for t in ticks),
      'published_nonzero_ticks':sum(t['v']!=0 or t['omega']!=0 for t in ticks),
      'receipt_minus_odom_stamp_ros':stats([x['ros']-x['stamp'] for x in odom]),
      'odom_receipt_to_submit_steady':stats([x['steady']-x['state_received'] for x in req]),
      'submit_to_worker_start_steady':stats([x['worker_started']-x['submitted'] for x in valid]),
      'worker_full_steady':stats([x['worker_finished']-x['worker_started'] for x in valid]),
      'solver_steady':stats([x['elapsed'] for x in res]),
      'worker_end_to_parent_mailbox_steady':stats([x['parent_received']-x['worker_finished'] for x in valid]),
      'parent_mailbox_to_ros_receipt_steady':stats([x['steady']-x['parent_received'] for x in valid]),
      'submit_to_ros_receipt_steady':stats([x['end_to_end'] for x in res]),
      'accept_to_first_plan_tick_steady':stats(first_pub),'publish_period_steady':stats(lengths),
      'rejection_reasons':dict(collections.Counter(x['reason'] for x in res if not x['accepted']))}
    (folder/'summary.json').write_text(json.dumps(report,indent=2));return report
before=analyze('shadow_before_poll');after=analyze('shadow');guard=json.loads((root/'shadow/guard.json').read_text())
checks={'result_acceptance':after['acceptance']>=.8,'no_expired_accepted':after['late_accepted']==0,
        'shadow_zero':after['published_nonzero_ticks']==0,'forward_candidate':after['positive_candidate_ticks']>=10,
        'only_expected_publisher':guard['publishers']==['/safe_mpc_controller'],
        'process_cleanup':not guard['issues'] and not guard['remaining_processes']}
(root/'shadow'/'checks.json').write_text(json.dumps(checks,indent=2))
print(json.dumps({'before':before,'after':after,'checks':checks},indent=2))
