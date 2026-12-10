"""Summarize saved zero-motion trials; interpolated sample quantiles."""
import collections
import hashlib
import json
from pathlib import Path
import statistics


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/r1_lease_investigation_20261114'


def stats(values):
    values = sorted(values)
    def quantile(q):
        pos = (len(values) - 1) * q
        idx = int(pos)
        return values[idx] * (1 - pos + idx) + values[min(idx + 1, len(values) - 1)] * (pos - idx)
    return dict(n=len(values), mean_ms=statistics.mean(values) * 1000,
                p95_ms=quantile(.95) * 1000, p99_ms=quantile(.99) * 1000,
                over_100ms=sum(v > .1 for v in values))


def main():
    result = {}
    for name in ('final_dry_run_events.jsonl', 'crash_boundary_events.jsonl',
                 'final_shadow_events.jsonl', 'shadow_fault_events.jsonl', 'odom_fault_events.jsonl'):
        rows = [json.loads(s) for s in (OUT / name).read_text().splitlines()]
        sequence = [r['event_seq'] for r in rows if 'event_seq' in r]
        received = [r for r in rows if r.get('event') == 'receive' and r.get('published_steady', 0) > 0]
        delay = [r['steady'] - r['published_steady'] for r in received
                 if 0 <= r['steady'] - r['published_steady'] < 1]
        expires = [dict(sim=r['sim'], deadline=r['expires'], lead_ms=(r['expires'] - r['sim']) * 1000,
                        joint_accepted=r['zero_joint_targets_accepted']) for r in rows
                   if r.get('event') == 'boundary_transition' and r.get('reason') == 'expired']
        result[name] = dict(event_gaps=sum(b != a + 1 for a, b in zip(sequence, sequence[1:])),
                            result=[r for r in rows if 'result' in r], expiry=expires,
                            receive_reasons=dict(collections.Counter(r['reason'] for r in received)),
                            transport=stats(delay) if delay else None)
    rows = [json.loads(s) for s in (OUT / 'final_shadow_controller_trace.jsonl').read_text().splitlines()]
    rows = [r for r in rows if r.get('event') == 'result']
    result['controller'] = dict(accepted=sum(r['accepted'] for r in rows), count=len(rows),
                                solve=stats([r['elapsed'] for r in rows]),
                                end_to_end=stats([r['end_to_end'] for r in rows]),
                                rejections=dict(collections.Counter(r['reason'] for r in rows if not r['accepted'])))
    base = json.loads((ROOT / 'results/stage1_r1_optimization_20261114/candidate/original_preservation.json').read_text())
    result['original_hashes_match'] = {
        name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == value['baseline']
        for name, value in base.items()}
    (OUT / 'final_metrics.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
