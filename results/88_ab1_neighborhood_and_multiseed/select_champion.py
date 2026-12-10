from pathlib import Path
import json
import statistics

P = Path(__file__).resolve().parent
rows = json.loads((P / 'trial_metrics.json').read_text())
winners = json.loads((P / 'selection.json').read_text())['winners']

candidates = []
for v in winners:
    rr = [
        r for r in rows
        if r['variant'] == v
        and r['condition'] in ('nominal', 'impaired')
    ]
    if len(rr) != 8:
        continue
    safe = sum(r['safe_arrival'] is True for r in rr)
    if safe != 8:
        continue
    worst_gap = min(r['min_circle_gap_m'] for r in rr)
    mean_arr = statistics.mean(r['arrival_s'] for r in rr)
    cr = [r for r in rr if r['scenario'] == 'crossing']
    du = [r for r in rr if r['scenario'] == 'dual']
    mean_yaw = statistics.mean(r['max_left_yaw_excursion_deg'] for r in cr)
    max_dual = max(r['arrival_s'] for r in du)
    rear_ok = all(r['cross_side'] == 'rear' or r['cpa_side'] == 'rear' for r in cr)
    candidates.append({
        'variant': v,
        'safe': safe,
        'worst_circle_gap_m': worst_gap,
        'mean_arrival_s': mean_arr,
        'mean_crossing_yaw_deg': mean_yaw,
        'max_dual_arrival_s': max_dual,
        'rear_ok': rear_ok,
    })

if not candidates:
    raise RuntimeError('No 8/8 safe winner found for Part C multi-seed verification')

# Rank champion: prefer rear_ok, yaw <= 10, max_dual <= 28, worst_circle_gap >= 0.35, then highest clearance / fastest arrival
ranked = sorted(
    candidates,
    key=lambda c: (
        0 if (c['rear_ok'] and c['mean_crossing_yaw_deg'] <= 10.0 and c['max_dual_arrival_s'] <= 28.0) else 1,
        0 if c['worst_circle_gap_m'] >= 0.35 else 1,
        -round(c['worst_circle_gap_m'], 3),
        c['mean_arrival_s'],
    ),
)
champ = ranked[0]
out = {
    'champion': champ['variant'],
    'candidates_8of8': ranked,
    'rule': 'Among 8/8 safe Part B winners, prioritize rear pass + yaw <= 10 deg + max dual <= 28 s + worst_circle_gap >= 0.35 m, then larger worst_circle_gap and faster mean arrival.',
}
(P / 'champion.json').write_text(json.dumps(out, indent=2) + '\n')
print(json.dumps(out, indent=2))
