from pathlib import Path
import csv
import json
import math
import statistics

P = Path(__file__).resolve().parent
rows = json.loads((P / 'trial_metrics.json').read_text())
names = [e['variant'] for e in json.loads((P / 'preflight.json').read_text())]

def calc(rr, k, fn=statistics.mean):
    v = [r.get(k) for r in rr]
    return fn(v) if v and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v) else None

summ = []
for name in names:
    rr = [
        r for r in rows
        if r['variant'] == name
        and (
            (r['scenario'] == 'crossing' and r['condition'] in ('nominal', 'impaired'))
            or (r['scenario'] == 'dual' and r['condition'] == 'nominal')
        )
    ]
    cr = [r for r in rr if r['scenario'] == 'crossing']
    du = [r for r in rr if r['scenario'] == 'dual']
    d = {
        'variant': name,
        'runs': len(rr),
        'safe_count': sum(r['safe_arrival'] is True for r in rr),
        'worst_circle_gap_m': calc(rr, 'min_circle_gap_m', min),
        'mean_raw_slsqp_success_fraction': calc(rr, 'raw_slsqp_success_fraction'),
        'mean_crossing_arrival_s': calc(cr, 'arrival_s'),
        'dual_nominal_arrival_s': calc(du, 'arrival_s'),
        'mean_crossing_left_yaw_deg': calc(cr, 'max_left_yaw_excursion_deg'),
        'mean_crossing_left_deviation_m': calc(cr, 'max_left_deviation_m'),
        'mean_crossing_min_speed_mps': calc(cr, 'min_speed_before_cross_mps'),
        'mean_crossing_first_decel_y_m': calc(cr, 'first_decel_y_m'),
        'mean_worker_p95_ms': calc(rr, 'worker_p95_ms'),
        'worst_wall_gap_m': calc(rr, 'min_wall_gap_m', min),
        'crossing_sides': ';'.join(str(r['cross_side']) for r in cr),
        'cpa_sides': ';'.join(str(r['cpa_side']) for r in cr),
    }
    d['eligible'] = bool(
        len(rr) == 3 and len(cr) == 2 and len(du) == 1
        and d['safe_count'] == 3
        and d['worst_circle_gap_m'] is not None and d['worst_circle_gap_m'] >= 0.30
        and d['mean_raw_slsqp_success_fraction'] is not None and d['mean_raw_slsqp_success_fraction'] >= 0.95
        and d['mean_crossing_arrival_s'] is not None and d['mean_crossing_arrival_s'] <= 22.0
        and d['dual_nominal_arrival_s'] is not None and d['dual_nominal_arrival_s'] <= 30.0
        and d['mean_crossing_left_yaw_deg'] is not None and d['mean_crossing_left_yaw_deg'] <= 12.0
        and all(r['cross_side'] == 'rear' or r['cpa_side'] == 'rear' for r in cr)
    )
    summ.append(d)

with (P / 'part_a_summary.csv').open('w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(summ[0]))
    w.writeheader()
    w.writerows(summ)

complete = all(d['runs'] == 3 for d in summ) and len(summ) == 6
if not complete:
    raise RuntimeError('Part A incomplete')

# Select up to 3 winners for Part B 8/8 validation:
# Always keep N0_AB1_anchor (if safe 3/3) for matched-session comparison,
# plus top 2 challengers ranked by: (gap >= 0.35), (-worst_circle_gap_m), mean_crossing_left_yaw_deg, dual_nominal_arrival_s
eligible_challengers = [d for d in summ if d['eligible'] and d['variant'] != 'N0_AB1_anchor']
if not eligible_challengers:
    eligible_challengers = [
        d for d in summ
        if d['safe_count'] == 3 and d['variant'] != 'N0_AB1_anchor'
        and d['worst_circle_gap_m'] is not None and d['dual_nominal_arrival_s'] is not None
    ]
ranked = sorted(
    eligible_challengers,
    key=lambda d: (
        0 if (d['worst_circle_gap_m'] is not None and d['worst_circle_gap_m'] >= 0.35) else 1,
        round(-(d['worst_circle_gap_m'] or 0.0), 3),
        d['mean_crossing_left_yaw_deg'] or 999.0,
        d['dual_nominal_arrival_s'] or 999.0,
    ),
)
winners = []
anchor = next((d for d in summ if d['variant'] == 'N0_AB1_anchor' and d['safe_count'] == 3), None)
if anchor:
    winners.append(anchor['variant'])
for d in ranked[:2]:
    winners.append(d['variant'])

selection = {
    'part_a_complete': complete,
    'winners': winners,
    'eligible_candidates': [d['variant'] for d in summ if d['eligible']],
    'rule': 'Include matched N0_AB1_anchor (if 3/3 safe) plus top 2 challengers prioritizing worst_circle_gap_m >= 0.35, higher clearance, low crossing yaw <= 12 deg, and dual nominal <= 30 s.',
}
(P / 'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
print(json.dumps(selection, indent=2))
