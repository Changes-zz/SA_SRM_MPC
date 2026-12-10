"""Reproducible covariance-only design checks against the frozen KF/SRM.

This is not a closed-loop trial and does not claim tracker or Gazebo validation.
"""
import json
import sys
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
sys.path.insert(0, str(ROOT))
from prediction.kalman_filter import KalmanFilter, acceleration_process_covariance
from risk.adaptive_theta import adaptive_theta


def profile(measurement_std, blackout_start=45, blackout_steps=15):
    dt = .1
    kf = KalmanFilter([0., 0., 0., 0.], np.diag([.25, .25, 1., 1.]),
                      acceleration_process_covariance(dt, .4),
                      np.eye(2) * measurement_std**2, dt)
    rows = []
    for k in range(100):
        if k:
            kf.predict()
        observed = not blackout_start <= k < blackout_start + blackout_steps
        if observed:
            kf.update([0., 0.])
        p = kf.cov
        theta = []
        sigma = []
        for _ in range(20):
            p = kf.A @ p @ kf.A.T + kf.Q
            s = float(np.sqrt(np.linalg.eigvalsh(p[:2, :2])[-1]))
            sigma.append(s)
            theta.append(float(adaptive_theta(s)))
        rows.append(dict(t=round(k*dt, 3), observed=observed,
                         sigma_first=sigma[0], sigma_terminal=sigma[-1],
                         theta_first=theta[0], theta_terminal=theta[-1]))
    return rows


def main():
    profiles = {"specified_1_5s": profile(.05),
                "lidar_0_5s": profile(.1, 45, 5)}
    summaries = {}
    for label, rows in profiles.items():
        before = rows[44]
        coast = rows[45: next(i for i in range(45, len(rows)) if rows[i]['observed'])]
        after = rows[45+len(coast)]
        summaries[label] = {"before": before, "end_coast": coast[-1], "recapture": after,
                            "coast_delta_first": coast[-1]['theta_first']-before['theta_first'],
                            "coast_delta_terminal": coast[-1]['theta_terminal']-before['theta_terminal']}
    rng = np.random.default_rng(0)
    filters = [KalmanFilter([0., 0., 0., 0.], np.diag([.25, .25, 1., 1.]),
                            acceleration_process_covariance(.1, .4), np.eye(2)*std**2, .1)
               for std in (.02, .14)]
    contrasts = []
    for k in range(250):
        dropout = rng.random() < .4
        values = []
        for index, kf in enumerate(filters):
            if k:
                kf.predict()
            if index == 0 or not dropout:
                kf.update([0., 0.])
            p = kf.cov
            theta = []
            for _ in range(20):
                p = kf.A @ p @ kf.A.T + kf.Q
                theta.append(float(adaptive_theta(np.sqrt(np.linalg.eigvalsh(p[:2, :2])[-1]))))
            values.append(theta)
        if k >= 50:
            contrasts.append(np.array(values[1])-np.array(values[0]))
    contrasts = np.asarray(contrasts)
    summaries['heterogeneous_seed0'] = {'measurement_std_A': .02, 'measurement_std_B': .14,
                                      'dropout_probability_B': .4,
                                      'median_theta_B_minus_A_first': float(np.median(contrasts[:, 0])),
                                      'median_theta_B_minus_A_terminal': float(np.median(contrasts[:, -1])),
                                      'fraction_positive_first': float(np.mean(contrasts[:, 0] > 0)),
                                      'fraction_positive_terminal': float(np.mean(contrasts[:, -1] > 0))}
    result = {"baseline": "0841bbeb49f18f0a405f744d948e733063c74faf",
              "q_acc_interpretation": "0.4 m/s^2 per-step acceleration standard deviation",
              "dt_s": .1, "horizon_steps": 20, "summaries": summaries, "profiles": profiles,
              "caveat": "Covariance-only preflight; initial convergence period is excluded from transition comparison."}
    (OUT/'preflight_kf.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(summaries, indent=2))


if __name__ == '__main__':
    main()
