# Round 5: Closing-speed activation and decoupled yaw damping

**Verdict:** Both selected configurations achieved 8/8 safe arrivals, but neither achieved a low-left-yaw crossing. The proposed combination of 8/8 safety, fast dual docking and a smooth low-yaw rear pass was not demonstrated. Each cell is one trial; these results are not statistical estimates.

| Configuration | Crossing yaw, nominal / impaired (°) | Crossing side, nominal / impaired | Safe / 8 | Dual arrival, nominal / impaired (s) | Worst cylinder gap across 8 (m) |
|---|---:|---|---:|---:|---:|
| I2_Domega_0p2 | 75.60 / 71.40 | rear / indeterminate | 8/8 | 43.93 / 34.12 | 0.302 |
| I12_combo_soft | 78.23 / 78.54 | rear / rear | 8/8 | 34.02 / 82.72 | 0.437 |
| C1_g3, historical Round 3 | see C1_ref below | see C1_ref below | 8/8 | 32.09 / 47.05 | 0.418 |

**Idea 1 — closing-speed activation:** Both I1 configurations were safe in both crossings. I1_vref025_k4_ds07 passed rear/rear, but its yaw was still 69.22°/90.70°; I1_vref025_k2 registered indeterminate/indeterminate crossing sides and 82.94°/98.06° yaw. The first drop below 0.20 m/s after attaining it occurred at y=0.080/0.093 m for k2 and y=0.090/0.117 m for k4, versus y=0.106/0.100 m for the matched historical C1_ref runs. Smaller y indicates an earlier threshold crossing on this approach; the evidence does not show a consistent early-braking improvement, and speed traces show pronounced near-stops rather than establishing smooth braking. Neither I1 configuration was selected for Part B, so its dual docking behavior is unknown.

**Idea 2 — high D_ω with low R_ω:** I2_Domega_0p2 reached dual safely in both conditions, unlike the historical R_ω=0.1 candidate's dual timeouts. Its 75.60°/71.40° crossing yaw and rear/indeterminate sides do not demonstrate suppression of the nose-whip or a reliable rear pass. I2_Domega_0p6 had even larger mean yaw, 131.65°, and was not selected for cross-scene testing. The baseline C1_ref crossing yaw was 75.34°/179.89° with rear/front side classifications; its impaired run is a different historical realization, so improvements should not be treated as deterministic.

**Synergy:** I12_combo_soft classified rear/rear and reached all eight goals safely, with worst cylinder clearance 0.437 m, but crossing yaw remained about 78° and impaired dual docking took 82.72 s. I12_combo_strong was safe in both crossings but was not selected for dual testing. Neither establishes the requested combined outcome.

For a conservative viewing baseline, recommend the previously validated **C1_g3**: `goal_weight=3.0`, `slack_weight=5000.0`, `risk.weight=2.0`, `loss.v_ref=1.0`, `loss.kappa=1.0`, `loss.d_safe=0.5`, `control_diagonal=[0.1, 0.001]`, and `change_diagonal=[0.2, 0.002]`. It retains the unresolved crossing nose-whip; it is not a solution to the combined objective. Use the existing read-only isolated root:

```bash
export SA_VIEW_MPC_ROOT="/home/changes/Research/SA_SRM_MPC/results/81_weight_tuning_r3_cross_scene/mpc_roots/C1_g3"
```

To inspect the new rear/rear candidate with its slow impaired dual convergence, use `export SA_VIEW_MPC_ROOT="/home/changes/Research/SA_SRM_MPC/results/84_closing_speed_and_yaw_damping/mpc_roots/I12_combo_soft"`.

All six candidates satisfied the predeclared crossing screen: 2/2 safe, worst cylinder gap ≥0.35 m, mean raw SLSQP success ≥0.98 and mean arrival ≤26 s. Ranking by mean yaw, then deviation, clearance and arrival selected I2_Domega_0p2 and the best qualifying different family, I12_combo_soft. The complete metrics and historical 8-cell comparison are in the CSVs. Yaw and lateral deviation use the Round 4 window from first request until y exceeds 1.2 m or control ends; side and CPA classifications refer to different instants. See `verification.json` for all 24 encounter audits, the four eight-second holds, RTF, images, process cleanup and tracked-diff identity.
