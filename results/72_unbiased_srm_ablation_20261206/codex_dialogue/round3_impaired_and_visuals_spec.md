# Round 3 (of 3) Task Specification: Unbiased Impaired Block (48 Trials) + Unified 96-Trial Stats + Advisor-Grade Figures (Exp 72)

## 1. Objective

Complete Experiment 72 (`results/72_unbiased_srm_ablation_20261206/`) to deliver a complete, honest, publication- and advisor-ready evidence package:

1. **Execute the Matching Unbiased Impaired Block (48 trials)**:
   Run the already-frozen `72/ablation_manifest_impaired.json` (`seed_id ∈ {0, 1, 2, 3}` × `{crossing, dual, mixed}` × `{adaptive, theta0, theta5, no_srm}` = **12 paired cells × 4 variants = 48 serial Gazebo trials**, `noise_std_m = 0.01`, `delay_sim_s = 0.05`) using the existing verified `run_ablation_72.py` — ZERO selective retries, ZERO modifications to mainline or `71/experiment_src`.
2. **Unified 96-Trial Statistical Collection (`nominal` + `impaired` + combined)**:
   Collect `impaired` metrics, run frozen `67/stats_analyze.py` separately on `impaired` (48 trials) AND pooled across `nominal + impaired` (96 trials / 24 paired cells), preserving honest paired Wilcoxon + Holm + Bootstrap 95% CI + Wilson 95% CI reporting.
3. **Generate 4 Advisor- & Paper-Ready Figures (`72/make_advisor_figures.py` → `72/figures/`)**:
   Replace noisy 10 Hz instantaneous predicted-cost plots with clear post-hoc CPA-aligned curves and decision-moment mechanism anatomy figures comparing `adaptive` (SA-SRM), `theta0`, `theta5`, and `no_srm`, plus the Exp 67/69 → Exp 71 engineering upgrade summary.
4. **Produce Unified Final Report (`72/REPORT_FINAL.md`)**:
   Synthesize the full 96-trial ablation (`nominal` + `impaired`), all statistical tables, bifurcation spotlights, embedded/linked figures, and honest discussion of strengths & limitations.

---

## 2. Context & Key Files

- Working directory: `/home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206`
- Already built & verified in Round 2 (REUSE DIRECTLY — do not rewrite):
  - `72/run_ablation_72.py`, `72/collect_72.py`, `72/check_config_72.py`, `72/env.sh`
  - `72/configs/{adaptive,theta0,theta5,no_srm}/`
  - `72/ablation_manifest_impaired.json` (already frozen, 48 entries)
  - `72/canonical_rows_nominal.json`, `72/trial_metrics_nominal.csv`, `72/paired_deltas_nominal.csv`, `72/bifurcation_spotlights_nominal.json`, `72/REPORT_NOMINAL.md`
- Reference inputs (READ-ONLY):
  - `71/paired_comparison_vs_67_69.csv`, `71/trial_metrics.csv`, `71/REPORT.md` (for Figure 1 engineering upgrade plot)
  - `67/posthoc_metrics.py`, `67/stats_analyze.py`, `67/protected_sha256.json`
  - `71/frozen_source_sha256.json`, `71/experiment_src/`
  - `sa_srm_mpc_gazebo/maps/scene1.txt` (for wall geometry in 2D spatial trajectory panel)

---

## 3. Detailed Specification

### 3.1 Execute Impaired Block (48 Serial Trials)
1. Run `check_config_72.py` first to verify hashes & configs are intact.
2. Execute `run_ablation_72.py --manifest ablation_manifest_impaired.json` in a SINGLE invocation (note: ensure the runner writes impaired receipts to `trial_execution_impaired.jsonl` and cleanup status to `cleanup_impaired.json` without overwriting `trial_execution_nominal.jsonl` or any nominal trials! Check `run_ablation_72.py` first and make a minimal clean adjustment if needed to parameterize receipt/cleanup filenames by manifest group).
3. Retain 100% of 48 trials (no selective reruns). Verify `cleanup_impaired.json` shows `0` lingering Gazebo/ROS processes.

### 3.2 Collect Impaired & Combined 96-Trial Statistics
1. Run `collect_72.py --group impaired` to generate:
   - `72/canonical_rows_impaired.json`
   - `72/trial_metrics_impaired.csv`
   - `72/paired_deltas_impaired.csv`
   - `72/bifurcation_spotlights_impaired.json`
   - `72/stats_impaired/` (via frozen `67/stats_analyze.py --baseline adaptive`)
2. Also generate combined 96-trial (24 paired cells) statistics:
   - `72/canonical_rows_all.json` (concatenation of `nominal` + `impaired`, 96 rows with unique `(config_name, scenario, group, seed_id)` keys)
   - `72/stats_all/` (via frozen `67/stats_analyze.py --rows canonical_rows_all.json --output-dir stats_all --baseline adaptive`).
   *(Note: report `nominal` (12 cells), `impaired` (12 cells), and `combined` (24 cells) clearly separated — never conflate `impaired` noise+delay with `nominal`.)*

### 3.3 Advisor- & Paper-Ready Visualization Suite (`72/make_advisor_figures.py` → `72/figures/`)
Use `matplotlib` (`Agg` backend, 300 dpi, clean publication style with readable fonts, consistent colorblind-safe palette across all figures: e.g., `adaptive`: `#1f77b4` blue, `theta0`: `#ff7f0e` orange, `theta5`: `#2ca02c` green, `no_srm`: `#d62728` red; ASCII/English labels or verified Chinese font with zero missing-glyph boxes — **prefer crisp English labels** so there are zero CJK font-fallback square artifacts!).

Generate exactly **4 figures** plus a `72/figures/figure_manifest.json` documenting every source file/trial/timestamp used:

1. **`fig1_engineering_upgrade_67_vs_71.png`** (2×2 panel summary of Exp 67/69 → Exp 71):
   - Panel A: Safe arrival rates (`67 nominal 10/14 → 71 13/14`, `69 hard impaired 1/4 → 71 3/4`) with Wilson 95% error bars.
   - Panel B: Total SLSQP `status=8` count drop across the 18 paired runs (above-floor `147 → 32`, breached `1174 → 73`, log or split bar).
   - Panel C: Paired `min_circle_gap_m` before (67/69) vs after (71) across all 18 paired seeds (highlighting the 4 fixed historical failures `crossing/03`, `dual/02`, `dual/06`, `mixed/08` and transparently marking the 2 residual upstream perception breaches `mixed/00 nominal`, `dual/02 impaired`).
   - Panel D: Paired `worker_p95_ms` before vs after with the `85 ms` real-time limit line (`18/18` below `80 ms`).

2. **`fig2_ablation_summary_96trials.png`** (2 rows × 4 columns: Row 1 = `nominal` 48 trials, Row 2 = `impaired` 48 trials):
   - Col 1: Safe arrival count & Wilson 95% CI per variant (`adaptive`, `theta0`, `theta5`, `no_srm`).
   - Col 2: `min_circle_gap_m` box + paired strip scatter (with `0.02 m` safety threshold dashed line).
   - Col 3: `posthoc_risk_integral` box + scatter.
   - Col 4: `arrival_s` (and annotate penalized/unsafe count cleanly) box + scatter, highlighting `adaptive` vs `theta5` arrival efficiency trade-off.

3. **`fig3_cpa_aligned_curves.png`** (2 rows × 3 columns: Row 1 = `nominal`, Row 2 = `impaired`, aligned to `Δt = t - t_CPA ∈ [-8.0, +4.0] s` on a uniform `0.05 s` grid using actual executed trajectories & ground-truth obstacles from `recording.jsonl` with exact `67/posthoc_metrics.py` loss/gap formulas — NO predicted cost!):
   - Col 1: Continuous nearest-cylinder surface gap `d(Δt)` (median line + IQR shaded band across all 12 paired cells, plus `0.02 m` dashed threshold).
   - Col 2: Realized post-hoc risk `L(Δt)` (median + IQR band).
   - Col 3: Executed robot linear speed `v(Δt)` (median + IQR band).
   *(Strictly exclude samples outside valid ground-truth support `<= 0.25 s`, and compute each cell's CPA cleanly per trial.)*

4. **`fig4_decision_keyframe_breakdown.png`** (2×2 mechanism anatomy figure for the advisor — select the single best **all-4-safe** bifurcation cell with largest clear separation from `bifurcation_spotlights_nominal.json` (e.g., `dual/01 nominal` or `crossing/00 nominal`), AND also generate `fig4b_decision_keyframe_impaired.png` for the best all-safe/3+-safe bifurcation cell in `impaired`!):
   - Panel A (**Top-Down Spatial Decision Snapshot**): `scene1` walls + moving obstacle ground-truth path & disc at decision moment `t_dec` (approx `1.5–2.0 s` before `adaptive`'s CPA) + full executed trajectories of all 4 variants + the 2.0 s predicted horizon fan from `controller.jsonl` at `t_dec`.
   - Panel B (**Adaptive $\theta(\tau)$ & Uncertainty $\sigma(\tau)$ across Horizon**): Plot $\theta(\tau)$ (and secondary axis $\sigma(\tau) = \theta(\tau)/10$ where unsaturated) across horizon steps $\tau = 0.1\dots 2.0\text{ s}$ from `adaptive`'s logged `theta` at `t_dec`, contrasted against constant `theta=0` and `theta=5` horizontal lines.
   - Panel C (**Spectral Weight Distribution $w_m(\theta)$ across $M=64$ Quantiles**): Plot the exact discrete exponential spectral weights `spectral_weights(theta, 64)` at the critical encounter step $\tau^*$ for `theta=0` (uniform `1/64`), `adaptive`'s actual $\theta(\tau^*)$, and `theta=5` (extreme upper tail), visually explaining *how* SA-SRM interpolates tail focus dynamically.
   - Panel D (**Encounter Realized Gap & Risk Timeline**): Zoomed `t_CPA - 6 s` to `t_CPA + 3 s` overlay of realized surface gap `d(t)` and post-hoc risk `L(t)` for all 4 variants in that exact paired cell, with vertical marker at `t_dec` and `t_CPA`.

### 3.4 Unified Final Report (`72/REPORT_FINAL.md`)
Write a clear, concise, deeply honest final report covering:
1. Executive summary of the 96-trial unbiased ablation (`nominal` 48 + `impaired` 48) and integrity audit (230 protected hashes, 71 source hashes, 96/96 valid traces, 0 orphaned processes).
2. Summary tables for `nominal`, `impaired`, and `combined` (overall + per-scenario) AND paired statistical comparisons against `adaptive` (median/mean delta, Bootstrap 95% CI, Wilcoxon p, Holm p, win/tie/loss).
3. Complete list of every unsafe/timeout trial across all 96 runs (zero omissions!).
4. Concise guide to the 4 advisor figures (`figures/fig1..fig4b`) with exact key takeaways and honest boundaries (e.g., `impaired` combines noise + delay; `n=12` per condition limits Holm-corrected power; two upstream perception edge cases remain documented separately from SRM).

---

## 4. Constraints & Non-Goals

- **HARD ISOLATION**: Write ONLY inside `/home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206/`. Zero changes to mainline, `results/67*..71*`, or any task-spec formula.
- **QUOTA EFFICIENCY**: Execute all 48 impaired trials in ONE `run_ablation_72.py` command; keep scripts clean and direct without unnecessary rework loops.
- **NO FONT GLYPH BUGS**: Use clean English labels in all matplotlib figures and verify every PNG is non-empty, high-res (`>= 1200 px` wide), and renders cleanly with zero matplotlib warnings.
- **SCIENTIFIC HONESTY**: Never cherry-pick, never selectively rerun failed trials, never overstate non-significant p-values.

---

## 5. Verification Commands

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash

cd /home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206
source env.sh
python3 check_config_72.py
python3 run_ablation_72.py --manifest ablation_manifest_impaired.json
python3 collect_72.py --group impaired
python3 collect_72.py --group all
python3 make_advisor_figures.py
git -C /home/changes/Research/SA_SRM_MPC status -s
```

---

## 6. Acceptance Criteria

1. All **48/48** impaired trials complete serially with valid traces/truth/posthoc outputs, zero orphaned processes, and all 230 protected mainline + 76 Exp 71 source hashes verified unchanged.
2. Frozen `67/stats_analyze.py` produces complete paired statistical summaries for `impaired` (48 trials) and `all` (96 trials).
3. All **5 PNG figures** (`fig1_engineering_upgrade_67_vs_71.png`, `fig2_ablation_summary_96trials.png`, `fig3_cpa_aligned_curves.png`, `fig4_decision_keyframe_breakdown.png`, `fig4b_decision_keyframe_impaired.png`) + `figure_manifest.json` exist in `72/figures/`, regenerate cleanly with exit code 0, and use strictly executed post-hoc metrics (never noisy predicted costs).
4. `72/REPORT_FINAL.md` gives a complete, honest, advisor-ready synthesis of all 96 trials and figures.
