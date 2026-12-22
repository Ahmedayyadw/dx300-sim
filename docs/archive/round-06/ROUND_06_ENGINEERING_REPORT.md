# DX300 Digital Twin — Round 6 Engineering Report

Date: 18 December 2026 · Branch: `feat/round-06-controller-bench` · Worktree: `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r6`

> **Scope & Restrictions:** All results are from an **uncalibrated, numerically verified 8-DOF surrogate** (`v0.6-rc1`). **No real-machine controller performance, OEM fuel savings, battery sizing, hybrid EMS, FDD, HIL, or publication claims are made.** `EXT-1..EXT-8` remain open.

## 1. Conditional Baseline Release & Round 5 Conditions (`WP01–WP02`)
- Corrected the inverted `mouth_sweep`/`vertical_gate` payload sentence in `audits/scientific_evidence_consolidation/ENGINEERING_EVIDENCE_HANDOVER.md:13` (`239.09 kg` `mouth_sweep` vs `659.48 kg` `vertical_gate`).
- **`7e29ac5` (+ symmetric fallback fix)**: Resolved `R5-NEW-01b/c` in `dx300sim/j1_relief.integrate_chamber()` by bounding default `max_step = (t_end - t_start)/200`, adding piecewise `switch_times`, and adding symmetric fallback (`BDF`/`Radau`/`DOP853`) on unannounced step discontinuities. Round 5 adversarial suite passes **8/9** on `--runxfail` (only bare `chamber()` `strict=True` remains intentionally intact for `test_j1_relief.py:38`).
- **`4f02c1f`**: Added `PARTIAL_CONFLUENCE_ROUTING` (`boom → [0.35, 0.65]` in `lift_swing`/`swing_back`) in `dx300sim/j1_hydraulics.py` (labeled provisional/non-OEM).
- **`6447c4d`**: Added `CyclePID` (clamped integrator + conditional anti-windup via `applied()`).
- **`d1636d6`**: Added `tools/j1_ctrl_bench.py` and `tests/test_round06_ctrl_bench.py`.
- Published `BASELINE_RELEASE_MANIFEST.md` (`v0.6-rc1`).

## 2. 40-Case Controller Benchmarking Summary (`WP03–WP06`)

All 4 controllers (`PD`, `PID`, `LQR`, `ADRC`) ran with identical `f_dig = 1.50` (`19.80 s`) reference, shared stiff-boom digging prefix, nominal empty-bucket feedforward, strict pooled supply (`494 L/min`, `147 kW` net, `eta = 0.85`, `aux = 10 kW`), and `PARTIAL_CONFLUENCE_ROUTING`.

- **36/36 noiseless runs (9/10 scenarios per controller)** passed **both** strict pooled and dual-bank (`B1, B2 ≤ 247 L/min`) compliance with `0.0%` relief saturation and exact 4-digit Radau/BDF agreement.
- **`clay_noise_s42` (`σ_q = 0.002 rad, σ_qd = 0.01 rad/s`, unfiltered)**: **All 4 controllers aborted** strict supply during `lift_swing` (`LQR` @ `6.20 s`, `PD`/`PID` @ `6.75 s`, `ADRC` @ `6.85 s`) due to unfiltered velocity noise exciting the `~115 Hz` boom oil spring. A low-pass sensor filter or torque rate limiter is mandatory before noisy-sensor use.

| Controller | Pass | RMSE mean `[min, max]` (mrad) | Peak err mean `(max)` (°) | Overshoot max (°) | `E_gross,ex` (kJ) | `E_neg,ex` (kJ) | Fuel nom `[opt, con]` (g) | Compute (ms) |
|---|:---:|---|---|---:|---:|---:|---|---:|
| **PD** | 9/10 | `48.40 [32.26, 85.82]` | `4.68 (8.39)` | 0.000 | 429.20 | 252.24 | `69.23 [53.97, 84.72]` | 3.66 |
| **PID** | 9/10 | `33.45 [23.64, 56.71]` | `3.53 (5.44)` | 1.026 | 443.68 | 259.89 | `70.62 [55.28, 86.10]` | 6.63 |
| **LQR** | 9/10 | **`25.87 [17.49, 45.51]`** | **`2.48 (4.41)`** | 0.000 | 434.26 | 252.94 | `69.89 [54.62, 85.36]` | **3.64** |
| **ADRC** | 9/10 | `26.34 [23.52, 33.38]` | `3.19 (4.31)` | 1.679 | 447.41 | 264.79 | `71.36 [56.02, 86.83]` | 6.51 |

- **Key conclusions**:
  1. **LQR** is the best overall nominal and Pareto controller (`25.87 mrad` mean RMSE, `0.000°` overshoot, only `+1.2%` work above lagging `PD`).
  2. **ADRC** is the most robust to heavy unmodeled payload (`clay_proj_fill`: `33.38` vs LQR `45.51 mrad`, **`−26.7%`**; `clay_pay_p300`: `27.96` vs `30.68 mrad`), at `+3.0%` higher exact work (`447.41` vs `434.26 kJ`) because it lifts without sagging and shows `1.68°` peak overshoot.
  3. **No fuel-saving winner can be claimed**: controller fuel differences (`±2.1 g/cycle`) are an order of magnitude smaller than powertrain surrogate uncertainty (`[54, 87] g/cycle`).

## 3. Regression Testing (`WP07`)
- Full `pytest -q -ra` suite: `303 passed, 1 failed` (`216.62s`) — the sole failure was `test_wp02_integrate_chamber_cavitation_and_recovery[BDF]` due to the Radau-only fallback check in `j1_relief.py`.
- After generalizing the fallback symmetrically to `("BDF", "Radau", "DOP853")`, re-running `tests/test_round04_closure.py`, `tests/test_round06_ctrl_bench.py`, and `tests/test_j1_relief.py` passed **`19 passed in 3.75s`** (`0` failures, `0` warnings). *(No other module imports `j1_relief.py`.)*

## 4. Deliverable Index
`BASELINE_RELEASE_MANIFEST.md`, `CONTROLLER_BENCHMARK_METHODOLOGY.md`, `PID_BENCHMARK_REPORT.md`, `LQR_BENCHMARK_REPORT.md`, `ADRC_BENCHMARK_REPORT.md`, `CONTROLLER_COMPARISON_MATRIX.csv`, `CONTROLLER_ROBUSTNESS_REPORT.md`, `CONTROLLER_ENERGY_COMPARISON.md`, `CONTROLLER_BENCHMARK_RESULTS.csv`, `REPRODUCIBILITY_GUIDE.md`, `ROUND_06_ENGINEERING_REPORT.md`, `CODEX_HANDOVER_SUMMARY.md`, `tools/j1_ctrl_bench.py`, `tools/j1_ctrl_plots.py`, `tests/test_round06_ctrl_bench.py`, `plots/ctrl_nominal_comparison.png`, `plots/ctrl_robustness_summary.png`.
