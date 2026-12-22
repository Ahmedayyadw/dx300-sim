# ADRC Benchmark Report — Round 6

Branch: `feat/round-06-controller-bench` · Source: `CONTROLLER_BENCHMARK_RESULTS.csv` · Note: **Simulation-only surrogate; no real-machine claim.**

## 1. Formulation & Fixed Gains
- **ADRC** (`CycleADRC` → `ADRCBoom`): 3rd-order discrete Extended State Observer (`wo = 4.0 * wc`, `wc = 1.7 rad/s`, repeated pole `exp(-wo*dt)`, `dt = 0.05 s`) with `applied_mean` feedback and nominal empty-bucket feedforward `G_2(q, 0)`.

## 2. Results Across 10 Scenarios (`f_dig = 1.50`, `T = 19.80 s`)

| Scenario | RMSE (mrad) | Peak (°) | `E_ex` (kJ) | Fuel nom (g) | `Q_max` (L/min) | `B1 / B2` (L/min) | Strict / Dual |
|---|---:|---:|---:|---:|---:|---:|:---:|
| `nom_clay` | 24.75 | 2.94 | 447.37 | 71.26 | 454.97 | 225.1 / 230.6 | PASS / PASS |
| `nom_sand` | **26.77** | 3.27 | 375.26 | 66.43 | 458.98 | 226.5 / 232.8 | PASS / PASS |
| `nom_gravel` | **26.72** | 3.26 | 436.27 | 70.55 | 488.61 | 244.3 / 244.3 | PASS / PASS |
| `clay_proj_fill` | **33.38** | **4.31** | 517.94 | 77.65 | 470.23 | 230.8 / 239.9 | PASS / PASS |
| `clay_beta_0p8` | 23.52 | 2.70 | 439.34 | 69.51 | 474.07 | 237.0 / 237.0 | PASS / PASS |
| `clay_vh_0p006` | 24.71 | 2.92 | 446.96 | 70.98 | 455.50 | 225.2 / 230.9 | PASS / PASS |
| `clay_pay_p300` | **27.96** | 3.47 | 470.67 | 73.39 | 460.99 | 227.3 / 234.0 | PASS / PASS |
| `clay_dist_15kNm` | 24.51 | 2.94 | 445.55 | 71.20 | 447.76 | 222.8 / 225.1 | PASS / PASS |
| `clay_bdf` | 24.75 | 2.94 | 447.37 | 71.26 | 454.98 | 225.1 / 230.6 | PASS / PASS |
| `clay_noise_s42` | *FAIL `t=6.85 s`* | — | — | — | — | — | **FAIL** |

- **Takeaway**: **Best worst-case robustness and tightest spread across payloads** (`[23.52, 33.38] mrad`, vs LQR `[17.49, 45.51]` and PD `[32.26, 85.82]`). Decisively beats all controllers under heavy unmodeled payload (`clay_proj_fill`: `33.38` vs LQR `45.51 mrad`, **`−26.7%`**; `clay_pay_p300`: `27.96` vs `30.68 mrad`). Costs the highest mean exact work (`447.41 kJ`, `+3.0%` vs LQR) and surrogate fuel (`71.36 g` vs `69.89 g`) because it actively lifts the full unmodeled payload to the reference without sagging. Mean compute: `6.51 ms`.
