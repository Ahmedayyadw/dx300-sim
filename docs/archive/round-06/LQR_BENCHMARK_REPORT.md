# LQR Benchmark Report — Round 6

Branch: `feat/round-06-controller-bench` · Source: `CONTROLLER_BENCHMARK_RESULTS.csv` · Note: **Simulation-only surrogate; no real-machine claim.**

## 1. Formulation & Fixed Gains
- **LQR** (`CycleLQR` → `LQRBoom`): discrete-time Riccati gain for `Q = diag(3.0, 1.0), R = 1.0, dt = 0.05 s`, paired with nominal empty-bucket feedforward `G_2(q, 0)`.

## 2. Results Across 10 Scenarios (`f_dig = 1.50`, `T = 19.80 s`)

| Scenario | RMSE (mrad) | Peak (°) | `E_ex` (kJ) | Fuel nom (g) | `Q_max` (L/min) | `B1 / B2` (L/min) | Strict / Dual |
|---|---:|---:|---:|---:|---:|---:|:---:|
| `nom_clay` | **21.49** | **2.04** | 436.50 | 70.01 | 440.01 | 220.0 / 220.0 | PASS / PASS |
| `nom_sand` | 27.19 | **2.61** | 361.73 | 64.91 | 424.18 | 214.4 / 215.0 | PASS / PASS |
| `nom_gravel` | 27.07 | **2.59** | 422.80 | 69.04 | 488.61 | 244.3 / 244.3 | PASS / PASS |
| `clay_proj_fill` | 45.51 | 4.41 | 494.10 | 75.28 | 431.38 | 215.7 / 215.7 | PASS / PASS |
| `clay_beta_0p8` | **17.49** | **1.62** | 430.58 | 68.40 | 474.07 | 237.0 / 237.0 | PASS / PASS |
| `clay_vh_0p006` | **21.19** | **1.99** | 436.25 | 69.72 | 442.17 | 221.1 / 221.1 | PASS / PASS |
| `clay_pay_p300` | 30.68 | **2.95** | 455.42 | 71.72 | 440.01 | 220.0 / 220.0 | PASS / PASS |
| `clay_dist_15kNm` | **20.72** | **2.04** | 434.49 | 69.95 | 440.01 | 220.0 / 234.2 | PASS / PASS |
| `clay_bdf` | **21.49** | **2.04** | 436.50 | 70.00 | 440.01 | 220.0 / 220.0 | PASS / PASS |
| `clay_noise_s42` | *FAIL `t=6.20 s`* | — | — | — | — | — | **FAIL** |

- **Takeaway**: **Best overall nominal tracking and Pareto efficiency.** Lowest mean RMSE across the 9 passing scenarios (`25.87 mrad`, range `[17.49, 45.51]`), lowest mean peak error (`2.48°`), and only `+5.06 kJ` (`+1.2%`) mean work above lagging `PD` (`434.26` vs `429.20 kJ`). Fastest compute (`3.64 ms`). Because `LQR` has no integral/ESO disturbance state, it loses to `ADRC` under heavy unmodeled payload (`clay_proj_fill`: `45.51` vs `33.38 mrad`).
