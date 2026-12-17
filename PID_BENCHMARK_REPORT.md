# PD & PID Benchmark Report — Round 6

Branch: `feat/round-06-controller-bench` · Source: `CONTROLLER_BENCHMARK_RESULTS.csv` · Note: **Simulation-only surrogate; no real-machine claim.**

## 1. Formulation & Fixed Gains
- **PD** (`CyclePD`): `kp = 0.8, kd = 0.8`, memoryless, nominal empty-bucket feedforward `G_2(q, 0)`.
- **PID** (`CyclePID`, `6447c4d`): `kp = 0.8, ki = 0.25, kd = 0.8, i_limit = 0.5, dt = 0.05 s`, clamped integrator with conditional anti-windup via `applied()`.

## 2. Results Across 10 Scenarios (`f_dig = 1.50`, `T = 19.80 s`)

| Scenario | PD RMSE (mrad) | PID RMSE (mrad) | PD Peak (°) | PID Peak (°) | PD `E_ex` (kJ) | PID `E_ex` (kJ) | PD Fuel (g) | PID Fuel (g) | Strict / Dual |
|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `nom_clay` | 40.06 | 28.27 | 3.84 | 3.11 | 432.89 | 444.22 | 69.49 | 70.60 | PASS / PASS |
| `nom_sand` | 50.95 | 34.93 | 4.93 | 3.60 | 356.37 | 371.50 | 64.22 | 65.66 | PASS / PASS |
| `nom_gravel` | 50.72 | 34.79 | 4.90 | 3.59 | 417.48 | 432.53 | 68.35 | 69.79 | PASS / PASS |
| `clay_proj_fill` | 85.82 | 56.71 | 8.39 | 5.44 | 482.27 | 511.66 | 73.94 | 76.62 | PASS / PASS |
| `clay_beta_0p8` | 32.26 | 23.64 | 3.03 | 2.80 | 428.19 | 436.72 | 68.03 | 68.90 | PASS / PASS |
| `clay_vh_0p006` | 39.46 | 27.97 | 3.76 | 3.10 | 432.69 | 443.86 | 69.22 | 70.31 | PASS / PASS |
| `clay_pay_p300` | 57.62 | 39.07 | 5.59 | 3.93 | 448.93 | 466.53 | 70.89 | 72.55 | PASS / PASS |
| `clay_dist_15kNm` | 38.67 | 27.40 | 3.84 | 3.09 | 431.07 | 441.88 | 69.47 | 70.53 | PASS / PASS |
| `clay_bdf` | 40.06 | 28.27 | 3.84 | 3.11 | 432.89 | 444.22 | 69.49 | 70.59 | PASS / PASS |
| `clay_noise_s42` | *FAIL `t=6.75 s`* | *FAIL `t=6.75 s`* | — | — | — | — | — | — | **FAIL** |

- **Takeaway**: Adding clamped integral action (`PID`) reduces mean RMSE by **`−30.9%`** (`48.40 → 33.45 mrad`) and worst-case peak error by **`−35.2%`** (`8.39° → 5.44°`) over `PD`, at `+14.48 kJ` (`+3.4%`) mean exact work (because `PD` sags behind the reference under unmodeled payload gravity). Mean compute: `3.66 ms` (`PD`), `6.63 ms` (`PID`).
