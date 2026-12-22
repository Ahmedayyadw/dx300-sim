# Controller Robustness Report — Round 6 (WP06)

![Robustness summary](../../../plots/ctrl_robustness_summary.png)

## 1. Aggregate Pass Rates & Uncertainty Intervals (9 Passing Scenarios)

| Controller | Strict Pass | Dual Pass | RMSE mean `[min, max]` (mrad) | Peak err mean `(max)` (°) | Worst-case RMSE scenario |
|---|:---:|:---:|---|---|---|
| **PD** | 9/10 | 9/10 | `48.40 [32.26, 85.82]` | `4.68 (8.39)` | `clay_proj_fill` (`~1419 kg`) |
| **PID** | 9/10 | 9/10 | `33.45 [23.64, 56.71]` | `3.53 (5.44)` | `clay_proj_fill` |
| **LQR** | 9/10 | 9/10 | **`25.87 [17.49, 45.51]`** | **`2.48 (4.41)`** | `clay_proj_fill` |
| **ADRC** | 9/10 | 9/10 | `26.34 [23.52, 33.38]` | `3.19 (4.31)` | `clay_proj_fill` |

## 2. Key Robustness Findings
1. **Unmodeled payload dominates sensitivity**: Going from `nom_clay` (`648 kg`) to `clay_proj_fill` (`~1419 kg`) degrades RMSE by `+45.76 mrad` (`PD`), `+28.44` (`PID`), `+24.02` (`LQR`), and only **`+8.63 mrad` (`ADRC`)**.
2. **Hydraulic compliance (`β = 0.8 GPa`, `Vh_boom = 0.006 m³`)**: All 4 controllers remain strictly and dual-bank feasible with zero relief saturation (`0.0%`). Softer oil (`β = 0.8 GPa`) slightly raises peak flow (`440 → 474 L/min`) while leaving `B1/B2 = 237.0 ≤ 247 L/min`.
3. **Solver invariance (`Radau` vs `BDF`)**: Identical to 4 significant figures across all 4 controllers (`clay_bdf` == `nom_clay`).
4. **Unfiltered measurement noise (`clay_noise_s42`, `σ_q = 0.002 rad`, `σ_qd = 0.01 rad/s`)**: **ALL 4 controllers abort strict supply during `lift_swing`** (`LQR` @ `6.20 s`, `PD`/`PID` @ `6.75 s`, `ADRC` @ `6.85 s`). Unfiltered velocity noise multiplied by `K_ref * kd` injects `±7 kN·m` ZOH torque steps every 50 ms, exciting the stiff `~115 Hz` boom oil spring and spiking instantaneous flow/power. **Engineering conclusion**: A low-pass sensor filter (or torque rate limiter) is **mandatory** before any noisy-sensor or HIL deployment.
