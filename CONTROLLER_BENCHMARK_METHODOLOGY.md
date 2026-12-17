# Controller Benchmark Methodology — Round 6 (WP03–WP04)

## 1. Controller Inventory (Reused from Repository)
All four controllers act on the **boom joint** at `dt = 0.05 s` using **identical nominal empty-bucket gravity feedforward** (`nominal_control = True`, no oracle payload sensor). Swing, arm, and bucket run the model's continuous actuator position loop (`CyclePD.actuator_loop`).

| Controller | Class & Location | Formulation | Fixed Gains (No Post-Hoc Tuning) | Anti-Windup |
|---|---|---|---|---|
| **PD** | `CyclePD` (`flex8dof_cycle.py`) | `K_ref * (kp*e + kd*ed) + G_2(q, 0)` | `kp = 0.8, kd = 0.8` | None (memoryless) |
| **PID** | `CyclePID` (`flex8dof_cycle.py`, `6447c4d`) | `CyclePD` + `ki * clip(∫e dt, ±i_limit)` | `kp = 0.8, ki = 0.25, kd = 0.8, i_limit = 0.5` | Clamped + conditional unwind via `applied()` |
| **LQR** | `CycleLQR` → `LQRBoom` (`flex8dof_ctrl.py`) | Discrete LQR (`Q = diag(q_e, q_w), R = 1`) + `G_2(q, 0)` | `q_e = 3.0, q_w = 1.0, dt = 0.05` | None (memoryless) |
| **ADRC** | `CycleADRC` → `ADRCBoom` (`flex8dof_ctrl.py`) | Linear 3rd-order discrete ESO (`exp(-wo*dt)`) + PD + disturbance rejection + `G_2(q, 0)` | `wc = 1.7, wo_ratio = 4.0, dt = 0.05` | Actual `applied_mean` fed into ESO via `applied()` |

## 2. Fairness & Identical-Condition Protocol
- **Shared digging prefix**: `dig` uses the continuous stiff-boom actuator loop (`stiff_boom=("dig",)`), guaranteeing all four controllers exit `dig` into `lift_swing` at the exact same state, time, and collected payload mass.
- **Identical reference**: `f_dig = 1.50` (`T = 19.80 s`), `PARTIAL_CONFLUENCE_ROUTING`, strict pooled supply (`494 L/min`, `147 kW` net, `eta = 0.85`, `aux = 10 kW`).
- **Causal feedback**: Only `x[:8]` (plus optional Gaussian measurement noise) at `t0` is passed to `ctrl.boom()`. Exact `applied_mean` is returned after each 50 ms step.
- **Evaluation scenarios (10 scenarios × 4 controllers = 40 runs)**:
  1. `nom_clay`, `nom_sand`, `nom_gravel` — nominal 3-soil evaluation (`vertical_gate`).
  2. `clay_proj_fill` — heavy-payload alternative soil fill (`projected`, `~1419 kg`).
  3. `clay_beta_0p8` — aerated oil bulk modulus (`0.8 GPa`, `−47%`).
  4. `clay_vh_0p006` — doubled dual-boom dead volume (`0.006 m³`).
  5. `clay_pay_p300` — `+300 kg` unmodeled payload bias added after dig.
  6. `clay_dist_15kNm` — `+15 kN·m` external step disturbance on boom during `t ∈ [5.5, 6.5] s`.
  7. `clay_noise_s42` — seeded Gaussian noise (`σ_q = 0.002 rad`, `σ_qd = 0.01 rad/s`, `seed = 42`).
  8. `clay_bdf` — solver cross-check (`BDF` instead of `Radau`).
