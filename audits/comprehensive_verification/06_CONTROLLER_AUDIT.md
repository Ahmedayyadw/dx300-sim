# Workstream 06 — Advanced Control Engineering Comprehensive Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Workstream:** 06 — Advanced Control Engineering (Control Theory, Estimation & Reinforcement Learning)  
**Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Prior Audit Baseline:** `199421d` (with 7 Codex commits `38d7373..70163d6` independently verified against `docs/j1_resolution.md`)  
**Audit Method:** Source inspection across `dx300sim/`, `tools/`, `configs/`, `rl/`, and `tests/`; pytest regression execution; and independent control-theoretic linearization, Gramian/PBH/Nyquist stability analysis, and parallel multi-condition closed-loop benchmarking via `.venv/bin/python` (read-only against all repo source/config/result files).

---

## 1. Executive Summary & Audited Repository State

### 1.1 Overall Control-Engineering Verdict

The repository implements a diverse set of boom-axis controllers — **Economical PD** (+ optional gravity feedforward / payload estimator), **Discrete LQR** (`LQRBoom` / `CycleLQR`), **Linear ADRC** (`ADRCBoom` / `CycleADRC`), **Inverse-Dynamics Feedforward** (`ComputedBoom`, labeled CT-1), **Behavioral Cloning (BC)**, and **Plain / Residual Soft Actor-Critic (SAC)** — coupled to a 16-state (8-DOF) flexible-joint upper-body excavator model (`dx300sim/flex8dof.py`).

Codex commits `38d7373..70163d6` fixed several genuine software/control defects (notably discrete-time ESO pole placement `CTL-002`, relief-clipping feedback into ADRC `CTL-001`, removal of friction double-subtraction in the payload estimator `CTL-004`, causal backward-difference acceleration in CT `CTL-006`, shared-dig prefix accounting `RL-002`, and deterministic CPU resume in `j1_protocol.py` `RL-006`).

**However, independent control-theoretic verification and live execution on `70163d6` expose critical unresolved defects that invalidate current benchmark rankings, break the L27 RL protocol eligibility gate, and leave significant stability/robustness vulnerabilities:**

1. **P0 — `nominal_control=True` Inverts L26 Controller Rankings, Invalidates Committed J1 CSVs, and Makes L27 Protocol Eligibility Mathematically Unsatisfiable:** Commit `b4a96d5` switched `tools/j1_energy.py:64` and `dx300sim/j1_cycle_env.py:92,96` to empty-bucket nominal feedforward (`nominal_control=True`) without regenerating `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv`, `rl/j1_pilot*.csv`, or updating `configs/27_j1_protocol.yaml`. Live execution (`tools/j1_verify.py` + independent benchmark) proves that on clay:
   - Collected payload shifts from `1380.53 kg` to **`1467.76 kg`** (`+6.32%`), permanently failing `tools/j1_protocol.py:235` (`mass_rtol: 1e-6`) for **every** controller (even zero-residual PD), so `ok` is always `False` and plateau stopping can never trigger.
   - Zero-residual PD tracking collapses from `0.01349 rad` (`2.25°` peak) to **`0.07910 rad` RMS (`8.68°` peak)**, distorting the L27 reward ratio from its intended `1:1` balance (`-360` tracking vs `-360` drive = `-720`) to **`35.9:1` (`-12,378` tracking vs `-345` drive = `-12,723`)**.
   - The L26 controller ranking **completely inverts**: under oracle payload FF (`nominal_control=False`), `CT > LQR > PD > ADRC` (`0.26° / 0.49° / 0.77° / 0.97°` RMS); under current `nominal_control=True`, **`ADRC > LQR > PD > CT`** (`1.74° / 2.41° / 4.53° / 4.62°` RMS) because only ADRC has integral-like disturbance rejection (`z3`) while PD, LQR, and CT have zero integral action and zero payload estimator on the cycle.
2. **P1 — ADRC Stability Margins Collapse Below Industrial Minimums at Light Payload / Dig Pose (`PM = 21.5°`, `GM = 5.19 dB`, `DM = 43.6 ms < 1 sample`, `M_s = 3.43`):** `LQRBoom` and `ADRCBoom` design on a fixed 2-state rigid double integrator at full-bucket mid-lift ($J_b = 249,330\text{ kg}\cdot\text{m}^2$, $b_0 = 3.587\text{ rad/s}^2$), whereas true boom inertia $M_{22}(q, m)$ varies **3.83×** across the workspace (`102,300` to `391,853 kg·m²`). At empty dig ($M_{22} = 0.41\,J_b$, true gain $2.44\,b_0$), ADRC's delay margin drops to **43.6 ms** (less than one `50 ms` ZOH step) and its sensitivity peak hits **$M_s = 3.43$**. Furthermore, closed-loop ADRC on the full 16-state flexible plant becomes **strictly unstable (`|z| > 1`)** at `wc = 10, wo_ratio >= 4` (e.g., the `wc = 10, wo_ratio = 5` parameter used in `tests/test_j1_controls_v2.py:15` is only checked open-loop on a frozen state and is unstable closed-loop!). Meanwhile, the lowest locked-actuator hydraulic link mode at extended reach + full payload is **`1.17 Hz` (`7.37 rad/s`, $\zeta = 0.032$)**, sitting directly on top of ADRC's observer bandwidth $\omega_o = 6.80\text{ rad/s}$ (`1.08 Hz`).
3. **P1 — ADRC Anti-Windup (`CTL-001`) Fixes Relief Windup (`39.3° -> 8.34°` Overshoot) but Still Misses Pump-Flow Saturation (`c_flow = 1e8`):** On a saturated aggressive lift (`-22° -> +52°`), removing `applied()` causes catastrophic **`39.30°`** overshoot and `1267.4 kJ` gross energy, confirming `CTL-001`'s importance. Yet even WITH `CTL-001`, ADRC still overshoots by **`8.34°`** and burns **`1015.0 kJ`** (`+33.4%` vs PD's `760.7 kJ` and `0.01°` overshoot) because `applied_mean` (`flex8dof_ctrl.py:34-36`) captures only `actuator_torque` (post-relief) and **excludes** `boom_losses`'s stiff pump-flow throttle (`c_flow = 1e8`, subtracted later in `flex8dof.py:258`).
4. **P1 — L27 RL Formulation Has Four Structural Algorithmic Flaws (`gamma = 1.0` Without Clock, POMDP Partial Observability, `1.88×` Residual Action Kink, and Deterministic Single-Trajectory Training):** Removing `self.i / self.n` and payload/oil states (`RL-005`) while retaining **`gamma: 1.0`** in off-policy SAC (`configs/27_j1_protocol.yaml:19`) makes the Bellman backup non-contractive and non-Markovian (unobservable time-to-go + unobservable `1468 kg` payload and oil deflections; Gramian observability rank `13/16`, `cond = 2.52e13`). Additionally, `residual(base, a, lo, hi)` (`j1_cycle_env.py:16-18`) has up to a **`1.88×` slope discontinuity at `a = 0`**, nominal reset jitter is `0.0 rad` (`RL-001`), and `76/360` holds (`32.1%` of cycle energy) are excluded from controller authority (`RL-002`).
5. **P1 — Unfair / Confounded P1 Historical Benchmark (`rl/20_p1_summary_final.csv`) & Payload Estimator Noise/Singularity Defects:** P1 compares Economical PD (`kp=0.8, kd=0.8`, `0.47 cm`, `142.2 kJ`) against Residual SAC built on a **different**, higher-energy base PD (`kp=1.5, kd=1.0`, `4.39–6.54 cm`, `148.2–156.1 kJ`), Plain SAC handicapped by a static-droop-inducing `w_energy * u^2` penalty (`16.53 cm`, `30.3%` miss), and BC trained over `U(0, 2286)` kg with zero payload observability (`26.77 cm`, `78.0%` miss). Meanwhile, `EconomicalPD`'s payload estimator (`flex8dof_ctrl.py:88-98`) differentiates noisy rate (`876 kg` raw std / `292 kg` filtered std at $\sigma_{\dot{q}} = 0.5^\circ/\text{s}$), multiplies torque chatter `4.3×–6.0×` across PD/LQR, hardcodes `m_bucket = 1120.0`, ignores Coriolis/inertial coupling and `stiffness_gradient`, and guards vertical leverage only at `|dg| > 1e-8` (still exploding to `4572 kg` at small non-zero leverage).

### 1.2 Audited State, Verification Runs & Evidence Boundaries

- **Git HEAD:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` (`codex/j1-corrections`).
- **Control & Protocol Unit Test Subset Executed (E3):**  
  `.venv/bin/python -m pytest -q tests/test_j1_controls_v2.py tests/test_j1_protocol_v2.py tests/test_j1_ct.py tests/test_j1_provenance.py tests/test_b1_controllers.py tests/test_l26_cycle_controllers.py` → **25 passed in 12.52 s**.
- **Zero-Residual L27 Parity Check Executed (E3):**  
  `.venv/bin/python -m tools.j1_verify` → passed parity between `Protocol` and `tools.j1_energy.cycle`, reporting **`shared_holds = 76`, `shared_kJ = 155.873`, `drive_kJ = 485.998`, `payload_kg = 1467.763`, `rms_rad = 0.079100`, `peak_boom_deg = 8.6835`, `reward = -12723.00`**.
- **Independent Verification Scripts Executed (E3/E4):**
  - `ws06_linearize_stability.py`: 16-state linearization, Gramians, PBH, augmented 20-state ADRC discrete closed-loop eigenvalues, parameter/bandwidth sweeps, Lyapunov noise analysis (`58 s`).
  - `ws06_modes_and_margins.py`: Locked-actuator vs free-actuator modal spectra, exact Nyquist/spectral gain-phase-delay-$M_s$-$M_t$ margins, L27 residual kink slope measurement (`106 s`).
  - `ws06_fair_benchmark.py`: 76 fair boom moves across 7 stress conditions + 8 full 18 s clay cycles (`nominal_control=True` and `False`) across PD, LQR, ADRC, and CT (`533.5 s` across 6 workers).
- **Evidence Scale Used:** **E1** (direct OEM/physical measurement), **E2** (published spec/equation/code inspection), **E3** (independent numerical/symbolic calculation or unit test execution), **E4** (independent closed-loop dynamic simulation/stress test), **E5** (unverified/estimated placeholder or external gap).

---

## 2. Linearization, Flexible Modes, Controllability, Observability & Stability Analysis (E3)

### 2.1 Plant Linearization & Inertia Mismatch Across Poses and Payloads

The full plant state is $x = [q^\top, \dot{q}^\top, \theta^\top, \dot{\theta}^\top]^\top \in \mathbb{R}^{16}$, where $q \in \mathbb{R}^4$ are link angles `(swing, boom, arm, bucket)` and $\theta \in \mathbb{R}^4$ are actuator angles separated by pose-dependent diagonal oil-spring stiffness $K(q)$ and fixed damping $D$ (`dx300sim/flex8dof.py:170-183, 253-268`).

We linearized `F.dyn(t, x, p)` (with `elastic_gradient=True`, `arm_bucket_pins=True`, `bucket_L=1.802`, `relief=False`, `boom_losses=False`) around exact static equilibria $(q_0, 0, \theta_0, 0)$ (refined via fixed-point iteration so $s - G(q_0) - \nabla_q U_{\text{el}} = 0$ to $<10^{-7}$) across 3 representative poses × 2 payloads:
- **Dig:** $q_0 = [0^\circ, -5^\circ, -105^\circ, -70^\circ]$ (end of `dig` segment in Lab 24/25)
- **Mid-Lift:** $q_0 = [0^\circ, 30^\circ, -80^\circ, -60^\circ]$ (nominal `p['q0']`, design pose for `LQRBoom`/`ADRCBoom`)
- **Extended Reach:** $q_0 = [0^\circ, 0^\circ, -35^\circ, -20^\circ]$ (horizontal reach, near-max inertia and gravity torque)

**Design-Model vs Actual Plant Mismatch:**  
Both `LQRBoom` (`flex8dof_ctrl.py:125-128`) and `ADRCBoom` (`flex8dof_ctrl.py:150-152`) collapse the 16-state flexible MIMO plant into a **2-state rigid SISO double integrator** $\ddot{q}_2 = b_0 u$ with fixed design parameters evaluated at `(q_2 = 0.3 rad, -80°, -60°, payload = 2286 kg)`:
- $J_b = 249,329.5\text{ kg}\cdot\text{m}^2$, $K_{\text{ref}} = 894.29\text{ kN}\cdot\text{m}$, $b_0 = K_{\text{ref}}/J_b = 3.5868\text{ rad/s}^2$.
- LQR (`q_e=3.0, q_w=1.0, r=1.0, dt=0.05 s`) gives $K_{\text{LQR}} = [1.5276, 1.2766]$ with 2-state rigid poles $z = \{0.8963, 0.8679\}$.
- ADRC (`wc=1.7, wo_ratio=4.0 -> wo=6.8 rad/s, dt=0.05 s`) places rigid controller poles at $e^{-\omega_c \Delta t} = 0.9185$ and discrete ESO triple pole at $e^{-\omega_o \Delta t} = 0.7118$.

Across the 6 operating points, actual boom inertia $M_{22}(q, m)$ varies by **3.83×** (`0.41×` to `1.57×` of $J_b$), directly scaling the true high-frequency plant gain $b_{\text{true}} = K_{\text{ref}}/M_{22}$ between **$0.64\,b_0$ and $2.44\,b_0$**:

| Pose | Payload [kg] | $M_{22}$ [kg·m²] | $M_{22}/J_b$ | $b_{\text{true}}/b_0$ | $K_{\text{diag}}$ [MN·m/rad] `(sw, bm, am, bk)` | Locked-Actuator Flexible Link Modes $f_n$ [Hz] ($\zeta$) | Isolated Boom Locked $f_n$ [Hz] |
|---|---:|---:|---:|---:|---|---|---:|
| **Dig** | 0 | 102,300 | 0.41× | **2.44×** | `[24.03, 74.29, 30.56, 10.38]` | **2.02** (0.056), **4.28** (0.048), **6.87** (0.038), **22.41** (0.071) | 4.29 |
| **Dig** | 2286 | 175,735 | 0.70× | 1.42× | `[24.03, 74.29, 30.56, 10.38]` | **1.75** (0.048), **3.23** (0.035), **4.17** (0.023), **14.77** (0.049) | 3.27 |
| **Mid-Lift** | 0 | 131,448 | 0.53× | **1.90×** | `[24.03, 51.62, 37.58, 12.11]` | **1.82** (0.050), **3.11** (0.049), **7.95** (0.037), **27.15** (0.076) | 3.15 |
| **Mid-Lift** | 2286 | 249,330 | 1.00× | 1.00× | `[24.03, 51.62, 37.58, 12.11]` | **1.41** (0.039), **2.23** (0.034), **4.91** (0.024), **18.36** (0.055) | 2.29 |
| **Extended** | 0 | 185,701 | 0.74× | 1.34× | `[24.03, 69.94, 40.40, 17.59]` | **1.58** (0.043), **2.93** (0.032), **11.84** (0.057), **42.17** (0.088) | 3.09 |
| **Extended** | 2286 | 391,853 | **1.57×** | **0.64×** | `[24.03, 69.94, 40.40, 17.59]` | **1.17** (0.032), **1.96** (0.021), **8.44** (0.042), **28.33** (0.064) | 2.13 |

**Critical Modal Findings (E3):**
1. **Free-Actuator vs Locked-Actuator Physics:** In pure open loop ($\tau = \text{const}$, free actuator inertia $J_2 = 192\text{ kg}\cdot\text{m}^2 \ll M_{22}$), the boom actuator's internal oil-spring frequency is $\sqrt{K_2/J_2}/(2\pi) = 82.5\text{–}99.0\text{ Hz}$ and is **overdamped** ($\zeta_{\text{act}} = D_2 / (2\sqrt{K_2 J_2}) = 1.11\text{–}1.34$, giving two negative real poles!), while swing/arm/bucket free-actuator modes sit at `27.0 Hz` and `102.8–139.2 Hz` plus low-frequency gravity pendulum modes at `0.25–0.73 Hz` (plus an unstable inverted-pendulum real gravity pole `+0.91 rad/s` at mid-lift when boom gravity torque decreases with $+q_2$). However, as soon as the valve/actuator loop constrains $\theta$ (as `actuator_loop` does continuously on swing/arm/bucket, and on boom in stiff digging mode), the **physical locked-oil-column link modes appear at `1.17–4.28 Hz`** with very light damping ($\zeta = 0.021\text{–}0.056$ — dropping to `0.0207` under full payload because `p['D']` is fixed at empty `M0`!).
2. **Bandwidth & Nyquist Collision:** At extended reach with full payload, the lowest hydraulic oil-spring mode is **`1.17 Hz` (`7.37 rad/s`)** — practically **coincident with ADRC's ESO bandwidth $\omega_o = 6.80\text{ rad/s}$ (`1.08 Hz`)**! Furthermore, the bucket hydraulic mode (`14.77–42.17 Hz`) and arm mode at extended reach (`11.84 Hz`) lie **above the `10.0 Hz` Nyquist frequency** of the `dt = 0.05 s` (`20 Hz`) ZOH controller, creating direct aliasing risk whenever link-side sensors are sampled at `20 Hz` without an anti-aliasing filter.

### 2.2 Controllability & Observability Analysis (16-State Plant, Mid-Lift Full Payload)

Using finite-time Gramians $W_c(T=1\text{ s})$, $W_o(T=1\text{ s})$ (trapezoid quadrature, 400 steps, normalized by actuator relief torques / `323.6 bar` so singular values are physically scaled) and the Popov–Belevitch–Hautus (PBH) test:

#### Controllability
| Configuration | Gramian Rank | $\sigma_{\max}(W_c)$ | $\sigma_{\min}(W_c)$ | $\kappa(W_c)$ | PBH $\min \sigma([\lambda I - A, B])$ | Interpretation |
|---|---:|---:|---:|---:|---:|---|
| **Open-loop 4-actuator** ($B \in \mathbb{R}^{16\times 4}$) | **16 / 16** | `6.42e+04` | `5.76e-04` | `1.12e+08` | `3.60e-01` | Fully controllable; ill-conditioned (`1e8`) due to 100× time-scale separation between rigid links and stiff actuator dynamics. |
| **Boom-only on open-loop plant** ($B_{\text{boom}}$) | **11 / 16** | `2.05e+04` | `0.00` | $\infty$ | `2.52e-16` | **Uncontrollable** (5 modes completely decoupled: swing link/actuator states + high-freq actuator modes). |
| **Boom-only on subplant** (swing/arm/bkt `actuator_loop` closed) | **10 / 16** | `2.05e+04` | `0.00` | $\infty$ | `1.19e-14` | **Stabilizable** (swing/arm/bkt loops stabilize the 6 uncontrollable modes), but boom has zero authority over swing and weak inertial-coupling authority over arm/bucket. |

#### Observability Across Sensor Suites
| Sensor Output $y = C x$ | Open-Loop Rank | Open-Loop $\kappa(W_o)$ | Boom-Subplant Rank | Subplant $\kappa(W_o)$ | Engineering Consequence |
|---|---:|---:|---:|---:|---|
| `y = q2` (1 ch — **ADRCBoom / CycleADRC**) | **9 / 16** | `1.67e+30` | **9 / 16** | `1.39e+30` | Completely unobservable for swing + internal oil-spring actuator states; ESO can only estimate lumped low-freq boom acceleration disturbance. |
| `y = [q2, qd2]` (2 ch — **PD / LQR / Plain SAC / BC**) | **11 / 16** | `2.90e+30` | **10 / 16** | `2.06e+30` | Still unobservable for oil-spring pressure deflection $(\theta - q)$ and hidden bucket payload. |
| `y = q` (4 ch — link angles only) | **12 / 16** | `2.61e+15` | **12 / 16** | `1.82e+19` | Practically unobservable for stiff actuator velocities $\dot{\theta}$. |
| `y = [q, qd]` (8 ch — **L27 `CycleEnv` obs**) | **16 / 16** | `7.76e+09` | **13 / 16** | `2.52e+13` | **Rank-deficient on the L27 subplant!** Because `MlpPolicy` is memoryless (single-step snapshot), both oil pressure/deflection states and hidden soil payload (`0–1468+ kg`) are unobservable → **POMDP**. |
| `y = [th, thd]` (8 ch — `actuator_loop`) | **16 / 16** | `7.85e+05` | **16 / 16** | `1.32e+05` | Well-conditioned full observability of the 16-state flexible dynamics (explains why `actuator_loop` stabilizes light arm/bucket joints without chatter!). |
| `y = [q, qd, p/p_rel]` (12 ch — links + pressures) | **16 / 16** | `3.87e+07` | **16 / 16** | `3.64e+09` | **Restores full rank 16/16 observability** on the subplant (4 orders of magnitude better conditioned than `[q, qd]` alone!) and directly exposes static payload via cylinder pressure! |

### 2.3 Exact Discrete-Time Closed-Loop Stability & Robustness Margins on the Full 16-State Flexible Plant

For every pose × payload, we discretized the exact 16-state boom subplant $(A_{\text{sub}}, B_{\text{boom}})$ via exact ZOH matrix exponential at `dt = 0.05 s`, closed the exact discrete loop for PD (`16 states`), LQR (`16 states`), and ADRC (**exact augmented `20-state` discrete system `[x(16), z(3), u_prev(1)]`**), and computed:
- Maximum discrete pole magnitude $\rho = \max_i |z_i|$ (stable iff $\rho < 1$),
- Exact upper Gain Margin `GM` [dB] via spectral-radius bisection on closed-loop gain scaling $k L(z)$,
- Exact Phase Margin `PM` [deg] and Delay Margin `DM` [ms] from dense Nyquist evaluation of $L(e^{j\omega \Delta t})$ up to Nyquist $\pi/\Delta t = 62.83\text{ rad/s}$,
- Peak sensitivity $M_s = \max_\omega |1/(1+L)|$ (standard industrial robustness target: $M_s \le 2.0$, $\text{GM} \ge 6\text{ dB}$, $\text{PM} \ge 45^\circ$) and complementary sensitivity peak $M_t = \max_\omega |L/(1+L)|$.

| Controller | Pose | Payload [kg] | $\max |z|$ | GM [dB] | PM [deg] | $\omega_{cp}$ [rad/s] | DM [ms] | $M_s$ | $M_t$ | Verdict |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **PD** (`0.8, 0.8`) | dig | 0 | 0.9425 | 15.26 | 72.39 | 7.10 | 178.0 | 1.21 | 1.10 | Robust |
| **PD** (`0.8, 0.8`) | dig | 2286 | 0.9256 | 18.88 | 71.31 | 4.20 | 296.7 | 1.13 | 1.15 | Robust |
| **PD** (`0.8, 0.8`) | mid_lift | 0 | 0.9376 | 16.00 | 72.34 | 5.51 | 229.1 | 1.19 | 1.13 | Robust |
| **PD** (`0.8, 0.8`) | mid_lift | 2286 | 0.9265 | 22.46 | 67.75 | 3.02 | 392.2 | 1.09 | 1.21 | Robust |
| **PD** (`0.8, 0.8`) | extended | 0 | 0.9179 | 12.67 | 70.94 | 3.92 | 316.0 | 1.30 | 1.16 | Robust |
| **PD** (`0.8, 0.8`) | extended | 2286 | 0.9538 | 15.91 | 61.42 | 2.01 | 532.2 | 1.19 | 1.30 | Robust |
| **LQR** (`q_e=3, q_w=1`) | dig | 0 | 0.9349 | 11.20 | 68.14 | 11.38 | 104.5 | 1.38 | 1.08 | Good |
| **LQR** (`q_e=3, q_w=1`) | dig | 2286 | 0.9261 | 14.80 | 70.87 | 6.62 | 186.7 | 1.22 | 1.13 | Robust |
| **LQR** (`q_e=3, q_w=1`) | mid_lift | 0 | 0.9317 | 11.94 | 70.68 | 8.69 | 141.9 | 1.34 | 1.10 | Good |
| **LQR** (`q_e=3, q_w=1`) | mid_lift | 2286 | 0.9009 | 18.39 | 69.64 | 4.66 | 260.6 | 1.16 | 1.17 | Robust |
| **LQR** (`q_e=3, q_w=1`) | extended | 0 | 0.9242 | 8.60 | 71.76 | 6.06 | 206.8 | 1.59 | 1.14 | Good |
| **LQR** (`q_e=3, q_w=1`) | extended | 2286 | 0.9281 | 11.85 | 65.05 | 3.03 | 375.2 | 1.34 | 1.25 | Robust |
| **ADRC** (`wc=1.7, wo=6.8`) | **dig** | **0** | 0.9509 | **5.19** | **21.53** | 8.61 | **43.6** | **3.43** | **2.90** | **FAILS margins (<1 sample DM!)** |
| **ADRC** (`wc=1.7, wo=6.8`) | dig | 2286 | 0.9436 | 10.17 | **35.56** | 5.53 | 112.3 | **2.01** | 1.64 | Marginal PM/$M_s$ |
| **ADRC** (`wc=1.7, wo=6.8`) | **mid_lift** | **0** | 0.9483 | 8.07 | **29.58** | 7.01 | 73.6 | **2.46** | **2.00** | **Marginal ($M_s>2$, PM<30°)** |
| **ADRC** (`wc=1.7, wo=6.8`) | mid_lift | 2286 | 0.9249 | 15.99 | **38.60** | 4.01 | 167.9 | 1.67 | 1.66 | PM < 45° |
| **ADRC** (`wc=1.7, wo=6.8`) | extended | 0 | 0.9419 | 16.14 | **37.35** | 5.11 | 127.4 | 1.83 | 1.59 | PM < 45° |
| **ADRC** (`wc=1.7, wo=6.8`) | extended | 2286 | 0.9554 | 23.82 | **34.83** | 2.66 | 228.4 | 1.67 | **2.04** | PM < 45°, $M_t > 2$ |

**Uncertainty & Bandwidth Stability Boundary Sweeps (E3):**
- **Soft Oil (`beta = 0.6×`, −40%) & Empty-Bucket FF at Extended Reach Full Payload:** All three nominal controllers remain linearly stable ($\max|z| \approx 0.954\text{–}0.955$), with ADRC GM dropping from `23.82 dB` to `20.47 dB` (`PM = 34.8°`, `M_s = 1.67`). Notice empty-bucket FF barely alters *small-signal* linearized poles (`|z|`: `0.9538` vs `0.9538`) — its massive damage is the **large-signal static equilibrium bias (droop)**!
- **ADRC Bandwidth Instability Boundary on Full 16-State Flexible Plant (`mid_lift`, `dt = 0.05 s`):**

| Payload | `wc` [rad/s] | `wo_ratio = 2` | `wo_ratio = 4` | `wo_ratio = 6` | `wo_ratio = 8` |
|---|---:|---:|---:|---:|---:|
| 0 kg | 1.7 | 0.9624 | 0.9482 | 0.9402 | 0.9352 |
| 0 kg | 5.0 | 0.8899 | 0.8508 | 0.8442 | 0.8442 |
| **0 kg** | **10.0** | 0.8464 | **1.0635 (UNSTABLE)** | **1.1530 (UNSTABLE)** | **1.1871 (UNSTABLE)** |
| 2286 kg | 1.7 | 0.9326 | 0.9249 | 0.9288 | 0.9296 |
| **2286 kg** | **10.0** | 0.8957 | 0.9581 | **1.1567 (UNSTABLE)** | **1.2322 (UNSTABLE)** |

- **PD Gain-Scaling Boundary (`mid_lift`, `0 kg`):** Scaling `(kp, kd)` by `8×` destabilizes discrete ZOH PD (`|z| = 1.4922`), while LQR remains stable up to `10×` weight scaling because DARE automatically retunes damping relative to the ZOH step.

---

## 3. Controller Architecture & Fairness Audit

### 3.1 Verification of Codex J1 Claims (`CTL-001..006` and `RL-001..009` in `docs/j1_resolution.md`)

Every control and RL row of `docs/j1_resolution.md` was independently audited against code (`70163d6`), unit tests, and runtime behavior:

| ID | Codex Claim / State | Independent Audit Verdict | Detailed Technical Findings & Residual Gaps |
|---|---|---|---|
| **CTL-001** | *Verified*: Actual mean drive after relief feeds ESO in `run_move` & `run_cycle`. | **Partial (Overstated as Verified)** | `applied_mean` (`flex8dof_ctrl.py:34-36`) feeds post-relief `actuator_torque` into `ADRCBoom.applied` / `CycleADRC.applied`, cutting aggressive-step overshoot from `39.30°` to `8.34°` (E4). **Gap:** `applied_mean` omits `boom_losses` (specifically the `c_flow = 1e8` pump-flow throttle in `flex8dof.py:223,258`), leaving **8.34° overshoot and +33.4% gross energy** during flow-limited fast lifts! |
| **CTL-002** | *Verified*: Discrete predictor + innovation with repeated pole `exp(-wo*dt)`. | **Verified (Observer Only)** | `observe()` (`flex8dof_ctrl.py:39-45`) exact discrete Luenberger gains verified. **Gaps:** (1) Dead attributes `self.beta` and `self.n_sub` remain on `ADRCBoom`/`CycleADRC`; (2) `test_j1_controls_v2.py:15` tests `wc=10, wo_ratio=5` open-loop at frozen state, whereas closed-loop on the full flexible plant it is **unstable (`|z| > 1.06`)**; (3) nominal `wc=1.7, wo=6.8` fails margins at empty dig (`PM=21.5°, DM=43.6 ms, M_s=3.43`). |
| **CTL-003** | *Verified*: `CycleADRC.reset` & `dt` checks forwarded by `Recorded`. | **Verified (with Sensor Inconsistency)** | Reset and `dt` mismatch guards work (`flex8dof_cycle.py:137-140, 309-311`, `tools/j1_energy.py:44-54`). **Minor flaw:** `CycleADRC.boom` initializes `z[1] = x[5]` (uses velocity sensor `qd[1]`, contradicting angle-only docstring), whereas `ADRCBoom` hardcodes `z[1] = 0.0` (wrong on nonzero initial velocity). |
| **CTL-004** | *Partial*: No double friction subtraction, capped spring feedback, vertical guard; B1 reranking withheld. | **Confirmed Partial (4 Specific Gaps)** | Double subtraction removed (`flex8dof_ctrl.py:93-95`). **Gaps:** (1) `abs(dg) > 1e-8` only stops exact $\pi/2$ divide-by-zero and still explodes to `4572 kg` near vertical (`rl/j1_residual.csv` confirms `peak_estimate_error_kg = 4572` at `min_abs_leverage = 0.00448`); (2) hardcoded `m_bucket = 1120.0` ignores `p['bucket_empty_kg']`; (3) omits Coriolis `h`, cross-inertia `M[1,j] qdd_j`, `stiffness_gradient`, and midpoint pose; (4) `rl/b1_summary*.csv` remain stale post-`b4a96d5` (`rl/j1_b1.csv` fails `historical_match` on move 70 for PD and ADRC). |
| **CTL-005** | *Verified*: `CycleLQR` passes `dt`, rejects mismatched runner. | **Verified (Software Only)** | `flex8dof_cycle.py:284-288` passes `dt` cleanly. **Control-design gap:** Uses a fixed-pose full-bucket regulator gain heuristically for tracking without integral action or $M_{22}(q)$ scheduling → `4.57°` peak droop under `nominal_control=True`. |
| **CTL-006** | *Partial*: Causal backward difference & reset; not full computed-torque. | **Confirmed Partial (Severe Degradation + Stale CSV)** | Causal difference (`tools/j1_ct.py:36`) removes preview but adds a **50 ms lag** on a known planned trapezoid whose exact analytical acceleration is causally available! Worse, under `nominal_control=True`, CT drops from #1 (`0.26°` RMS) to **LAST (#4, `4.62°` RMS, `8.51°` peak)** because `M(q,0)` and `G(q,0)` miss the `1468 kg` clay payload; `rl/j1_ct.csv` is **stale** (still reports `0.970°` peak!). |
| **RL-001** | *Partial*: Seeded optional initial boom span; nominal reset deterministic. | **Confirmed Partial** | `initial_boom_span_rad: 0.0` (`configs/27_j1_cycle.yaml:9`) leaves nominal training 100% deterministic (single trajectory memorization risk; no soil/payload/noise randomization). |
| **RL-002** | *Verified*: `Protocol.reset` advances 76 shared holds; 284 controlled holds. | **Verified (with Scope Distortion)** | Verified live via `tools/j1_verify.py`. **Benchmark distortion:** The 76 locked digging holds account for **`155.87 / 486.00 kJ = 32.1%`** of total cycle energy and 100% of soil interaction — excluded from controller evaluation because sampled boom PD failed to dig clay (`19 kg` vs `1381 kg`, `rl/26_cycle_controllers.csv`). |
| **RL-003** | *Verified*: Zero residual & revised PD integrate same gross energy. | **Verified** | Verified live via `tools/j1_verify.py` (`485.997726 kJ`, `<1e-6` match). |
| **RL-004** | *Partial*: Residual authority spans signed headroom; kink/slew under review. | **Confirmed Partial (Quantified `1.88×` Kink)** | `residual(base, a, lo, hi)` (`j1_cycle_env.py:16-18`) creates a piecewise-linear slope jump at `a = 0`: `d(tau)/da|_{0+} in [364.3, 706.1] kN m` vs `d(tau)/da|_{0-} in [490.1, 793.4] kN m` (mean `1.30×`, **max `1.88×` asymmetry** at peak lift load), plus zero torque slew-rate limiting. |
| **RL-005** | *Partial*: 16 bounded channels remove oil/clock/payload; shared nominal empty FF. | **Confirmed Partial (Breaks L27 Protocol!)** | Switching to `nominal_control=True` without updating `configs/27_j1_protocol.yaml` broke `payload_kg` eligibility (`1467.76` vs `1380.53 kg`), degraded zero-residual RMS `5.86×` (`0.0791 rad`, `8.68°` peak), skewed reward weights `35.9:1`, and turned L27 into a **POMDP** (`rank 13/16` observability without pressures/history). |
| **RL-006** | *Partial*: Runtime SAC asserted, CPU two-block resume checked; `gamma=1` retained. | **Confirmed Partial (Algorithmic Defect)** | CPU boundary restore works on toy `Tiny` env (`test_j1_protocol_v2.py:42-77`). **Critical defect:** **`gamma = 1.0`** in off-policy SAC **without a time-to-go observation** breaks Bellman contraction and causes non-stationary TD bootstrapping bias; `learning_starts = 100` updates critic at step 100 before even finishing Episode 1 (`284` steps). |
| **RL-007** | *Verified*: `FlexBoomEnv` interprets `payload_step` in seconds on grid. | **Verified (Fragile Grid Guard)** | `flex8dof_env.py:66` works for exact multiples of `0.05 s`, but silently skips non-multiples (`abs(k*dt - t_step) < 1e-9`) with no `ValueError` validation (same in `flex8dof_ctrl.py:219`). |
| **RL-008** | *Verified*: Signed min/max/abs boom pressure fields in `FlexBoomEnv`. | **Verified** | `flex8dof_env.py:87-88` verified by `test_j1_controls_v2.py:87-88`. |
| **RL-009** | *Partial*: Lab 16 replay guard, Lab 19 per-move metrics + `w_energy`, pinned BC. | **Confirmed Partial** | Code guards verified (`test_j1_provenance.py`). Historical `rl/20_p1_summary_final.csv` and `rl/19c_flex8dof_eval100_final.csv` remain confounded across mismatched base PDs, reward definitions, and `bucket_L = 1.60` / `elastic_gradient = False`. |

### 3.2 Benchmark Fairness & Information-Budget Audit

| Benchmark Suite | Controllers Compared | Information Budget Asymmetry / Fairness Confounders | Physical Constraint Consistency |
|---|---|---|---|
| **P1 Boom Moves** (`rl/20_p1_summary_final.csv`, 100 unseen moves) | Economical PD, LQR, ADRC, Residual SAC (`w=0.05, 0.2`), Plain SAC, BC | 1. **Base-PD Mismatch:** Residual SAC (`FlexBoomResidualEnv`, `flex8dof_env.py:104`) wraps *balanced* PD (`kp=1.5, kd=1.0`), NOT Economical PD (`0.8, 0.8`), inflating its baseline energy before learning even starts.<br>2. **Reward-Induced Static Droop:** Plain SAC optimizes `-(e^2 + 0.01 w^2 + w u^2)` (`flex8dof_env.py:85`), which penalizes holding static gravity torque `u ≈ 0.40`, mathematically forcing steady-state droop (`16.53 cm`, `30.3%` miss!), whereas Residual SAC penalizes `P_W = |tau_cyl * w|` (zero at rest!).<br>3. **Partial Observability in BC:** BC (`rl/17_flex8dof_bc.py:46`) trains over `U(0, 2286)` kg using ONLY `[q2, qd2, e]` (no payload estimator, no integral error), forcing the Bayes-optimal MLP to output mid-payload (`~1143 kg`) gravity FF → catastrophic `26.77 cm` error (`78.0%` miss) on full `2286 kg` evaluation! | Uses legacy `bucket_L = 1.60`, `elastic_gradient = False`, `relief_cap = False` (or separate `_cap` run for B1 only). |
| **L26 Soil Cycle** (`rl/26_cycle_controllers.csv` & `rl/j1_l26.csv`, `rl/j1_common.csv`) | PD, LQR, ADRC, CT (boom only; swing/arm/bucket on continuous `actuator_loop`) | 1. **Boom-Only Scope + Locked Dig:** In `*_dig` / `j1_l26`, controllers ONLY govern 1 of 4 axes (boom) and ONLY outside the `dig` segment (`284/360` holds); `32.1%` of cycle energy (`155.9 kJ`) is locked in the shared `actuator_loop` dig.<br>2. **Stale Oracle vs Blind Nominal Mismatch:** Committed `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv` reflect pre-`b4a96d5` **oracle payload FF** (`1380.5 kg`, `CT #1`). Current `70163d6` runs **blind empty FF** (`1467.8 kg`, `ADRC #1`, `CT #4`) where PD/LQR/CT have NO integral term or estimator, unfairly handing the task to ADRC's ESO!<br>3. **No Sensor Noise or Model Uncertainty** tested in L26. | `elastic_gradient = True`, `relief = True`, `boom_losses = True`, `supply` **OFF** (so dig violates `494 L/min` dual-pump capacity!). |
| **L27 RL Protocol** (`dx300sim/j1_cycle_env.py`, `tools/j1_protocol.py`) | Residual SAC over `CyclePD` (`nominal_control=True`) | 1. **Broken Normalization & Unsatisfiable Gate:** `configs/27_j1_protocol.yaml` freezes oracle-era `angle_rad=0.01349`, `drive_kJ=507.45`, `payload_kg=1380.53` (`rtol=1e-6`), causing `35.9:1` reward skew and `0%` eligibility pass rate.<br>2. **Memoryless POMDP + `gamma=1.0`:** 16-ch obs has no pressures, no integral error, no clock, and no history.<br>3. **No Baseline Comparison Against Classical Integral / Estimator Control** (e.g., PID or PD+estimator or ADRC+anti-windup) on the same blind-payload cycle. | Same as L26 (`supply` OFF by default; `relief_cap` OFF). |

---

## 4. Independent Fair Multi-Condition Benchmark Matrix (E4)

### 4.1 Fair Boom-Move Stress Benchmark (Identical Constraints & Information Budget)

All controllers were tested head-to-head in `ws06_fair_benchmark.py` on the **exact same plant** (`elastic_gradient=True`, `relief=True`, `boom_losses=True`, `arm_bucket_pins=True`, `bucket_L=1.802`, `dt=0.05 s`, `fine=0.005 s`, `T=10.0 s`) across 4 representative boom moves (`lift_med`: `-5°→+45°`, `lower_hvy`: `+45°→-10°`, `lift_big`: `-20°→+50°`, `trim_sml`: `+25°→+35°`) and 1 saturated aggressive step (`-22°→+52°`). Metrics: full-move `RMSE` [deg], post-5 s `P5 RMSE` [deg], `MAE` [deg], final boom-tip error `Tip` [cm], settling time `Ts` [s] (band `max(0.5°, 2% step)`), overshoot `Ov` [deg], command effort `TauRMS` [kN·m], torque chatter `TauTV` (mean $|\Delta \tau|$ per step) [kN·m/step], gross positive actuator energy `E_grs` [kJ], link mechanical work `E_mch` [kJ], command clipping duration `Clip` [s], over-relief duration `OvRel` [s], peak |boom pressure| `Pmax` [bar], and controller wall-time `ms/st` [ms/step].

| Condition | Ctrl | RMSE [deg] | P5 RMSE [deg] | MAE [deg] | Tip [cm] | $T_s$ [s] | Ov [deg] | $\tau_{\text{RMS}}$ [kN·m] | $\tau_{\text{TV}}$ [kN·m] | $E_{\text{gross}}$ [kJ] | $E_{\text{mech}}$ [kJ] | Clip [s] | OvRel [s] | $P_{\max}$ [bar] | ms/step |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **(a) Nominal** (2286 kg, `est=True`) | **PD** | 14.72 | **0.03** | 7.22 | 0.04 | 3.21 | 0.02 | **386.8** | **3.8** | **298.2** | **285.5** | **0.12** | 0.01 | 331.7 | 0.201 |
| *(mean of 4 moves)* | **LQR** | **14.43** | 0.05 | **7.05** | **0.03** | **3.19** | **0.00** | 462.5 | 7.1 | 360.0 | 296.2 | 0.76 | 0.02 | 332.1 | 0.172 |
| | **ADRC** | 14.91 | 0.71 | 7.91 | 0.12 | 4.56 | **4.31** | 445.6 | 6.1 | 415.3 | 331.4 | 0.66 | 0.01 | 331.7 | 0.155 |
| **(a2) Nominal BLIND** (2286 kg, empty FF) | **PD** | 19.03 | 11.70 | 16.06 | 127.45 | 10.00 | 2.28 | 368.2 | 3.4 | 205.8 | 253.6 | 0.06 | 0.01 | 331.7 | 0.022 |
| *(no estimator)* | **LQR** | 16.17 | 6.18 | 11.64 | 67.16 | 10.00 | 1.22 | 438.0 | 6.7 | 307.7 | 277.5 | 0.56 | 0.04 | **389.3** | 0.025 |
| | **ADRC** | **15.08** | **0.68** | **7.89** | **0.18** | **4.61** | 3.60 | 429.5 | 6.3 | 388.0 | 330.5 | 0.61 | 0.01 | 331.7 | 0.045 |
| **(b) Payload Step** (`0→2286 kg` @ 5 s, `est=True`) | **PD** | 14.61 | 1.14 | 7.75 | 0.67 | 6.95 | 0.44 | **317.8** | **5.7** | **229.2** | **190.1** | **0.06** | 0.00 | 330.2 | 0.200 |
| | **LQR** | **14.15** | **0.63** | **7.19** | **0.24** | **5.52** | **0.27** | 389.6 | 9.7 | 306.5 | **190.1** | 0.50 | 0.00 | 330.2 | 0.177 |
| | **ADRC** | 14.78 | 1.33 | 8.08 | 0.31 | 6.59 | **4.80** | 379.4 | 8.7 | 363.8 | 217.2 | 0.59 | 0.00 | 330.2 | 0.145 |
| **(b2) Payload Step BLIND** (`0→2286 kg` @ 5 s) | **PD** | 16.74 | 9.99 | 11.92 | 127.03 | 10.00 | 2.17 | 318.8 | 5.2 | 216.6 | 236.6 | 0.05 | 0.00 | 330.2 | 0.013 |
| *(no estimator)* | **LQR** | 15.06 | 5.39 | 9.56 | 66.85 | 10.00 | 1.21 | 390.4 | 9.3 | 304.4 | 214.9 | 0.51 | 0.00 | 330.2 | 0.014 |
| | **ADRC** | **14.81** | **2.13** | **8.33** | **0.35** | **7.30** | 5.14 | 382.1 | 8.3 | 376.1 | 241.9 | 0.60 | 0.00 | 330.2 | 0.027 |
| **(c) Sensor Noise** ($\sigma_q=0.1^\circ, \sigma_{\dot{q}}=0.5^\circ/\text{s}$) | **PD** | 14.72 | 0.26 | 7.35 | 0.25 | 3.21 | **0.18** | **387.1** | 22.7 | **306.1** | **292.4** | **0.12** | 0.01 | **326.6** | 0.130 |
| *(`est=True`)* | **LQR** | **14.44** | **0.19** | **7.12** | 0.26 | **3.15** | 0.19 | 463.2 | **30.8** | 370.5 | 304.0 | 0.76 | 0.02 | 338.9 | 0.148 |
| | **ADRC** | 14.90 | 0.70 | 7.92 | **0.24** | 4.55 | **4.37** | 445.7 | **20.0** | 419.0 | 336.4 | 0.66 | 0.01 | 331.7 | 0.160 |
| **(d) Param Uncertainty** (`beta -40%, fric ×1.6`) | **PD** | 14.72 | **0.04** | 7.25 | 0.11 | 3.26 | **0.00** | **386.8** | **3.8** | **300.2** | **285.0** | **0.14** | 0.01 | 326.0 | 0.142 |
| *(`est=True`)* | **LQR** | **14.42** | 0.07 | **7.08** | **0.09** | **3.22** | **0.00** | 461.6 | 7.2 | 362.0 | 296.1 | 0.75 | 0.02 | 328.9 | 0.136 |
| | **ADRC** | 14.90 | 0.72 | 7.91 | 0.22 | 4.56 | **4.31** | 444.8 | 6.2 | 416.5 | 331.2 | 0.66 | 0.01 | 326.0 | 0.133 |
| **(e) Aggressive Step** (`-22°→+52°`, 2286 kg) | **PD** | 28.16 | **0.11** | 16.03 | **0.02** | **4.64** | 0.01 | **485.7** | **6.1** | **760.7** | 439.5 | **0.70** | 0.01 | 326.9 | 0.105 |
| *(single 74° lift, `est=True`)* | **LQR** | **28.11** | 0.19 | **15.97** | 0.04 | **4.64** | **0.00** | 711.6 | 10.7 | 875.8 | **439.4** | 2.25 | 0.01 | 326.9 | 0.101 |
| | **ADRC** | 28.21 | 2.43 | 16.94 | 0.08 | 6.55 | **8.34** | 668.6 | 12.0 | 1015.0 | 526.0 | 2.85 | 0.01 | 326.9 | 0.121 |
| | **ADRC (no AW)** | 31.54 | **18.17** | 22.53 | 0.94 | 7.00 | **39.30** | 1062.8 | 26.2 | 1267.4 | 835.2 | **6.15** | **1.05** | 332.1 | 0.091 |

### 4.2 Current-Commit (`70163d6`) Full 18 s Clay Cycle Comparison: Blind Nominal vs Oracle FF

| Mode | Ctrl | Payload [kg] | Drive $E_{\text{gross}}$ [kJ] | RMS [rad] | RMS [deg] | MAE [deg] | Peak [deg] | Terminal [rad] | $P_{\text{cyl,max}}$ [bar] | L27 Protocol Reward* | ms/step |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Current Default** (`nominal_control=True`, empty FF) | **PD** | 1467.76 | 486.05 | 0.07910 | 4.532 | 3.379 | 8.684 | 0.02549 | 151.1 | **−12,723.0** | 0.013 |
| *(stiff dig, `elastic_gradient=True`)* | **LQR** | 1467.76 | 498.91 | 0.04203 | 2.408 | 1.819 | 4.568 | 0.01777 | 153.9 | **−3,849.3** | 0.011 |
| | **ADRC** | 1467.76 | 523.61 | **0.03034** | **1.738** | **1.265** | **4.410** | 0.02703 | 158.7 | **−2,192.5** | 0.021 |
| | **CT** | 1467.76 | **477.51** | 0.08065 | 4.621 | 3.446 | 8.505 | **0.00246** | 150.5 | **−13,208.3** | 0.095 |
| **Historical Oracle** (`nominal_control=False`, true payload FF) | **PD** | 1381.44 | 508.31 | 0.01347 | 0.772 | 0.551 | 2.257 | 0.02541 | 154.1 | −719.5 | 0.011 |
| *(matches stale `rl/j1_l26.csv` & `rl/j1_ct.csv`)* | **LQR** | 1381.44 | 504.84 | 0.00856 | 0.490 | 0.345 | 1.453 | 0.01774 | 153.6 | −503.1 | 0.014 |
| | **ADRC** | 1381.44 | 509.27 | 0.01686 | 0.966 | 0.768 | 1.872 | 0.02719 | 155.0 | −923.9 | 0.019 |
| | **CT** | 1381.44 | **499.14** | **0.00456** | **0.261** | **0.179** | **0.962** | **0.00255** | 153.3 | **−395.2** | 0.076 |

*\*Computed with current `configs/27_j1_protocol.yaml` scales (`angle_rad = 0.013490`, `drive_kJ = 507.454`, `holds = 360`). Note all four current-default runs FAIL `payload_kg` eligibility (`1467.76` vs `1380.53 kg`, `rtol = 1e-6`).*

**Key Quantitative Takeaways from the Benchmark Matrix:**
1. **Energy vs Accuracy Tradeoff (With Fair Estimator):** Across nominal, payload-step, noisy, uncertain, and aggressive moves with `estimator=True`, **PD** uses **17–25% less gross actuator energy** (`298.2 kJ` vs LQR `360.0 kJ` vs ADRC `415.3 kJ`), **5–12× less relief clipping** (`0.12 s` vs `0.76 / 0.66 s`), and achieves **0.00°–0.44° overshoot**, while **LQR** achieves the best tracking (`RMSE 14.43°`, `P5 0.63°` on step, `0.03–0.24 cm` tip error) at `+20.7%` gross energy cost.
2. **ADRC's Niche & Liability:** When gravity feedforward is **blind** (`(a2)`, `(b2)`, and `nominal_control=True` clay cycle), ADRC decisively outperforms non-integral PD/LQR/CT (`0.18–0.35 cm` tip error vs `67–127 cm` droop!). However, whenever a payload estimator or integral term is available, ADRC pays a heavy penalty: **`4.3°–8.3°` overshoot**, **`+33% to +39%` higher gross energy**, **`+1.4–1.9 s` slower settling**, and **fragile light-load margins**!
3. **Compute Cost:** All classical controllers execute in **`0.011–0.201 ms/step`** (250×–4500× faster than the `50 ms` real-time budget), with the payload estimator adding `~0.14 ms/step` due to 3 `fd.G`/`fd.M` calls per step.

---

## 5. Robustness, Noise, Saturation & Anti-Windup Assessment

### 5.1 Sensor Noise Amplification (Lyapunov E3 + Simulation E4)

For realistic industrial IMU/encoder noise ($\sigma_q = 0.1^\circ = 1.745\text{ mrad}$, $\sigma_{\dot{q}} = 0.5^\circ/\text{s} = 8.727\text{ mrad/s}$ at `dt = 0.05 s`):
- **Analytic Direct & Closed-Loop Torque Noise (Mid-Lift Full Payload, `est=False`):**
  - **PD:** `6.37 kN·m` std (`kp * K_ref = 715.4 kN·m/rad`).
  - **LQR:** `10.24 kN·m` std (`K0 * K_ref = 1366.2 kN·m/rad`, `1.61×` PD).
  - **ADRC (`wo = 6.8 rad/s`):** Discrete ESO gains `L_obs = [0.6394, 4.2662, 9.578]` give a high-frequency angle-to-torque feedthrough gain of **`6,465.4 kN·m/rad`** (`9.0×` PD!), producing `11.28 kN·m` 1-step feedthrough std and **`13.70 kN·m`** closed-loop steady-state torque std (with disturbance estimate `z3` noise std `0.020 rad/s²`) — **purely from angle noise**, even with zero rate noise!
- **Payload Estimator Rate-Differentiation Amplification (`flex8dof_ctrl.py:95`):**
  - `m_raw = (tau_meas - Jn*(qd[1] - w0)/dt - g0)/dg` differentiates noisy `qd[1]` over `dt = 0.05 s`. At mid-lift ($J_n = 249,329$, $dg = 70.25\text{ N}\cdot\text{m/kg}$), $\sigma_{\dot{q}} = 0.5^\circ/\text{s}$ produces **`876.0 kg` raw mass noise std** (`~292.0 kg` after the `T_f = 0.2 s` LP filter), injecting ~20 kN·m of spurious gravity-FF jitter!
  - In closed-loop simulation **(c)**, total torque chatter `TauTV` jumps **`6.0×` on PD (`3.8→22.7 kN·m/step`)**, **`4.3×` on LQR (`7.1→30.8 kN·m/step`)**, and **`3.3×` on ADRC (`6.1→20.0 kN·m/step`)**, increasing gross energy by `+7.9 to +10.5 kJ` (`+2.6%–2.9%`) and causing valve-wear-inducing chattering.
- **CT Backward-Difference Noise & Lag:** Because `ComputedBoom` differentiates the *noiseless* reference velocity `vr`, its acceleration term has zero sensor noise (only `1.12 kN·m` noise from Coriolis `h(q, qd)` at cruise speeds), **but** backward differencing a known trapezoidal velocity profile creates an unnecessary `50 ms` phase lag at every acceleration corner.

### 5.2 Saturation, Relief Violations & Anti-Windup

1. **Dynamic Oil-Spring Over-Relief (`relief_cap = False` Default):** Even though `actuator_torque` clips commands at `323.62 bar` (`p['sat'] = True`), the dynamic oil spring `s = K(th - q) + D(thd - qd)` still rings above relief in **every** benchmark condition: `331.7–338.9 bar` with estimator, and up to **`389.3 bar`** (`+20.3%` over relief!) for blind LQR in **(a2)**. Enabling `relief_cap = True` raises `ValueError` when `elastic_gradient = True` (`flex8dof.py:261-262`), leaving no physically consistent way to enforce cylinder pressure limits with energy conservation!
2. **ADRC Residual Pump-Flow Saturation Windup:** `CTL-001` passes `applied_mean` (`actuator_torque`, post-relief) to `ADRCBoom.applied()`, eliminating catastrophic relief windup (`39.30° → 8.34°`). However, `flex8dof.py:257-258` subtracts `boom_losses(q, thd[1], p)` (including the `c_flow = 1e8` pump-flow throttle) **after** `actuator_torque`. During fast lifts hitting pump-flow saturation (`-22°→+52°`), the ESO never observes the throttle torque loss, winding up `z3` and producing **`8.34°` overshoot** and **`+254 kJ` (`+33.4%`)** extra gross energy vs PD.
3. **Lab 18 Sensitivity Oracle-Adaptation Bug (`rl/18_flex8dof_sensitivity.py:65-66`):** When perturbing link centers of mass `lc` by `±20%`, Lab 18 passes the perturbed plant `p` directly to `C.EconomicalPD(p, estimator=True)`, giving the controller exact oracle knowledge of the perturbed `lc` and masking real gravity/inertia model-plant mismatch!

### 5.3 Parameter Uncertainty & Estimator Singularity

- **Bulk Modulus −40% & Friction ×1.6 (Condition d):** PD (`0.00°` ov, `0.11 cm` tip, `300.2 kJ`) and LQR (`0.00°` ov, `0.09 cm` tip, `362.0 kJ`) show remarkable insensitivity (`<0.1 cm` tip drift, `<2 kJ` energy change), confirming that the `20 Hz` boom loop sits below the shifted oil-spring modes (`1.6–2.5 Hz`) at mid-lift. ADRC remains stable but retains `4.31°` overshoot and `416.5 kJ` energy.
- **Estimator Near-Vertical Singularity (`flex8dof_ctrl.py:94`):** `if abs(dg) > 1e-8:` is orders of magnitude too permissive. Whenever the bucket COM passes near vertical above the boom foot pin (`|dg| < 5 N·m/kg`), any `5–20 kN·m` inertial coupling or sensor error divides by `dg` and slams `m_hat` to `4572 kg` (`rl/j1_residual.csv` confirms `4572.0 kg` peak error at `min_abs_leverage = 0.00448`).

---

## 6. Missing Controller Experiments & Publication-Quality Benchmarking Methodology

To make the controller benchmark publication-grade for an M.Sc. thesis / IEEE Control Systems / Automation in Construction paper, the following missing baselines, protocol repairs, and experiments are required:

### 6.1 Missing Classical, Modern & Learning Baselines
1. **PID / Anti-Windup PI-D + Gravity FF (and PD + Properly Guarded Payload Estimator on L26/L27):** Currently L26/L27 has NO classical controller with integral action or payload estimation other than ADRC! Comparing ADRC and Residual SAC against a non-integral blind PD (`8.68°` peak droop) sets up a strawman baseline. Adding a clean **PID with back-calculation anti-windup** and **CyclePD + RLS/Kalman payload estimator** will immediately separate trivial static droop rejection from true dynamic/energy optimization.
2. **Gain-Scheduled / Inertia-Normalized LQR & ADRC:** Scaling $b_0(q, \hat{m}) = K_{\text{ref}} / M_{22}(q, \hat{m})$ (or $b_0(q)$ using empty inertia + scheduled gain) eliminates the `3.83×` inertia mismatch that crashed ADRC's empty-dig delay margin to `43.6 ms` and $M_s$ to `3.43`.
3. **True Computed Torque (Inertia-Decoupled, Analytical Trapezoid $\ddot{q}_{\text{ref}}$ + Integral/Observer Term):** Replace causal backward difference with analytical $\ddot{q}_{\text{ref}}(t)$ from `Y.Reference`, multiply feedback by $M_{22}(q, \hat{m})$, and add integral/payload estimation.
4. **4-Axis Coordinated MIMO Control (MPC / MIMO LQR / MIMO PD+FF):** Currently swing, arm, and bucket are hardwired to an idealized continuous `actuator_loop` (`Kp = 0.5 K`, `Kd = 0.9·2√(...)`) that runs at continuous ODE tolerances (infinite bandwidth!) while only the boom is sampled at `20 Hz`. A publishable excavator control study must eventually place all 4 axes on realistic sampled valve/pressure control (including coordinated `dig` control!).
5. **Tracking Differentiator (TD) / Reference Governor for ADRC:** Eliminates the `4.3°–8.3°` step overshoot on large boom moves without sacrificing disturbance rejection.

### 6.2 Publication-Quality Benchmarking & L27 RL Redesign Protocol
1. **Freeze & Re-Verify Plant + Supply Feasibility First (Gate 2):** Resolve the `494 L/min` dig flow shortfall (WS02-01) and freeze a single canonical plant (`bucket_L=1.802`, `elastic_gradient=True`, consistent `SWING_CRACK_PA = 269.683 bar`, realistic flow/relief physics) before running ANY multi-seed RL training.
2. **Regenerate All J1 Controller Baselines & Protocol Scales Simultaneously:** Recompute `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv`, and `configs/27_j1_protocol.yaml` (`angle_rad`, `drive_kJ`, `terminal_rad`, `peak_deg`, `payload_kg`) from the EXACT same frozen plant and baseline controller (preferring a well-tuned classical baseline with integral/estimator compensation, NOT an `8.68°`-droop blind PD!).
3. **Fix L27 RL MDP Formulation:**
   - Set **`gamma = 0.99`** (or `0.995`) in SAC (or include normalized `time_to_go` if strictly undiscounted finite-horizon policy gradient / PPO is used).
   - Augment the observation space with **measurable physical signals** (cylinder pressures $p_{\text{boom}}, p_{\text{arm}}, p_{\text{bkt}}, \Delta p_{\text{swg}}$ — which restore `16/16` Gramian observability and immediately expose payload — plus boom tracking integral error or 3-step observation history).
   - Replace the kinked `residual(base, a, lo, hi)` with a **smooth, symmetric, bounded authority** $\tau_{\text{cmd}} = \text{clip}(\tau_{\text{base}} + \Delta\tau_{\max}\, a,\, \tau_{\min},\, \tau_{\max})$ with explicit slew-rate penalty/limit $|\Delta u_k|$.
   - Enable **domain randomization** during training (`initial_boom_span_rad > 0`, randomized soil parameters / payload density, sensor noise, `beta` ±30%, friction ±30%) and evaluate on held-out soils (`sand`, `gravel`) + disturbed clay across **≥5 seeds** with bootstrapped confidence intervals.
4. **Standardized 6-Condition Stress Matrix for Every Reported Controller:** Require every thesis controller table to report all metrics across: (1) nominal loaded, (2) empty-to-full payload step, (3) realistic sensor noise ($\sigma_q = 0.1^\circ, \sigma_{\dot{q}} = 0.5^\circ/\text{s}$), (4) hydraulic compliance/friction uncertainty (`beta -40%, fric ×1.6`), (5) input transport delay (`1–2` samples, `50–100 ms`), and (6) saturated aggressive step / full multi-soil cycle — reporting RMSE, MAE, p95, settling, overshoot, gross positive energy, peak pressures/pin forces, violation duration, and compute time.

---

## 7. Findings Register

### W06-01 — Stale `configs/27_j1_protocol.yaml` & J1 CSVs After `nominal_control=True` Break L27 Eligibility and Invert Controller Rankings
- **Severity:** **P0**
- **Location:** `configs/27_j1_protocol.yaml:5-10`, `tools/j1_protocol.py:30-31, 232-236`, `tools/j1_energy.py:64`, `dx300sim/j1_cycle_env.py:92,96`, `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv`, `rl/j1_pilot.csv`, `rl/j1_pilot_pd.csv`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E4**
- **Reproduction:** Run `.venv/bin/python -m tools.j1_verify` and `ws06_fair_benchmark.py` Part B. Observed: `payload_kg = 1467.763 kg` (vs `configs/27_j1_protocol.yaml:9` `1380.526 kg`, `mass_rtol = 1e-6`), `rms_rad = 0.07910` (vs `angle_rad = 0.01349`), `peak_boom_deg = 8.684°` (vs `2.247°`), `reward = -12723.0` (`-12378` tracking vs `-345` energy = `35.9:1` skew). Under `nominal_control=True`, clay RMS ranking is `ADRC (1.74°) < LQR (2.41°) < PD (4.53°) < CT (4.62°)`; stale `rl/j1_common.csv` claims `CT (0.97° peak) < LQR (1.45°) < PD (2.25°) < ADRC (2.50°)`.
- **Consequences:** (1) `tools/j1_protocol.py:235` eligibility check `ok` is permanently `False` for every policy (plateau convergence can never trigger); (2) L27 reward ignores energy (`35.9:1` tracking dominance) and trains RL merely to learn a static gravity offset; (3) all committed J1 controller tables contradict current code.
- **Recommended Fix:** Upgrade the L26/L27 baseline to a physically realistic non-oracle controller (e.g., PD + integral/estimator), regenerate `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv`, and atomically update `configs/27_j1_protocol.yaml` scales with an automated consistency check in `tools/j1_verify.py` asserting zero-residual `ok == True` and `tracking_cost ≈ drive_cost`.
- **Acceptance Criteria:** `tools/j1_verify.py` verifies `ok == True`, `abs(tracking_cost / drive_cost - 1.0) < 0.05`, and exact parity with freshly regenerated `rl/j1_l26.csv` and `rl/j1_ct.csv`.
- **Dependencies:** Gate 2 frozen plant & WS02-01 dig flow feasibility.
- **Responsible Agent:** Control Engineer + RL Engineer.

### W06-02 — ADRC Fails Industrial Stability Margins at Empty Dig (`PM = 21.5°`, `GM = 5.19 dB`, `DM = 43.6 ms < 1 sample`, `M_s = 3.43`) & Destabilizes at High Bandwidth
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof_ctrl.py:138-172`, `dx300sim/flex8dof_cycle.py:295-325`, `tests/test_j1_controls_v2.py:15`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws06_linearize_stability.py` and `ws06_modes_and_margins.py`. On the exact 20-state discrete closed-loop flexible plant (`dt = 0.05 s`): at empty dig ($M_{22} = 102,300 = 0.41\,J_b$), ADRC (`wc=1.7, wo=6.8`) yields `GM = 5.19 dB`, `PM = 21.53°`, `DM = 43.6 ms` (`< 50 ms` hold), `M_s = 3.43`, `M_t = 2.90`. At `mid_lift` with `wc = 10, wo_ratio = 4..8`, closed-loop spectral radius is `|z| = 1.0635..1.2322 > 1` (unstable!), even though `test_j1_controls_v2.py:15` uses `wc=10, wo_ratio=5` open-loop. At extended reach full payload, the `1.17 Hz` (`7.37 rad/s`) oil-spring mode coincides with `wo = 6.80 rad/s`.
- **Consequences:** Any single-sample transport/CAN/valve delay (`50 ms`) destabilizes ADRC during empty-bucket digging/return; rigid-model pole-placement claims do not hold on the flexible hydraulic plant.
- **Recommended Fix:** Schedule $b_0(q, \hat{m}) = K_{\text{ref}} / M_{22}(q, \hat{m})$ (or lower-bound $b_0$ conservatively toward empty-bucket inertia so true gain never exceeds `1.2×` design gain), cap `wo` safely below the lowest hydraulic oil-spring mode ($\omega_o \le 0.5\,\omega_{\text{hyd,min}}$) or add a notch/low-pass filter, and add closed-loop flexible-plant margin regression tests (`M_s <= 2.0`, `PM >= 45°`, `GM >= 6 dB`, `DM >= 100 ms`) across all 6 pose×payload corners.
- **Acceptance Criteria:** Automated pytest verifies closed-loop `max|z| < 1`, `GM >= 6 dB`, `PM >= 45°`, `DM >= 100 ms`, and `M_s <= 2.0` across dig/mid-lift/extended × 0/2286 kg.
- **Dependencies:** Finalized `beta` / `Vh` compliance parameters (WS02-07).
- **Responsible Agent:** Control Engineer.

### W06-03 — ADRC Anti-Windup (`CTL-001`) Omits Pump-Flow Throttle Losses (`c_flow = 1e8`), Leaving `8.34°` Overshoot & `+33.4%` Energy Waste
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof_ctrl.py:34-36, 160-161, 228-229`, `dx300sim/flex8dof_cycle.py:179-180, 313-314`, `dx300sim/flex8dof.py:256-258`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E4**
- **Reproduction:** Run `ws06_fair_benchmark.py` Condition (e) (`-22°→+52°` lift, full payload, `est=True`). Without `applied()`: `39.30°` overshoot, `1267.4 kJ` gross energy. With `applied()` (`CTL-001`): still `8.34°` overshoot, `6.55 s` settling, `1015.0 kJ` gross energy (vs PD `0.01°`, `4.64 s`, `760.7 kJ`). Inspect `flex8dof_ctrl.py:35`: `applied_mean` calls `F.actuator_torque` (before `boom_losses` in `flex8dof.py:258`).
- **Consequences:** Whenever the boom saturates the hydraulic pump flow limit, the ESO mistakes flow-throttle torque deficit for external load disturbance, winds up `z3`, and causes severe overshoot and wasted energy.
- **Recommended Fix:** Feed net effective actuator torque (or link spring torque `s[1]` / conditional-integration clamping of `z3` during flow or relief saturation) into `applied()`, and add a Tracking Differentiator (rate/accel-limited reference profile) for step inputs.
- **Acceptance Criteria:** On the `-22°→+52°` step, ADRC overshoot drops below `1.5°`, settling below `5.0 s`, and gross energy within `10%` of PD.
- **Dependencies:** WS02-01/WS02-09 pump-flow model resolution.
- **Responsible Agent:** Control Engineer.

### W06-04 — L27 Off-Policy SAC Uses `gamma = 1.0` on a Clock-Free POMDP (`rank 13/16` Observability) with `learning_starts = 100`
- **Severity:** **P1**
- **Location:** `configs/27_j1_protocol.yaml:17-25`, `dx300sim/j1_cycle_env.py:47-53`, `tools/j1_protocol.py:138-149`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Inspect `configs/27_j1_protocol.yaml:19-20` (`gamma: 1.0`, `learning_starts: 100`) and `dx300sim/j1_cycle_env.py:53` (16-ch `[q, qd, qr, vr]`, no clock, no pressure/oil states, no payload). Run `ws06_linearize_stability.py` Section 2: `[q, qd]` on the L27 subplant has Gramian observability rank `13/16` (`cond = 2.52e13`); adding normalized cylinder pressures restores full rank `16/16` (`cond = 3.64e9`).
- **Consequences:** Without `time_to_go`, finite-horizon undiscounted Q-values (`gamma = 1.0`) are non-stationary functions of unobservable remaining horizon, breaking Bellman contraction in off-policy TD learning and inducing Q-divergence/instability over 270 episodes. Without pressure sensors or observation history, memoryless `MlpPolicy` cannot distinguish loaded vs empty bucket or spring deflection. Updating at step `100` trains critic/actor on only the first `35%` of Episode 1 (`lift_swing` only).
- **Recommended Fix:** (1) Set `gamma: 0.99` (or `0.995`); (2) include measurable cylinder pressures `p / p_rel` (and/or boom integral error / short observation stack) in `CycleEnv.obs()`; (3) set `learning_starts >= 2 * decisions` (`>= 568` steps = 2 full episodes).
- **Acceptance Criteria:** L27 observation suite achieves full `16/16` subplant observability; multi-episode SAC training shows bounded Q-values and monotonic evaluation improvement over a properly scaled baseline.
- **Dependencies:** W06-01, W06-05.
- **Responsible Agent:** RL Engineer + Control Engineer.

### W06-05 — L27 Residual Action Mapping Has a `1.88×` Slope Discontinuity at `a = 0`, Zero Slew Limiting, and Deterministic Single-Trajectory Training
- **Severity:** **P1**
- **Location:** `dx300sim/j1_cycle_env.py:16-18, 91-93`, `configs/27_j1_cycle.yaml:9-10`, `tools/j1_protocol.py:47-65`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws06_modes_and_margins.py` Section 3: across the 284 controlled holds of the clay cycle, `d(tau)/da` at `a = 0+` ranges `[364.3, 706.1] kN·m` vs `a = 0-` `[490.1, 793.4] kN·m` (mean `1.30×`, max **`1.88×` kink** right at `a = 0`). Inspect `configs/27_j1_cycle.yaml:9`: `initial_boom_span_rad: 0.0` (100% deterministic reset, single soil `clay`, zero noise/uncertainty).
- **Consequences:** (1) Kinked piecewise-linear action Jacobian at `a = 0` biases SAC's symmetric Gaussian exploration toward negative (lowering) torque impulses; (2) full `±100%` headroom with zero slew limit permits instant `1400+ kN·m` torque reversals in `50 ms`, exciting hydraulic oil-spring resonances; (3) deterministic single-trajectory training encourages open-loop memorization rather than generalizable feedback control.
- **Recommended Fix:** Replace `residual(base, a, lo, hi)` with smooth symmetric authority `np.clip(base + alpha_max * K_ref * a, lo, hi)` (e.g., `alpha_max = 0.35–0.50`) plus an action-rate penalty `w_du * (a_k - a_{k-1})^2` or torque slew bound; enable domain randomization (initial pose span, soil/payload variation, sensor noise) during training.
- **Acceptance Criteria:** Action Jacobian `d(tau)/da` is continuous across `a = 0` (asymmetry ratio `1.00×` inside unsaturated bounds); trained policy generalizes to held-out `sand`, `gravel`, and noisy/perturbed clay without pressure violations.
- **Dependencies:** W06-01, W06-04.
- **Responsible Agent:** RL Engineer.

### W06-06 — Payload Estimator Suffers Near-Vertical Blowup (`|dg| > 1e-8`), Severe Rate-Noise Amplification (`876 kg` raw std), Coupling Bias, and Hardcoded `m_bucket`
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof_ctrl.py:69-98`, `rl/j1_residual.csv:7,25,43`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E4**
- **Reproduction:** Run `ws06_linearize_stability.py` Section 4 and `ws06_fair_benchmark.py` Condition (c). At $\sigma_{\dot{q}} = 0.5^\circ/\text{s}$, `Jn*(qd[1]-w0)/dt/dg` produces `876 kg` raw std (`292 kg` filtered), multiplying PD torque chatter `6.0×` (`3.8→22.7 kN·m/step`) and LQR chatter `4.3×` (`7.1→30.8 kN·m/step`). Inspect `flex8dof_ctrl.py:69,94`: `m_bucket=1120.0` hardcoded (ignores `p['bucket_empty_kg']`), `abs(dg) > 1e-8` lets `min_abs_leverage = 0.00448` blow up `m_hat` to `4572 kg` (`rl/j1_residual.csv:43`), and `h(q, qd)`, `M[1, j] qdd_j`, `stiffness_gradient`, and midpoint pose are omitted.
- **Consequences:** Estimator destabilizes or saturates feedforward during near-vertical poses or noisy measurements, degrading PD/LQR smoothness and energy efficiency; B1 historical rankings (`rl/b1_summary*.csv`) remain stale and `rl/j1_b1.csv` fails historical replay on move 70.
- **Recommended Fix:** (1) Default `m_bucket` from `p.get('bucket_empty_kg', p['m'][2])`; (2) raise the observability freeze threshold to `abs(dg) >= 5.0 N·m/kg` (or weight RLS covariance by `dg^2`); (3) evaluate `g0, dg, Jn` at step midpoint `(q0 + q)/2` and subtract Coriolis `h[1]` + `stiffness_gradient[1]`; (4) replace raw backward-diff `(qd-w0)/dt` with an integral-momentum / filtered-regressor Recursive Least Squares (RLS) or Kalman payload estimator (zero acceleration differentiation!).
- **Acceptance Criteria:** Under $\sigma_q=0.1^\circ, \sigma_{\dot{q}}=0.5^\circ/\text{s}$, payload estimation RMSE drops below `100 kg`, near-vertical moves never exceed `2500 kg`, and torque chatter `TauTV` drops by `>50%`.
- **Dependencies:** None (self-contained in `flex8dof_ctrl.py`).
- **Responsible Agent:** Control Engineer.

### W06-07 — Confounded & Unfair P1 Controller Benchmark (`rl/20_p1_summary_final.csv`)
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof_env.py:85, 104, 129`, `rl/17_flex8dof_bc.py:36-49`, `rl/20_p1_summary.py:45-72`, `rl/20_p1_summary_final.csv`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Inspect `flex8dof_env.py:104` (`base_gains=(1.5, 1.0)` vs Economical PD `(0.8, 0.8)`), `flex8dof_env.py:85` (Plain SAC `w_energy * u^2` static gravity penalty vs Residual SAC `w_energy * P_W / P_REF_W`), and `rl/17_flex8dof_bc.py:46` (3-state obs `[q2, qd2, e]` over random payload `0..2286 kg`). Compare with `rl/20_p1_summary_final.csv` (`BC` 78% miss, `Plain SAC` 30.3% miss, `Residual SAC` 4.39–6.54 cm & 148–156 kJ vs `Economical PD` 0.47 cm & 142.2 kJ).
- **Consequences:** Thesis P1 claims that "PD beats Residual SAC / Plain SAC / BC" are severely confounded by mismatched base controllers, a broken static-droop reward in Plain SAC, and an unobservable-payload handicap in BC (plus legacy `bucket_L=1.60`, `elastic_gradient=False`).
- **Recommended Fix:** Clearly disclose these confounders for frozen P1 historical results, and for any new/revised comparison match all controllers on identical physical plant (`bucket_L=1.802, elastic_gradient=True`), identical base PD `(0.8, 0.8)`, power-based (non-static-droop) energy reward, and matched payload observability (e.g., adding `m_hat` or boom pressure to BC/SAC).
- **Acceptance Criteria:** Zero-action Residual SAC matches Economical PD to `<1e-6`; BC with matched payload/pressure observation achieves `<5%` miss rate; Plain SAC with power-based energy reward eliminates static droop bias.
- **Dependencies:** W06-06.
- **Responsible Agent:** RL Engineer + Control Engineer.

### W06-08 — `ComputedBoom` (CT-1) Suffers Unnecessary `50 ms` Lag, Lacks Inertia Decoupling & Integral/Estimator Action, and Fails Under `nominal_control=True`
- **Severity:** **P2**
- **Location:** `tools/j1_ct.py:9-40`, `rl/j1_ct.csv`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E4**
- **Reproduction:** Inspect `tools/j1_ct.py:36-39` and run `ws06_fair_benchmark.py` Part B. Backward difference `(vr - ref(max(0, t-dt))[1])/dt` delays reference acceleration by `50 ms`; feedback `self.base.boom(...)` is NOT scaled by $M(q)$; under `nominal_control=True`, CT degrades from `0.26°` RMS (`0.96°` peak) to **`4.62°` RMS (`8.51°` peak — worst of all 4 controllers!)**.
- **Consequences:** CT-1 neither represents true Computed-Torque control nor competes fairly under non-oracle payload conditions, while stale `rl/j1_ct.csv` still reports `0.970°` peak.
- **Recommended Fix:** Expose exact analytical piecewise-constant acceleration `qdd_ref(t)` from `Y.Reference` (causally known from the planned motion profile!), scale feedback by `M[1,1](q, m_hat) / J_nom`, pair with payload estimation or integral action, and regenerate `rl/j1_ct.csv`.
- **Acceptance Criteria:** Causal analytical-accel CT with estimator/integral achieves `<1.5°` peak boom error on clay without oracle payload and eliminates the 1-step acceleration lag.
- **Dependencies:** W06-01, W06-06.
- **Responsible Agent:** Control Engineer.

### W06-09 — L26/L27 Excludes `32.1%` of Cycle Energy & All Soil-Cutting Physics (`dig`) and Leaves 3 of 4 Axes on Idealized Continuous Loops
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof_cycle.py:117-122, 174`, `dx300sim/j1_cycle_env.py:83, 95-99`, `tools/j1_protocol.py:47-65`, `rl/26_cycle_controllers.csv:14-19`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Run `tools/j1_verify.py`: `shared_holds = 76 / 360` (`21.1%` time), `shared_kJ = 155.87 / 486.00 kJ` (`32.1%` energy). Inspect `rl/26_cycle_controllers.csv`: without `stiff_boom=("dig",)`, sampled boom PD/LQR/ADRC collect only `19 / 119 / 228 kg` of clay vs `1381 kg` in `*_dig`. Meanwhile swing, arm, and bucket run continuous-time `actuator_loop` (`Kp = 0.5 K`) at ODE precision.
- **Consequences:** Controller comparisons on L26/L27 only evaluate 1-axis free-air boom transport (`lift_swing`, `dump`, `swing_back`) while the hardest, most energy-intensive phase (`dig`) and 3 of 4 actuators are completely shielded by an idealized continuous loop that violates real `494 L/min` flow limits.
- **Recommended Fix:** Explicitly scope current L26/L27 as **free-air boom transport benchmarks** in thesis text; for full-cycle excavation control claims, introduce sampled actuator-level or impedance/admittance digging control across boom, arm, and bucket under realistic `494 L/min` flow limits.
- **Acceptance Criteria:** Thesis scope statement distinguishes free-air boom benchmark vs full-cycle digging control; future MIMO cycle benchmark controls all 4 axes at realistic sample rate (`50–100 Hz`) through the dig segment.
- **Dependencies:** WS02-01 (flow-feasible dig trajectory).
- **Responsible Agent:** Control Engineer + Dynamics Engineer.

### W06-10 — Lab 18 Sensitivity Analysis Passes Perturbed `lc` to Controller (Oracle Adaptation Bug)
- **Severity:** **P2**
- **Location:** `rl/18_flex8dof_sensitivity.py:31-67`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Reproduction:** Inspect `rl/18_flex8dof_sensitivity.py:65-66`: `p = make(param, factor, payload); m, _ = C.run_move(p, C.EconomicalPD(p, estimator=True), s, tg)`. Both `ctrl` and `run_move` use the perturbed `p` (so `fd.G(q, P0)` and `fd.M` inside `EconomicalPD` receive the true perturbed `lc`!).
- **Consequences:** Sensitivity rows for `lc` (`±20%` link center-of-mass uncertainty) in `rl/18_flex8dof_sensitivity.csv` measure performance of a *re-calibrated* controller on a changed machine, not robustness of the *nominal* controller to COM modeling error.
- **Recommended Fix:** Separate `p_true = make(param, factor, payload)` from `p_nom = make('nominal', 1.0, payload)` and pass `p_nom` to the controller's internal model (`fd.G`, `fd.M`) when evaluating parametric uncertainty.
- **Acceptance Criteria:** New sensitivity test passes `p_nom` to controller and `p_true` to `F.dyn`, accurately quantifying model-plant mismatch error for `lc`, `beta`, `Fc_cv`, `Vh`, `I1`, and `J_act`.
- **Dependencies:** None.
- **Responsible Agent:** Control Engineer.

### W06-11 — Dynamic Oil-Spring Over-Relief (`331–389 bar`) and `elastic_gradient` / `relief_cap` Mutual Exclusion
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof.py:241-243, 260-263`, `dx300sim/j1_cycle_env.py:30`, `tools/j1_energy.py:64`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E4**
- **Reproduction:** Run `ws06_fair_benchmark.py` Part A: with `elastic_gradient=True, relief=True, relief_cap=False`, peak boom pressure reaches `331.7–338.9 bar` across nominal/noisy moves and **`389.3 bar`** (`+20.3%` above `323.62 bar` relief!) on blind LQR `(a2)`. Setting `relief_cap=True` raises `ValueError("Conservative stiffness requires unclipped elastic torque")` (`flex8dof.py:262`).
- **Consequences:** Controllers cannot be simultaneously audited for mechanical energy conservation (`elastic_gradient=True`) and hard cylinder pressure safety (`<= 323.62 bar`), distorting pressure-violation metrics in `Protocol` (`violation_holds`) and boom-move benchmarks.
- **Recommended Fix:** Coordinate with WS02-03 to replace static spring clipping with physical two-chamber compressible pressure ODEs and continuous relief-valve discharge dynamics (which naturally conserve energy via relief heat dissipation while enforcing pressure limits).
- **Acceptance Criteria:** Hard pressure bounds (`<= 323.62 bar + reg_band`) and exact energy balance hold simultaneously in all controller benchmarks.
- **Dependencies:** WS02-03.
- **Responsible Agent:** Hydraulics Engineer + Control Engineer.

### W06-12 — Minor Code Hygiene & Guard Gaps in Control Modules (`payload_step` Grid Silently Skipped, Dead ADRC Attributes, `CycleADRC` Velocity Initialization)
- **Severity:** **P3**
- **Location:** `dx300sim/flex8dof_ctrl.py:153-154, 166, 219`, `dx300sim/flex8dof_env.py:66`, `dx300sim/flex8dof_cycle.py:306, 319`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Reproduction:** Inspect (1) `flex8dof_ctrl.py:219` and `flex8dof_env.py:66`: `abs(k*dt - payload_step[0]) < 1e-9` silently drops any `payload_step[0]` not on the `0.05 s` grid; (2) `flex8dof_ctrl.py:153-154` / `flex8dof_cycle.py:306`: unused `self.beta` and `self.n_sub` retained after discrete ESO refactor; (3) `flex8dof_ctrl.py:166` (`z[1] = 0.0`) vs `flex8dof_cycle.py:319` (`z[1] = x[5]`, silently reading velocity sensor).
- **Consequences:** Silent misconfiguration risk if callers pass e.g. `payload_step=(5.02, 2286)`; misleading docstrings and dead attributes on `ADRCBoom`/`CycleADRC`.
- **Recommended Fix:** Validate `payload_step[0]` is a valid grid point (or trigger once on `t >= t_step`); remove/deprecate dead `beta`/`n_sub` attributes; unify `ADRCBoom`/`CycleADRC` observer initialization and document exact sensor inputs (`q2` only vs `[q2, qd2]` at `t=0`).
- **Acceptance Criteria:** Non-grid `payload_step` raises `ValueError` or fires accurately at first crossing; zero dead controller attributes; unit tests cover both.
- **Dependencies:** None.
- **Responsible Agent:** Software Engineer + Control Engineer.

---

### Prioritized Correction Roadmap (Workstream 06)

| Priority | Action Item | Linked Findings | Concrete Target Outcome |
|---:|---|---|---|
| **1 (Immediate / P0 Blocker)** | **Fix L26/L27 Baseline, Regenerate J1 CSVs & Re-Normalize `configs/27_j1_protocol.yaml`** | W06-01, W06-08 | Add integral / guarded-estimator baseline for non-oracle cycles; regenerate `rl/j1_l26.csv`, `rl/j1_ct.csv`, `rl/j1_common.csv`; update `configs/27_j1_protocol.yaml` so zero-residual passes `ok == True` with balanced `1:1` tracking/energy scaling. |
| **2 (High / Control Safety)** | **Fix ADRC Stability Margins ($b_0(q)$ Scheduling) & Pump-Flow Anti-Windup** | W06-02, W06-03 | Restore `GM >= 6 dB`, `PM >= 45°`, `DM >= 100 ms`, `M_s <= 2.0` at empty dig; feed net post-throttle torque (or conditional integration) into ESO to cut aggressive-step overshoot from `8.34°` to `<1.5°`. |
| **3 (High / RL Readiness)** | **Repair L27 MDP & SAC Protocol Before Lifting L27 HOLD** | W06-04, W06-05 | Change `gamma` to `0.99`, add normalized pressure/integral observations (`16/16` observability), replace kinked `residual()` with smooth symmetric bounded residual + slew penalty, set `learning_starts >= 568`, and enable domain randomization. |
| **4 (High / Estimation)** | **Upgrade Payload Estimator to Guarded Integral-Momentum / RLS Form** | W06-06, W06-10 | Raise vertical leverage guard (`|dg| >= 5 N·m/kg`), eliminate raw rate differencing (`876 kg` noise std), fix `m_bucket` hardcoding and Lab 18 oracle-`lc` sensitivity bug, and regenerate B1 summary tables. |
| **5 (Medium / Benchmark Fairness)** | **Publish Fair Multi-Condition Benchmark & Scope Boundaries** | W06-07, W06-09, W06-11, W06-12 | Document P1 historical confounders and L26/L27 free-air boom scope; adopt the 6-condition stress matrix (nominal, payload step, noise, uncertainty, delay, aggressive/cycle) across all candidate controllers once WS02 hydraulics are frozen. |
