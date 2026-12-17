# Workstream 02 — Hydraulic Engineering Comprehensive Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Workstream:** 02 — Hydraulic Engineering (Mobile Hydraulics & Fluid Power)  
**Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Prior Audit Baseline:** `199421d` (with 7 Codex commits `38d7373..70163d6` independently verified)  
**Audit Method:** Direct source inspection, cross-platform parameter reconciliation (Python `dx300sim/`, MATLAB `matlab/flex8dof/`, Simscape Fluids `matlab/excavator3d/` & `matlab/lab09b2/`), and independent Python execution via `.venv/bin/python` (read-only against repo source/results).

---

## 1. Executive Summary & Audited Repository State

### 1.1 Verdict

The repository does **not** currently implement a physically validated or OEM-calibrated DX300LCA hydraulic model. Instead, it contains **four distinct hydraulic abstraction layers** that do not share consistent parameters, boundary conditions, or loss mechanisms:

1. **Python 8-DOF Flexible-Joint Surrogate (`dx300sim/flex8dof.py`, `dx300sim/j1_cycle_env.py`):** A mechanical-domain oil-spring model (`beta = 1.5 GPa`, `Vh = 3 L`) with static pump-side torque clipping (`p['sat']`), single-chamber signed equivalent pressure (`p_equiv = F / A`), boom-only Coulomb/viscous friction (`boom_losses`), and **no default multi-actuator pump flow or diesel power limit**.
2. **Python J1 Shared-Supply Screen (`dx300sim/j1_hydraulics.py`, `tools/j1_screen.py`):** An opt-in, steady-state, lossless-manifold pooled flow/power allocator (`dispatch`, `supply_state`) added in commits `38d7373..70163d6`. It is **disabled by default** in `flex8dof.py`, `configs/27_j1_cycle.yaml`, `tools/j1_energy.py`, and all `rl/21..26` labs.
3. **Full-Machine Simscape Fluids Model (`matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m`):** A MathWorks reference model partially patched with DX300 cylinder bores/rods, while retaining **non-DX300 generic defaults** for pump displacement (`525 cc/rev` vs `140 cc/rev`), stick/bucket/boom strokes (`1500/1000/1450 mm` vs `1755/1150/1440 mm`), swing motor/gearbox (`180 cc/rev`, `ig = 270` vs `194.5 cc/rev`, `ig = 129.29`), relief settings (`350/260/400 bar`), lossless pumps (`eta_m = 1.0`, zero leakage), and no torque-limiting pump regulator.
4. **Boom-Only Simscape Fluids Model (`matlab/lab08a/`, `matlab/lab09b2/`):** Single-axis equivalent boom cylinder with constant-flow source (`494 L/min`), `330 bar` relief (not `323.62 bar`), `1.450 m` stroke (LC-5/-7), isothermal oil, and no regeneration/counterbalance valve — which already exposed severe rod-side cavitation (`81.5%` of boom-down move) and relief dumping (`132.14 kJ`, `89.4%` open when meter-out damped).

### 1.2 Critical Audit Headlines (Independently Reproduced E3)

- **P0 — Unconstrained J1 Cycle Violates DX300LCA Dual-Pump Capacity Across All Three Soils:** Independent screening of the nominal `CycleEnv` trajectory (`configs/24_flex8dof_cycle_fast.yaml` + `configs/27_j1_cycle.yaml`) proves that total kinematic inlet flow exceeds the DX300LCA `494 L/min` dual-pump rating (and even the K5V140DT `532 L/min` geometric limit at 1900 rpm) during digging in **all three soils**: **611.46 L/min** in clay (`+23.8%`, crossing `494 L/min` at `t = 0.975 s`), **552.44 L/min** in sand (`+11.8%`), and **652.35 L/min** in gravel (`+32.1%`). Enabling `supply` with `reject_shortfall=True` aborts the clay cycle at hold 19 (`t = 0.95 s`).
- **P1 — Non-Strict `supply_state` Violates Kinematic Continuity and Bypasses Overrunning Flow Limits:** With `reject_shortfall=False`, torque derating does not constrain actuator velocity `thd`: kinematic demand still breaches `494 L/min` (`508.01 L/min` by `t = 1.40 s`), and on overrunning loads (`torque * speed <= 0`) `supply_state` returns unmodified torque even at `944.92 L/min` demand while disabling `boom_losses`'s flow throttle.
- **P1 — Default `relief_cap=False` Allows Oil-Spring Pressures Above Relief, While `relief_cap=True` Conflicts with `elastic_gradient=True`:** Under `sat=True, relief_cap=False` (default in `flex8dof.py`, `CycleEnv`, `j1_energy.py`), a boom full-relief step (`u = +1`) rings to **340.69 bar** (`+17.08 bar` above `323.62 bar`), retraction (`u = -1`) rings to **−357.88 bar** (`+34.26 bar` over), and closed-valve rock strikes spike arbitrarily above relief. Enabling `relief_cap=True` raises `ValueError` when `elastic_gradient=True`, and lacks pressure states, discharge flow, and relief heat accounting.
- **P1 — Single-Chamber Equivalent Pressure Masks Backpressure, Cavitation, and Relief Heat:** Python's `p_equiv = F / A` assumes zero opposite-chamber pressure. In `lab09b2` damped boom lowering (`p_cap_mean = 241.34 bar`, `p_rod_mean = 245.34 bar`, `886.41 kJ` pump energy, `132.14 kJ` relief dump), Python's formula would report a benign **109.0 bar** and negative mechanical work (`−573.0 kJ`).
- **P1 — Simscape `Excavator_Init_Params.m` Retains Non-DX300 Defaults & Unregenerated Fluids Runs:** Commit `374c703` fixed only `stickValve.AtoTOrificeAreaVector`, leaving `maxPumpDisp = 525 cc/rev` (`3.75×` K5V140DT), `swingGearRatio = 270` (`2.09×` LCA, yielding `208.6 kN m` swing torque vs `107.9 kN m`), generic strokes (`1500/1000/1450 mm`), `fcnPRV = 400 bar`, and lossless unregulated pumps (`288.28 kW` in `runs/j1_rated.csv`, `1.96×` the `147.10 kW` diesel rating; `544.07 kW` in `rl/j1_fluids.csv`). None of the Simscape Fluids runs were rerun after the `stickValve` fix.
- **P2 — Independent-Pressure Power Pooling Underestimates Multi-Actuator Metering Losses by 6–37%:** `j1_hydraulics.dispatch` sums `p_i * Q_i` independently; modeling realistic 2-bank shared pressure or single-rail pressure increases clay/sand/gravel cycle hydraulic energy by `+6.2%` to `+8.4%` (2-bank) and `+32.0%` to `+37.4%` (single-rail), before adding spool margins, pilot/auxiliary loads, or pump efficiency.
- **P2 — Oil-Spring Stiffness (`beta = 1.5 GPa`, `Vh = 3 L`) & Stale `D` Matrix:** Realistic entrained-air bulk modulus (`0.7–1.2 GPa`) and hose volume (`3–8 L`) reduce boom stiffness by up to `65.4%` and lower coupled natural frequencies by `32–47%`. Furthermore, `p['D']` is computed once at empty bucket `M0` and never updated with payload, reducing arm effective damping ratio from `0.050` to `0.0209` under full 2286 kg load.

### 1.3 Audited Repository State & External Evidence Boundaries

- **Git HEAD:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` on `codex/j1-corrections` (dirty working tree has `M runs/runs.csv` and untracked legacy/J1 artifacts; no files were modified by this audit).
- **Hydraulic pytest regression subset executed (E3):**  
  `.venv/bin/python -m pytest -q tests/test_j1_supply.py tests/test_j1_screen.py tests/test_j1_balance.py tests/test_j1_energy_audit.py tests/test_j1_pump.py tests/test_flex8dof_pump.py tests/test_j1_external.py` → **25 passed in 130.89 s**.
- **Inaccessible External Evidence (outside audit sandbox):**
  - Thesis Hub / Google Drive documents (`R01–R09`)
  - Local external directory `/home/ahmed/ahmed/SETUPO/`
  - Raw OEM PDFs not stored in-repo (cited via URLs/hashes in `docs/j1_sources.csv` and parameter tables in `docs/j1_parameters.csv` / `docs/j1_evidence.md`)
  - External Zenodo wheel-loader `.mat` archive (`Short_Y_cycle_data.mat`) and Figshare `pressure.xlsx` (checked via code inspection of `tools/j1_external.py` and `tools/j1_evidence.py`, and committed outputs `rl/j1_loader.csv`).

---

## 2. Hydraulic Architecture Assessment

### 2.1 Subsystem-by-Subsystem Comparison Matrix

| Hydraulic Subsystem | Real OEM DX300LCA (Serial 5001+, E2) | Python Flex8DOF Default (`flex8dof.py`, `CycleEnv`) | Python J1 Supply Screen (`j1_hydraulics.py`, opt-in) | Simscape Fluids (`Excavator_Complete` + `j1_displacement.m`) | Simscape Boom-Only (`lab08a` / `lab09b2`) |
|---|---|---|---|---|---|
| **Main Pump Hardware** | Tandem Kawasaki `K5V140DT-1C9R-9N01`: 2 × 140 cc/rev geometric (2 × 266 L/min @ 1900 rpm); rated 2 × 247 = 494 L/min | None (ideal torque source + single-axis boom `Q = 494 L/min` stiff throttle `c_flow = 1e8` when `boom_losses=True`) | Pooled scalar flow ceiling `min(max_lpm, 494 L/min)` and shaft power ceiling `shaft_kw - auxiliary_kw` | Two variable-disp pumps: **default `maxPumpDisp = 525 cc/rev`** (`j1_displacement.m` caps at `140 cc/rev`, `1500` or `1900 rpm`). **Zero leakage, `eta_m = 1.0`** | Single ideal controlled volumetric flow source (`494 L/min`, ramped 0.2 s) |
| **Pump Control / P-Q Regulation** | Cross-sensing total horsepower control, negative control (NFC), EPPR power/standard modes (100% / ~85%), engine speed feedback | None | Static proportional curtailment `ratio = max(1, sum(Q)/Q_max, P_shaft/P_max)`. No cross-sensing, no swashplate dynamics, no P-Q curve | Open-loop displacement command from joystick/flow logic (`pumpCmdRateLimit = 1500 cc/rev/s`). **No torque/power limiter** (`288.28 kW` at 140 cc/rev, `544.07 kW` at default!) | Constant max flow; excess dumped over relief |
| **Pilot / Auxiliary Power** | Dedicated 15 cc/rev gear pump (28.5 L/min @ 1900 rpm, 40 kgf/cm² = 39.23 bar → 1.86 kW hyd / ~2.33 kW shaft) + fan/cooler/alt | None | Optional constant `auxiliary_kw` subtracted from `shaft_kw` (default `0.0 kW`, uncalibrated) | None modeled | None modeled |
| **Main Control Valve (MCV)** | Open-center / negative-control multi-spool MCV with boom/arm confluence (2-speed), swing priority, holding valves, boom/arm regen | None (`tau_fn` directly commands actuator torque; `rl/09b_hyd_params.py` post-processes boom-only constant `DP_VALVE = 20 bar`) | None (explicitly neglects spool losses and common-bank metering drops; treats all 4 branch pressures independently) | 4-way spools with `BiP` open-center bypass, `P→A/B`, `A/B→T`, check valves, boom `A→B` regen & stick `B→A` regen (`Excavator_Init_Params.m` generic orifice curves) | Single symmetric 4-way 3-pos DCV (`A_valve_max = 300 mm²`, `dS_max = 5 mm`), no regen, no holding valve |
| **Cylinders & Chambers** | Boom: 2×140/95×1440; Arm: 150/105×1755; Bucket: 140/90×1150. Two active chambers, differential flow $\phi = 1.70\text{–}1.96$ | Correct LCA bore/rod/stroke (`flex8dof.py:32-34`). **Single-chamber signed `p_equiv = F/(A or B)`**; no opposite-chamber pressure, no cavitation | Uses correct directional inlet area (`A_cap` extend, `A_rod` retract) for flow demand. No chamber pressure states, no make-up flow dynamics | Correct DX300 bores/rods; **wrong strokes (`1450/1500/1000 mm`)**. Full two-chamber isothermal liquid (`HE`, `RE` pressures logged) | Equivalent dual boom cyl (`140*sqrt(2)/95*sqrt(2)`), **1450 mm LC-5/-7 stroke**, full two-chamber pressure |
| **Compressibility & Stiffness** | Aerated hydraulic oil ($\beta_{\text{eff}} \approx 0.7\text{–}1.2\text{ GPa}$ pressure/air-dependent) + flexible hoses + valve compliance | Diagonal blocked-port oil spring `beta = 1.5 GPa`, `Vh = 3 L` (boom pair shares 3 L total; swing hardcoded `Vm = 2 L`). `D` fixed at empty `M0` | N/A (algebraic steady filter) | Simscape Isothermal Liquid (`vcVol = 2e-3`, `pumpChamberVol = 1e5 mm³`, `pipeLength = 5 m`, `D = 50 mm`) | Isothermal Liquid (`beta = 1.5 GPa` const, `rho = 870`, `nu = 46 cSt`, `V_dead = 1 L`, `V_pumpline = 2 L`) |
| **Relief Valves** | Main 330 kgf/cm² (323.62 bar), boost 350 kgf/cm² (343.23 bar), pilot 40 kgf/cm² (39.23 bar), swing 275 kgf/cm² crack (269.68 bar) / 285 kgf/cm² surge (279.49 bar) + port overload reliefs | Static torque clip on `actuator_torque` (`323.61945 bar` cyl, **`275.0 bar` default swing**). `relief_cap=False` default allows spring overpressure; no discharge flow or heat | Requires `p['sat']=True`; inherits `flex8dof.py` static torque clip | Default `pumpPRV=350`, `swingPRV=260`, `fcnPRV=400 bar` (`regRange=5 bar`). `j1_displacement.m` sets `pumpPRV=323.62`, `swingPRV=269.7`, leaves `fcnPRV=400` | Physical Simscape relief valve at **`330 bar`** (`+1.97%` high), `p_range = 5 bar`, relief flow/energy logged |
| **Swing Motor & Drive** | 194.5 cc/rev axial piston motor, `ig ≈ 129.29` (`1280/9.9`), 9.9 rpm max, mechanical brake & anti-cavitation | `194.5 cc/rev`, `ig = 1280/9.9`. No motor friction/leakage, no swing flow limit (without `supply`), `B[0,0] = 2e3 N m s/rad` placeholder | Includes `|w_sw * Dm * ig|` in pooled flow | **Default `180 cc/rev`, `ig = 270`** (`2.09×` ratio error; `208.6 kN m` max torque vs `107.9 kN m` LCA!) | Not modeled |
| **Friction, Leakage & Thermal** | Cylinder seal friction on all axes, motor/pump volumetric & mechanical losses, viscous/turbulent line losses, oil temperature & cooler loop | Boom-only `Fc = 1900 N`, `cv = 2500 N s/m` (Li 2020 scaled, ESTIMATED); **zero on arm/bucket/swing**; zero leakage; **zero thermal model** | Constant scalar `efficiency` (0.80–1.00); zero leakage; **zero thermal model** | Cylinder Stribeck/viscous friction (`coulForceCoef=1e-4 N/Pa`, `viscCoeff=5e3 N s/m`, generic); zero pump leakage; **isothermal (zero thermal model)** | Zero cylinder friction in `build_stage4.m` (`loss_cyl_to_mech` only compressibility); **isothermal** |

### 2.2 Surrogate vs. OEM-Specific Boundary

- **Verified OEM-specific parameters present in Python:** Cylinder bores/rods/strokes for DX300LCA (`2×140/95×1440`, `150/105×1755`, `140/90×1150`), main relief (`330 kgf/cm² = 323.61945 bar`), rated dual-pump delivery (`494 L/min`), swing motor displacement (`194.5 cc/rev`), and derived swing ratio (`1280/9.9`).
- **Theoretical / uncalibrated surrogates:** Everything governing *dynamic fluid power behavior* — pump P-Q regulation, cross-sensing, negative control, EPPR map, MCV orifice/spool geometry, bank assignment & confluence, cylinder two-chamber pressure & cavitation, effective bulk modulus (`1.5 GPa`), dead volumes (`3 L / 2 L`), actuator inertias `J`, damping `B`/`D`, cylinder friction (`Fc`, `cv`), valve pressure drop (`20 bar`), overall efficiency (`0.85`), and relief discharge dynamics — is a **theoretical surrogate**, NOT an OEM-specific DX300LCA model.

---

## 3. Pressure, Flow, Stiffness & Multi-Actuator Verification Results

All calculations below were independently executed on commit `70163d6` using:
- `.venv/bin/python -m tools.j1_screen`
- `PYTHONPATH=. .venv/bin/python /home/ahmed/.gemini/antigravity/brain/ece997aa-1a6c-484e-ba71-f502d66311dd/scratch/ws02_hydraulic_audit.py`
- `PYTHONPATH=. .venv/bin/python -u /home/ahmed/.gemini/antigravity/brain/ece997aa-1a6c-484e-ba71-f502d66311dd/scratch/ws02_part2.py`

### 3.1 Cylinder Areas, Area Ratios, Max Axial Thrust & Single/Dual-Pump Speeds (E3)

Unit conversions verified: $330\text{ kgf/cm}^2 \times 0.980665 = 323.61945\text{ bar}$; $350\text{ kgf/cm}^2 = 343.23275\text{ bar}$; $40\text{ kgf/cm}^2 = 39.22660\text{ bar}$. Legacy `330 bar` (retained in `matlab/lab08a/dx300_params_lab08a.m:27` and `rl/boom_env_real.py:58`) is **`+1.972%` high**. Python's equivalent single-cylinder scaling (`bore*sqrt(2)`, `rod*sqrt(2)` in `flex8dof.py:32`) matches $2\times$ single-cylinder areas to `< 1e-12` relative error.

| Actuator (DX300LCA) | $A_{\text{cap}}$ (cm²) | $A_{\text{rod}}$ (cm²) | Area Ratio $\phi = A_{\text{cap}}/A_{\text{rod}}$ | Swept Vol Cap / Rod (L) | Max Thrust @ 323.62 bar Cap / Rod (kN) | Max Thrust @ 343.23 bar Cap / Rod (kN) | Simscape @ 400 bar Cap (kN) | Max Speed @ 1 Pump (247 L/min) Ext / Ret (m/s) | Max Speed @ 2 Pumps (494 L/min) Ext / Ret (m/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Boom** (2×140/95×1440) | 307.876 | 166.112 | **1.8534** | 44.334 / 23.920 | **996.35 / 537.57** | 1056.73 / 570.15 | 1231.50 | 0.1337 / 0.2478 (10.77 / 5.81 s) | 0.2674 / 0.4957 (5.38 / 2.91 s) |
| **Arm** (1×150/105×1755) | 176.715 | 90.124 | **1.9608** | 31.013 / 15.817 | **571.88 / 291.66** | 606.54 / 309.34 | 706.86 | 0.2330 / 0.4568 (7.53 / 3.84 s) | 0.4659 / 0.9136 (3.77 / 1.92 s) |
| **Bucket** (1×140/90×1150) | 153.938 | 90.321 | **1.7043** | 17.703 / 10.387 | **498.17 / 292.30** | 528.37 / 310.01 | 615.75 | 0.2674 / 0.4558 (4.30 / 2.52 s) | 0.5348 / 0.9116 (2.15 / 1.26 s) |

*Hydraulic implication of $\phi = 1.70\text{–}1.96$:* During cylinder retraction under aiding gravity (boom lowering, arm-out), return flow from the cap side is `1.85×` to `1.96×` the rod-side inlet flow (`Q_cap = phi * Q_rod`). Without meter-out throttling, anti-cavitation make-up, or cap-to-rod regeneration, gravity accelerates the rod faster than pump supply (`v > Q/A_rod`), causing severe rod-side cavitation — directly confirmed by `matlab/lab09b2/lab09b2_run.log` (`cav_rod_frac = 0.815`, `p_rod_min = -0.989 bar gauge`).

### 3.2 Swing Motor Torque & Speed Across Variants & Relief Settings (E3)

| Motor / Gearbox Variant | $D_m$ (cm³/rad) | Ideal Speed @ 1 Pump (247 L/min) | $T_{\max}$ @ 260 bar (Simscape def.) | $T_{\max}$ @ 269.683 bar (275 kgf/cm² crack) | $T_{\max}$ @ 275.0 bar (Python def.) | $T_{\max}$ @ 279.490 bar (285 kgf/cm² surge) | $T_{\max}$ @ 289.296 bar (295 kgf/cm² LC-5/-7) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **DX300LCA** (`194.5 cc/rev`, `ig=1280/9.9=129.293`) | 30.9556 | **9.822 rpm** (1.029 rad/s) | 104.061 kN m | **107.936 kN m** | **110.064 kN m** (+1.97%) | **111.861 kN m** (+3.64%) | 115.786 kN m |
| **DX300LC-5** (`172.1 cc/rev`, `ig=129.293` ref) | 27.3906 | 11.100 rpm (1.162 rad/s) | 92.077 kN m | 95.506 kN m | 97.389 kN m | 98.979 kN m | 102.452 kN m |
| **Simscape Default** (`180.0 cc/rev`, `ig=270.0`) | 28.6479 | **5.082 rpm** (0.532 rad/s) | **201.108 kN m** | **208.598 kN m** (+93.3%!) | 212.711 kN m | 216.183 kN m | 223.769 kN m |

*Key engineering cross-check:* One DX300LCA pump section (`247 L/min`) driving the `194.5 cc/rev` swing motor through `ig = 1280/9.9` yields **9.822 rpm**, confirming OEM single-pump swing dedication against the 9.9 rpm brochure rating (with ~1% volumetric/speed margin). Conversely, Simscape's default `swingGearRatio = 270` (`Excavator_Init_Params.m:117`) halves swing speed and **nearly doubles** swing torque (`+93.3%` at 269.68 bar).

### 3.3 Pump Flow, Corner Power, Diesel Engine Limit & Pilot Power (E3)

- **Geometric vs. Rated Flow:** Kawasaki `K5V140DT` at 1900 rpm delivers $2 \times 140 \times 1900 / 1000 = \mathbf{532.0\text{ L/min}}$ geometric vs. DX300LCA rated $2 \times 247 = \mathbf{494.0\text{ L/min}}$ (`ratio = 0.92857`, conflating swashplate stop/regulation margin and volumetric efficiency). Simscape's default `maxPumpDisp = 525 cc/rev` delivers **1575.0 L/min** at 1500 rpm (`3.19×` rated) and **2100.0 L/min** at 2000 rpm (`4.25×` rated).
- **Corner Power vs. 147.10 kW Diesel Limit:**
  - At `494 L/min` and `323.61945 bar`: **266.4467 kW** (matches `j1_hydraulics.POWER_REFERENCE_W = 266,446.68 W`) = **1.811×** the `147.09975 kW` (`200 PS`) diesel net rating at $\eta = 1.0$, and **2.131×** (`313.47 kW` shaft) at $\eta = 0.85$.
  - At power boost (`343.23275 bar`): **282.5950 kW** hydraulic (`1.921×` net engine).
  - Constant-power hyperbola knee pressure ($Q = 494\text{ L/min}$, zero aux): **178.66 bar** ($\eta = 1.0$) and **151.86 bar** ($\eta = 0.85$). Above this pressure, cross-sensing MUST destroke both pumps.
  - Maximum simultaneous total flow at main relief (`323.62 bar`) within `147.10 kW`:
    - $\eta = 1.00,\ P_{\text{aux}} = 0\text{ kW}$: **272.73 L/min** (`55.2%` rated; `71.77 cc/rev/pump`)
    - $\eta = 0.85,\ P_{\text{aux}} = 0\text{ kW}$: **231.82 L/min** (`46.9%` rated; `61.00 cc/rev/pump`)
    - $\eta = 0.85,\ P_{\text{aux}} = 5\text{ kW}$: **223.94 L/min** (`45.3%` rated; `58.93 cc/rev/pump`)
    - $\eta = 0.85,\ P_{\text{aux}} = 10\text{ kW}$: **216.06 L/min** (`43.7%` rated; `56.86 cc/rev/pump`)
    - $\eta = 0.80,\ P_{\text{aux}} = 10\text{ kW}$: **203.35 L/min** (`41.2%` rated; `53.51 cc/rev/pump`)
- **Pilot Pump Demand:** `15 cc/rev` at 1900 rpm = **28.50 L/min**; at `40 kgf/cm²` (`39.2266 bar`) relief → **1.863 kW** hydraulic (**2.329 kW** shaft at $\eta_{\text{gear}} = 0.80$), excluding cooling fan, alternator, and A/C parasitic loads.
- **Independent Audit of `runs/j1_rated.csv` (Simscape 140 cc/rev @ 1900 rpm):** Peak left/right flow = `265.63 / 265.55 L/min` (combined peak **527.97 L/min**, exceeding `494 L/min` because geometric `140 cc/rev` is unthrottled); peak shaft power = **288.284 kW** (`1.96×` diesel rating); total requested volume = **152.2679 L** (matching `rl/j1_allocation.csv`); $\max|P_{\text{shaft}} - \Delta p \cdot D \cdot N / 600000| = \mathbf{0.000173\text{ kW}}$, proving Simscape pumps have **$\eta_{\text{mech}} = 1.000$** and $Q_{\text{out}}/(D\cdot N) \in [0.9865, 1.0006]$ (**zero internal leakage**, only fluid compressibility of `1.18%`).

### 3.4 Oil-Spring Stiffness, Natural Frequencies & Damping Staleness (E3)

Coupled undamped frequencies $f_i = \frac{1}{2\pi}\sqrt{\lambda_i(M^{-1}K)}$ at `q0 = [0, 30, -80, -60] deg`, `bucket_L = 1.802 m`, loaded `2286 kg`:

| Bulk Modulus $\beta$ (GPa) | Dead Volume $V_h$ (L) | $K_{\text{diag}}$ [sw, bm, ar, bk] (MN m/rad) | Coupled Frequencies [f1, f2, f3, f4] (Hz) | Boom Stiffness vs Nominal |
|---:|---:|---|---|---:|
| **1.5 (model nominal)** | **3.0 (model)** | **[24.03, 51.62, 37.58, 12.11]** | **[1.41, 2.22, 4.91, 18.35]** | 0.0% |
| 1.5 | 1.0 | [24.03, 61.73, 43.51, 19.35] | [1.41, 2.43, 5.39, 22.75] | +19.6% |
| 1.5 | 5.0 | [24.03, 44.99, 33.21, 9.29] | [1.41, 2.08, 4.56, 16.23] | −12.8% |
| 1.2 | 3.0 | [19.22, 41.30, 30.06, 9.69] | [1.26, 1.99, 4.39, 16.41] | −20.0% |
| 1.0 | 3.0 | [16.02, 34.41, 25.05, 8.08] | [1.15, 1.82, 4.01, 14.98] | −33.3% |
| 0.9 | 3.0 | [14.42, 30.97, 22.55, 7.27] | [1.09, 1.72, 3.80, 14.21] | −40.0% |
| **0.7 (aerated oil)** | **3.0** | **[11.21, 24.09, 17.54, 5.65]** | **[0.96, 1.52, 3.35, 12.53]** | **−53.3%** |
| **0.7 (aerated oil)** | **8.0 (long hoses)** | **[11.21, 17.86, 13.25, 3.32]** | **[0.96, 1.31, 2.85, 9.80]** | **−65.4%** |

Additional defects verified:
- **Stale spring damping matrix `D`:** `flex8dof.py:90` computes `D` at empty `M0` (`diag(D) = [210326, 266088, 54572, 9782] N m s/rad`); `C.setup(payload_kg=2286)` and `C.with_payload()` never update `D`. Under full 2286 kg payload at `q0`, effective diagonal damping ratios drop from the intended `0.050` to **`[0.0388, 0.0371, 0.0209, 0.0276]`** (58% loss of damping ratio on the arm!).
- **Swing stiffness immutability & dead-volume asymmetry:** Swing uses hardcoded `Vm = 0.002` in `flex8dof.py:40` (not parameterized in `p`) and `k[0]` is cached in `p['k']`, so modifying `p['beta']` does not update swing stiffness in `kvec(q, p)`. Meanwhile, `Vh = 0.003` is applied to the *combined* dual-cylinder boom (1.5 L/cylinder) vs. single arm/bucket cylinders (3.0 L/cylinder).

### 3.5 Multi-Actuator Full-Cycle Flow & Power Screening Across All Soils (E3)

First, `.venv/bin/python -m tools.j1_screen` reproduced Codex's dig shortfall:
- `grid_s = 0.0025`, `rtol = 1e-6`: `peak_lpm = 611.4508 L/min`, `peak_kW = 104.4399 kW`, `drive_kJ = 155.8734 kJ`, `flow first_above_s = 0.975 s`.
- `grid_s = 0.00125`, `rtol = 2.5e-7`: `peak_lpm = 611.4609 L/min`, `peak_kW = 104.4399 kW`, `max_end_angle_delta_rad = 2.75e-10`.

Next, our independent full-cycle screen across **all 4 phases and all 3 soils** (`CycleEnv` with `configs/27_j1_cycle.yaml`, `action = [0.0]`) revealed:

| Soil (Payload, `drive_kJ`) | Phase | Peak Total $Q$ (L/min) | Axis Split at Peak $Q$ [sw, bm, ar, bk] (L/min) | Peak $P_{\text{indep}}$ (kW) | Peak $P_{\text{2-bank}}$ (kW) | Peak $P_{\text{1-rail}}$ (kW) | Exceeds 494 L/min? |
|---|---|---:|---|---:|---:|---:|---|
| **Clay** (1467.8 kg, 486.00 kJ) | `dig` | **611.45** | `[0.0, 10.6, 369.2, 231.7]` | 104.44 | 105.38 | 120.80 | **YES (+23.8%)** |
| | `lift_swing` | 413.04 | `[100.0, 305.0, 8.1, 0.0]` | 71.38 | 71.38 | 103.32 | No (but bm > 1 pump!) |
| | `dump` | 298.77 | `[0.0, 16.8, 111.4, 170.5]` | 25.57 | 28.29 | 45.66 | No |
| | `swing_back` | 278.38 | `[96.1, 164.3, 17.9, 0.0]` | 27.11 | 30.70 | 30.70 | No |
| **Sand** (1734.7 kg, 411.66 kJ) | `dig` | **552.44** | `[0.0, 1.3, 328.0, 223.1]` | 34.31 | 42.45 | 81.15 | **YES (+11.8%)** |
| | `lift_swing` | 409.19 | `[100.0, 301.0, 8.1, 0.1]` | 73.49 | 73.49 | 105.58 | No (bm > 1 pump) |
| **Gravel** (1728.7 kg, 473.10 kJ) | `dig` | **652.35** | `[0.0, 4.5, 404.1, 243.7]` | 71.90 | 71.90 | 84.91 | **YES (+32.1%)** |
| | `lift_swing` | 409.28 | `[100.0, 301.1, 8.1, 0.1]` | 73.44 | 73.44 | 105.52 | No (bm > 1 pump) |

*Manifold metering loss penalty (E3):* Integrated positive hydraulic energy over the full cycle increases from independent-branch pooling (`dispatch` assumption) to 2-bank shared pressure (`bm+bk` / `ar+sw`) and single-rail common pressure by:
- **Clay:** `486.01 kJ` → `517.32 kJ` (`+6.4%`) → `641.31 kJ` (`+32.0%`)
- **Sand:** `411.68 kJ` → `446.44 kJ` (`+8.4%`) → `565.67 kJ` (`+37.4%`)
- **Gravel:** `473.11 kJ` → `502.57 kJ` (`+6.2%`) → `625.56 kJ` (`+32.2%`)

### 3.6 Adversarial Stress Tests on `j1_hydraulics.py` & `flex8dof.py` (E3)

| Test Case | Setup | Observed Result | Engineering / Audit Implication |
|---|---|---|---|
| **A1: Strict supply in `CycleEnv`** | `shaft_kw=147`, `eta=0.85`, `max_lpm=494`, `aux=5`, `reject_shortfall=True` | **Aborted at hold 19 (`t = 0.95 s`)** with `ValueError: Infeasible inlet flow or shaft power` | Nominal J1 cycle is **infeasible** under strict DX300LCA hydraulic bounds |
| **H: Non-strict supply in `CycleEnv`** | Same (`eta=1.0`, `reject_shortfall=False`), 28 holds (`0..1.40 s`) | Completed in `12.98 s`; **kinematic demand reached `508.01 L/min`** while `served_lpm` capped at `494.00 L/min` (`14.01 L/min` unserved) | `reject_shortfall=False` violates flow continuity inside the ODE |
| **B1: Overrunning 4-axis load** | `w = [0.5, -0.5, 0.4, 0.8]`, opposing torque (`power = 0`) | `demand = 944.92 L/min`, `served = 494.00 L/min`, `pump_kw = 0.0`, **`torque_unchanged = True`** | Overrunning axes completely bypass flow limiting when `reject_shortfall=False` AND disable `boom_losses`'s throttle |
| **B2–B3: Zero speed & `aux >= shaft_kw`** | `w = 0`; `aux = 147, 150, -1, nan` | `w=0`: `demand=0, torque_unchanged=True`; `aux>=147` raises `ValueError` in `dispatch`; `aux<0/nan` raises `ValueError` | Guarded in `supply_state`, though error message for `aux == shaft_kw` (`"Need finite nonnegative forward supply demands"`) is misleading |
| **B4: `regulated_drive` NaN/Inf** | `torque = [nan,0,0,0]` and `[inf,0,0,0]` | Returned `[nan, 0, 0, 0]` with `RuntimeWarning` (**no `ValueError` raised!**) | Missing finite-input check on dead/unreferenced helper `regulated_drive` |
| **B5–B6: Geometric singularity** | `Cref = Bpin` (`L=0`); bucket `q4 = +29.286°` | `L=0` triggers `RuntimeWarning` scalar divide in `flex8dof.py:103` before `ValueError`; bucket lever drops to `5.66e-6 m` | `boom_cyl` lacks a zero-length guard; bucket toggle causes `1/lever` force explosion unless `strict_geometry=True` |
| **C1–C2b: Dynamic overpressure (`relief_cap=False`)** | `sat=True, relief_cap=False, elastic_gradient=True` | Rock-strike (`-900 kN m`, closed hold): **326.7 bar**. Full-relief step `u=+1`: **340.69 bar** (`+17.08 bar` over). Retraction `u=-1`: **−357.88 bar** (`+34.26 bar` over) | Static actuator torque clipping does **not** bound oil-column pressure during dynamic transients or external impacts |
| **C3 & D: `relief_cap=True` conflict** | `relief_cap=True` with `elastic_gradient=False` vs `True` | Caps step at `323.62 bar` statically (no discharge work/heat); with `elastic_gradient=True` raises `ValueError` | Cannot simultaneously have conservative oil-spring dynamics and capped spring pressure in current architecture |
| **G: Two-chamber backpressure masking** | `F = 400 kN` hold (`p_B = 10..100 bar`); `lab09b2` down_damped | `p_equiv = 129.92 bar` underpredicts true `p_A` by **−5.4 to −54.0 bar**; `lab09b2` `241.3 / 245.3 bar` masked as **109.0 bar** | Single-chamber pressure cannot detect relief opening, backpressure heating, or rod cavitation |

---

## 4. Pump & Valve Evidence Register (E1–E5)

**Evidence Classes:** **E1** = Hardware measurement on target DX300LCA; **E2** = Official OEM manual/brochure/datasheet (cited in `docs/j1_parameters.csv` & `docs/j1_sources.csv`); **E3** = Independently reproduced calculation/simulation in this audit; **E4** = Secondary literature / cross-generation transfer / generic vendor demo; **E5** = Unverified engineering assumption / placeholder.

| Parameter / Specification | Value(s) in Repo / Docs | Evidence Class | Source / Location | Reconciliation & Audit Status |
|---|---|---|---|---|
| Main pump model | `K5V140DT-1C9R-9N01` (tandem) | **E2** (Medium) | `SM SP000068 p.6`, `docs/j1_parameters.csv:18` | Confirm installed pump nameplate on actual machine |
| K5V140 geometric displacement | `140 cc/rev` per section (`266 L/min` @ 1900 rpm) | **E2 / E3** | Kawasaki catalog `K25 p.12`; `configs/j1_pump.yaml:4` | Overridden only in `j1_displacement.m:11`; **`Excavator_Init_Params.m:152` still `525 cc/rev` (E4)** |
| DX300LCA max rated pump flow | `2 × 247 = 494 L/min` @ 1900 rpm | **E2** | `LCA p.12`, `LC p.7`; `flex8dof.py:53` | Ratio `247/266 = 0.9286` conflates regulation and volumetric loss |
| Engine net power rating | `147 kW` (SAE J1349) / `200 PS = 147.09975 kW` @ 1900 rpm | **E2 / E3** | `LCA p.12`, `SP002026 p.17`; `tools/j1_screen.py:14` | Distinct from LC-5/-7 (`198.8 kW` net / `202 kW` gross @ 1800 rpm) |
| Main working relief | **`330 kgf/cm² = 323.61945 bar`** (+10 kgf/cm² tol.) | **E2 / E3** | `LCA p.12`; `flex8dof.py:48`, `j1_displacement.m:9` | **Conflict:** `lab08a/dx300_params_lab08a.m:27` & `rl/boom_env_real.py:58` use `330 bar` (`+1.97%`); `Excavator_Init_Params.m:145` uses `350 bar` |
| Power boost (pressure-up) relief | `350 kgf/cm² = 343.23275 bar` (+10 kgf/cm² tol.) | **E2 / E3** | `LCA p.12`; `docs/j1_parameters.csv:12` | Not modeled in Python; Simscape `pumpPRV = 350 bar` is generic default, not switched boost |
| Port / function overload relief | Simscape `fcnPRV = 400 bar` (LCA value missing) | **E4 / E5** | `Excavator_Init_Params.m:139`, `rl/j1_fluids.csv:2` | **Unverified:** Hit repeatedly in Simscape (`400.9 bar`), unconfirmed against DX300LCA MCV overload reliefs |
| Pilot gear pump & relief | `15 cc/rev` (`28.5 L/min` @ 1900 rpm), `40 kgf/cm² = 39.2266 bar` | **E2 / E3** | `LCA p.12`; `docs/j1_parameters.csv:22,13` | Omitted in Python (`auxiliary_kw` defaults to `0.0`); omitted in Simscape |
| **Swing relief (CONFLICTING)** | • `275 kgf/cm² = 269.682875 bar` (cracking)<br>• `269.7 bar` (rounded CFG)<br>• `275.0 bar` (Python default)<br>• `285 kgf/cm² = 279.489525 bar` (surge)<br>• `270–280 bar` (locked service test)<br>• `260 bar` (Simscape default)<br>• `295 kgf/cm² = 289.296175 bar` (LC-5/-7) | **E2** (LCA/LC)<br>**E4** (Simscape / LC-5) | `SP000031 p.12`, `SP001751 pp.12,26`, `flex8dof.py:48`, `configs/j1_checks.yaml`, `Excavator_Init_Params.m:127` | **Reconciliation:** `269.683 bar` is the primary LCA cracking spec (`275 kgf/cm²`). `279.49 bar` (`285 kgf/cm²`) is surge/full-flow override; `270–280 bar` is workshop test tolerance. Python's default `275.0 bar` (`flex8dof.py:48`) is an unconverted legacy unit artifact (`+1.97%` over cracking) still active in `CycleEnv` (`j1_cycle_env.py:31`)! `260 bar` is generic MathWorks default. |
| Swing motor displacement | `194.5 cc/rev` (LCA) vs `172.1` (LC-5) vs `180.0` (Simscape) | **E2** (LCA) / **E4** | `SP000031 p.12`, `flex8dof.py:39`, `Excavator_Init_Params.m:118` | Python uses LCA `194.5 cc/rev`; Simscape retains generic `180 cc/rev` |
| Swing gear ratio | `1280/9.9 = 129.293` (LCA derived) vs `270` (Simscape) | **E2/E3** vs **E4** | `SP002028` (21.968 gearbox × ~5.9 ring), `Excavator_Init_Params.m:117` | Simscape `270` is `2.09×` too high (doubles swing torque!) |
| EPPR power / standard checks | `2000 rpm / 250 mA / 3.67 bar` (Power), `1950 rpm / 400 mA / 15 bar` (Std); 100% / ~85% | **E2** | `SP001751 p.17`, `SP002030 pp.57–58` | Only two high-idle service points; insufficient to build a continuous EPPR-to-swashplate current map |
| Effective bulk modulus & dead volume | `beta = 1.5 GPa`, `Vh = 0.003 m³`, `Vm = 0.002 m³` | **E5** | `flex8dof.py:24,40`, `build_stage4.m:26,31` | Pure mineral oil ceiling; neglects entrained air (`0.7–1.2 GPa`) and hose elasticity |
| Boom cylinder friction | `Fc = 1900 N`, `cv = 2500 N s/m`, `v_eps = 1e-3 m/s` | **E4 / E5** | `flex8dof.py:51-52` (Li 2020 scaled) | Boom-only; arm/bucket/swing have zero cylinder/motor friction |
| Valve pressure drop & pump efficiency | `DP_VALVE = 20 bar`, `ETA_PUMP = 0.85` (sweep `0.80–1.00`) | **E5** | `rl/09b_hyd_params.py:9,13`, `configs/j1_evidence.yaml:7` | Assumed constants; no OEM P-Q, volumetric, or hydromechanical efficiency maps |
| Flow throttle stiffness `c_flow` | `1.0e8 N m s/rad` (boom-only when `supply` off) | **E5** | `flex8dof.py:54,223` | Numerical penalty (`5.21e5 s^-1` stiffness), not a physical valve law |
| MCV orifice curves & regen orifices | Exponential `3.5.^spoolPos`, `BiPArea`, `AtoBReg`, `BtoAReg` | **E4 / E5** | `Excavator_Init_Params.m:48-126` | Generic MathWorks curves, not DX300LCA MCV metering areas |
| Fault detection datasets (`ml/01`, `ml/02`) | Synthetic two-Gaussian curves, `350 bar` spikes, `0.6–0.8×` "leak" | **E5** | `ml/01_fault_iforest.py:12-21`, `ml/02_lstm_autoencoder.py:15-23` | Zero physical hydraulic validity |

---

## 5. Missing Manufacturer Specifications Register

The following OEM data are required to elevate the hydraulic twin from a **theoretical surrogate** to a **DX300LCA-calibrated engineering model** (also noting that external Thesis Hub / Google Drive docs `R01–R09` and `/home/ahmed/ahmed/SETUPO/` were inaccessible in this sandbox):

| Priority | Missing Specification | Why Needed | Affected Modules |
|---:|---|---|---|
| **1** | **Synchronized P-Q regulation & cross-sensing curves** for `K5V140DT-1C9R-9N01` (front & rear pumps at `100/135/180/240/320 kgf/cm²`, Power/Std/Eco EPPR currents) | Manual `SP001751 p.24` has blank flow cells; needed to replace static `dispatch` and unregulated Simscape pumps | `j1_hydraulics.py`, `Excavator_Complete.slx`, `j1_displacement.m` |
| **2** | **MCV hydraulic schematic (`SP001752`) & spool metering curves** (P1/P2 bank allocation, boom/arm confluence logic, swing priority, boom-down/arm-in regeneration, holding/anti-cavitation valves, port overload relief cracking & override) | Required to model shared-bank pressure losses, differential-flow regeneration, cavitation prevention, and true port relief settings (vs Simscape's `400 bar` default) | `flex8dof.py`, `j1_hydraulics.py`, `Excavator_Init_Params.m` |
| **3** | **Pump & swing motor efficiency maps** ($\eta_{\text{vol}}(p, N, \alpha)$, $\eta_{\text{hm}}(p, N, \alpha)$, case-drain leakage) | Needed to separate shaft demand, volumetric shortfall, and heat rejection (currently `eta_m = 1.0`, zero leakage in Simscape; fixed `0.85` in Python) | `j1_hydraulics.py`, `flex8dof_pump.py`, `Excavator_Complete.slx` |
| **4** | **Swing motor & relief valve test conditions** (verified nameplate displacement, exact ring-pinion tooth count, relief cracking vs full-flow override curve, anti-cavitation & brake logic) | Resolves `269.68 / 275 / 279.49 bar` conflict and replaces `ig = 1280/9.9` approximation & Simscape `ig = 270` | `flex8dof.py`, `Excavator_Init_Params.m`, `configs/j1_checks.yaml` |
| **5** | **Auxiliary / parasitic load profile** (pilot pump standby/active, cooling fan curve vs oil/coolant temp, alternator, A/C) | Required to calibrate `auxiliary_kw` instead of `0.0 kW` default | `j1_hydraulics.py` |
| **6** | **Hydraulic circuit compliance & oil properties** (hose lengths/IDs/expansion per axis, gallery dead volumes, ISO VG46 viscosity-temperature & entrained-air bulk modulus $\beta(p, T)$) | Replaces `beta = 1.5 GPa`, `Vh = 3 L`, `Vm = 2 L` placeholders that control resonant frequencies (`±35–65%` stiffness uncertainty) | `flex8dof.py`, `matlab/flex8dof/dx300_params.m` |
| **7** | **Cylinder seal friction & internal leakage** on **all three** linear actuators (boom, arm, bucket) | Replaces boom-only Li 2020 scaled `Fc/cv` and zero arm/bucket friction | `flex8dof.py`, `Excavator_Init_Params.m` |
| **8** | **Field / bench telemetry on DX300LCA** (synchronized P1/P2 pressures & flows, bilateral cylinder pressures $p_A, p_B$, engine rpm, fuel/torque, oil temp, fault labels) | Required for physical validation of L25–L28 energy closure and ML fault detection (`ml/01`, `ml/02`) | All validation & `ml/` |

---

## 6. Verification of Codex Commits (`38d7373..70163d6`) vs `docs/j1_resolution.md` (`HYD-001..012`)

We independently inspected every commit in `38d7373..70163d6` and stress-tested every hydraulic claim in `docs/j1_resolution.md:31-42`:

| ID | Codex Claimed State | Independent Audit Verdict | Detailed Findings Against Codex's Claim |
|---|---|---|---|
| **HYD-001** | **Verified** | **Agrees (Narrow Scope Only)** | `stiffness_gradient` in `flex8dof.py:246-250` and `dyn_flex.m:16-23` restores energy conservation (`< 0.001 J` drift in `test_j1_energy_audit.py`), and correctly rejects `relief_cap=True` (`flex8dof.py:261-262`). **Caveat:** `elastic_gradient` defaults to `False` in `flex8dof.py`; physical oil-spring non-conservativeness (open valve ports, relief discharge) remains unmodeled. |
| **HYD-002** | **Partial** | **Agrees — With Additional Defects** | `supply_state` (`j1_hydraulics.py:41-81`) pools inlet flow and positive power and rejects shortfall by default. **Gaps confirmed by E3:** (1) `supply` is **OFF by default** everywhere (`flex8dof.py`, `configs/27_j1_cycle.yaml`, `j1_energy.py`); (2) enabling it in `CycleEnv` immediately **fails at `t = 0.95 s`** during clay dig (`611.46 L/min` > `494`); (3) `reject_shortfall=False` violates flow continuity (`508 L/min` in ODE); (4) independent-pressure pooling ignores 2-bank manifold metering losses (`+6–8%` to `+32–37%`); (5) `regulated_drive` is dead code lacking NaN/Inf guards. |
| **HYD-003** | **Partial** | **Downgrade Risk — Incomplete Simscape Hygiene** | Commit `374c703` fixed only `stickValve.AtoTOrificeAreaVector` (`Excavator_Init_Params.m:82`). **Unfixed in working copy:** `maxPumpDisp=525`, `stickStroke=1500`, `bucketStroke=1000`, `boomStroke=1450`, `swingDisplacement=180`, `swingGearRatio=270`, `pumpPRV=350`, `swingPRV=260`, `fcnPRV=400`, `nominalEngineSpeed=2000`, lossless pumps (`eta_m=1.0`, zero leak). Moreover, `j1_fluids.csv`, `j1_rated.csv`, `j1_port_work.csv` were **not regenerated** after the line 82 fix. |
| **HYD-004** | **Partial** | **Agrees — Overrunning Bypass Exposed** | When `supply` is enabled, `boom_losses` returns `tf` only (`flex8dof.py:220-221`), removing `c_flow = 1e8`. **Adversarial gap:** With `reject_shortfall=False`, overrunning loads (`torque*speed <= 0`) receive **no flow limit at all** (`944.92 L/min` demand passes untouched with `torque_unchanged=True`), whereas when `supply` is off (default), `c_flow = 1e8` remains active ONLY on boom (`5.21e5 s^-1` stiffness) with zero friction/flow limit on arm/bucket/swing. |
| **HYD-005** | **Partial** | **Agrees — Dynamic Overpressure Confirmed** | Signed static relief and rod peaks are tested, and `relief_cap` + `elastic_gradient` explicitly conflict (`flex8dof.py:261`). **E3 proof of severity:** With default `relief_cap=False, sat=True`, boom step commands overshoot to **`340.69 bar`** (cap) and **`-357.88 bar`** (rod), and closed-valve impacts spike above `323.62 bar`. No two-chamber pressure states, anti-cavitation make-up, or relief heat exist. |
| **HYD-006** | **Partial** | **Agrees** | `flex8dof.py:32` now uses `DP.LCA_STROKE_M = 1.440 m` and `330 * 0.980665e5 Pa`. **Residual inconsistency:** `Excavator_Init_Params.m:51` (`1450 mm`), `dx300_params_lab08a.m:19,27` (`1450 mm`, `330 bar`), and `rl/boom_env_real.py:58` (`330 bar`) still mix LC-5/-7 and unconverted bar values. No dynamic mechanical end-stops exist (causing Test C2 to crash at bucket toggle). |
| **HYD-007** | **Partial** | **Agrees** | `flex8dof_pump.py` remains a boom-only historical proxy using assumed `DP_VALVE = 20 bar`, `ETA_PUMP = 0.85`. `tools/j1_external.py` verifies mathematical identity on external loader data only (`Short_Y_cycle_data.mat`), not DX300 calibration. No calibrated 4-axis shaft-energy estimator exists. |
| **HYD-008** | **Verified** | **Agrees (Software Accounting Only)** | `F.drive_power` (`flex8dof.py:227-233`), `j1_cycle_env.py:126-128`, and `flex8dof_cycle.py:245-252` cleanly separate gross positive, gross negative, and boom-loss work before sign clipping without regenerative credit. **Caveat:** Gross mechanical actuator work is NOT hydraulic pump energy (misses metering, relief, leakage, pump efficiency, and auxiliary loads). |
| **HYD-009** | **Partial** | **Agrees** | Commit `59eb133` added `auxiliary_kw` deduction in `j1_hydraulics.py:62-68` and unit-tested it (`test_j1_supply.py:95-96`). Default remains `0.0 kW`; no pilot (`~2.33 kW` shaft), fan, or standby leakage model is populated. |
| **HYD-010** | **Partial** | **Agrees — Stiffness / Continuity Gaps Remain** | Commit `70163d6` added `tools/j1_screen.py` proving Radau convergence (`2.75e-10 rad` end-angle delta between `2.5 ms` and `1.25 ms`) and reproducing the `611.46 L/min` clay dig shortfall. Legacy `c_flow = 1e8` throttle, non-smooth `supply_state` kinks in Radau, end-stop dynamics, and two-chamber pressure integration remain open. |
| **HYD-011** | **Open** | **Agrees (Still Fully Open)** | `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py` remain pure synthetic Gaussian toys (`350 bar` boxcar spikes). |
| **HYD-012** | **Open** | **Agrees (Still Fully Open)** | `Vh = 3 L` (shared across 2 boom cylinders vs 1 arm/bucket cylinder), `Vm = 2 L` (hardcoded), `beta = 1.5 GPa`, and swing relief conflict (`269.68 / 275 / 279.49 bar`) remain unresolved. Note `j1_cycle_env.py:31` still defaults to `settings.swing_bar[0] = 275 bar` instead of LCA cracking `269.683 bar`. |

---

## 7. Findings Register

Severity scale: **P0** (Invalidates core physical/benchmark claim or blocks validity), **P1** (Major hydraulic fidelity defect / high quantitative bias), **P2** (Moderate modeling bias or architectural limitation), **P3** (Minor inconsistency / hygiene defect), **P4** (Informational / hardening item).

### W02-01 — Unconstrained J1 Cycle Violates DX300LCA Dual-Pump Flow Capacity Across All Soils
- **Severity:** **P0**
- **Location:** `dx300sim/j1_cycle_env.py:29-33`, `configs/27_j1_cycle.yaml:1-15`, `configs/24_flex8dof_cycle_fast.yaml:18-19`, `dx300sim/flex8dof.py:206-209`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Run `.venv/bin/python -m tools.j1_screen` (clay: `611.46 L/min`, first crossing `494 L/min` at `t = 0.975 s`) and `ws02_hydraulic_audit.py` Section 6 (sand: `552.44 L/min`; gravel: `652.35 L/min`). Enabling `c.supply = dict(shaft_kw=147, efficiency=0.85, max_lpm=494, auxiliary_kw=5, reject_shortfall=True)` in `CycleEnv` aborts at hold 19 (`t = 0.95 s`) with `ValueError: Infeasible inlet flow or shaft power`.
- **Consequences:** All L24–L27 fast-cycle timings (`18.0 s`), soil payloads, energy totals, and RL/PD/LQR/ADRC comparisons run on trajectories that demand **11.8% to 32.1% more flow than the DX300LCA dual pumps can physically deliver** (and up to `22.6%` above K5V140DT geometric capacity at 1900 rpm). Even during `lift_swing`, boom alone demands `301–305 L/min` (> 1 pump section) alongside `100 L/min` swing.
- **Recommended Fix:** (1) Constrain multi-actuator dig/lift reference speeds (`vmax`) or implement a coupled flow-limited actuator velocity / valve-chamber hydraulic model respecting `2 × 247 L/min` (plus arm-in regeneration if OEM-verified) and the `147.10 kW` diesel torque-limiting P-Q curve. (2) Keep `supply` screening mandatory in `tools/j1_verify.py` and L27 protocol gates.
- **Acceptance Criteria:** Full-cycle screening across clay, sand, gravel, and no-soil shows `sum(Q_inlet) <= 494 L/min` (and per-bank flow consistent with K5V140DT confluence) and `P_shaft <= 147.10 kW` at realistic efficiency (`eta <= 0.85`, `aux >= 2.3 kW`) without shortfall aborts.
- **Dependencies:** Missing OEM Spec #1 & #2 (P-Q curve & MCV confluence/regeneration); Control/RL Workstream (re-baseline L26/L27).
- **Responsible Agent:** Hydraulics + Dynamics/Control Engineer.

### W02-02 — `supply_state(..., reject_shortfall=False)` Violates Flow Continuity & Bypasses Overrunning Flow Limits
- **Severity:** **P1**
- **Location:** `dx300sim/j1_hydraulics.py:41-81`, `dx300sim/flex8dof.py:206-225`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws02_part2.py` Test H (`CycleEnv` with `supply` and `reject_shortfall=False` reaches `508.01 L/min` kinematic demand vs `494.00 L/min` served cap) and Test B1 (`w = [0.5, -0.5, 0.4, 0.8]`, opposing torque: `demand = 944.92 L/min`, `served = 494.00 L/min`, `torque_unchanged = True`).
- **Consequences:** Because `supply_state` only scales driving `torque` (`np.where(power > 0, torque * fraction, torque)`) and simultaneously disables `boom_losses`'s velocity throttle (`flex8dof.py:220-221`), non-strict mode neither enforces volumetric continuity during driving shortfall nor limits speed/cavitation during overrunning loads — silently producing physically impossible flows while claiming `served_lpm <= 494`.
- **Recommended Fix:** Do not use `reject_shortfall=False` as a plant physics mode; either treat `supply_state` strictly as a feasibility rejector/post-screen, or replace torque-domain actuation with flow-controlled valve/chamber pressure states ($\dot{p} = \frac{\beta}{V}(Q_{\text{in}} - A v - Q_{\text{leak}} - Q_{\text{relief}})$) so flow limits naturally bound piston velocity and expose cavitation.
- **Acceptance Criteria:** No closed-loop simulation mode claiming "hydraulic supply limited" permits `sum(Q_kinematic) > Q_max` or unthrottled overrunning cavitation.
- **Dependencies:** W02-01, W02-03, W02-04.
- **Responsible Agent:** Hydraulics Engineer.

### W02-03 — Default `relief_cap=False` Allows Oil-Spring Overpressure Above Relief; `relief_cap=True` Conflicts with `elastic_gradient=True`
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof.py:204-205, 236-243, 260-263`, `dx300sim/j1_cycle_env.py:30`, `matlab/flex8dof/dyn_flex.m:16-17`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws02_part2.py` Tests C1–C3 and D. With default `sat=True, relief_cap=False, elastic_gradient=True`: boom full-relief step (`u = +1`) peaks at **`340.69 bar`** (`+17.08 bar` above `323.62 bar`), retraction (`u = -1`) peaks at **`−357.88 bar`** (`+34.26 bar` over), and closed-hold boom impact (`-900 kN m`) spikes to **`326.7 bar`**. Enabling `relief_cap=True` raises `ValueError: Conservative stiffness requires unclipped elastic torque`.
- **Consequences:** Controllers and RL agents evaluated with default `relief_cap=False` can dynamically violate cylinder relief limits without triggering relief discharge or energy loss; conversely, enabling static `relief_cap=True` breaks energy conservation (`elastic_gradient`), omits relief regulation band (`5–10 bar`), and records zero relief-dump heat.
- **Recommended Fix:** Implement explicit chamber pressure states with physical relief-valve flow-pressure discharge $Q_{\text{relief}}(p) = C_d A_r(p) \sqrt{2(p - p_{\text{tank}})/\rho}$ so overpressure is physically bounded, relief discharge energy $\int p Q_{\text{relief}}\,dt$ is accounted in the energy ledger, and no artificial conflict with spring conservatism occurs.
- **Acceptance Criteria:** Under step torque and external rock-strike impacts, chamber pressure stays within cracking + override band, and relief-dumped energy closes the hydraulic energy ledger to `< 1%`.
- **Dependencies:** W02-04, Missing OEM Spec #2.
- **Responsible Agent:** Hydraulics + Dynamics Engineer.

### W02-04 — Single-Chamber Equivalent Pressure Masks Backpressure, Cavitation & Relief Heat
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof.py:302-306`, `matlab/flex8dof/forces.m:16-20`, `matlab/lab09b2/lab09b2_run.log:42`, `matlab/lab09b2/lab09b2_run_damped.log:42`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws02_part2.py` Test G and compare against `matlab/lab09b2/lab09b2_run_damped.log:42`. At `F = 400 kN` boom hold, rod backpressure `p_B = 20 / 50 / 100 bar` causes `p_equiv` (`129.92 bar`) to underpredict true cap pressure by **`−10.79 / −26.98 / −53.95 bar`**. During `lab09b2` damped boom lowering (`p_cap = 241.34 bar`, `p_rod = 245.34 bar`, `886.41 kJ` pump energy, `132.14 kJ` relief dump), `p_equiv` reports **`109.0 bar`**! During un-damped lowering (`lab09b2_run.log:42`), rod pressure hits **`-0.989 bar gauge`** (`81.5%` cavitation), completely invisible in Python.
- **Consequences:** Reported Python pressures (`pressure_bar`, `p_boom_bar`, `pressure_ratio`) cannot validate relief compliance, seal loading, meter-out energy dissipation, or cavitation safety. Using `p_equiv` for lowering/overrunning phases severely misrepresents hydraulic effort and heat generation.
- **Recommended Fix:** Document `p_equiv` explicitly in all thesis tables/figures as *net differential force divided by active area (zero-backpressure lower bound)*, and migrate hydraulic validation models to two-chamber pressure ODEs ($p_A, p_B$) with anti-cavitation make-up check valves and regeneration paths.
- **Acceptance Criteria:** Two-chamber validation model reproduces `p_A`, `p_B`, cavitation index, and relief dump energy against Simscape Fluids within defined parity tolerances.
- **Dependencies:** W02-03, Missing OEM Spec #2.
- **Responsible Agent:** Hydraulics Engineer.

### W02-05 — Simscape `Excavator_Init_Params.m` Retains Non-DX300 Defaults, Lossless Unregulated Pumps, & Stale Run Artifacts
- **Severity:** **P1**
- **Location:** `matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m:28-33, 51, 74, 82, 97, 117-118, 127, 139, 145, 151-152, 161`, `j1_displacement.m:9-11`, `rl/j1_fluids.csv`, `rl/j1_rated.csv`, `runs/j1_rated.csv`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3 / E4**
- **Reproduction:** Inspect `Excavator_Init_Params.m` and run `ws02_hydraulic_audit.py` Sections 2, 3, and 5. Confirmed non-DX300 defaults: `maxPumpDisp = 525 cc/rev` (`3.75×` K5V140DT), `swingGearRatio = 270` (`2.09×` LCA → `208.6 kN m` vs `107.9 kN m` swing torque), `swingDisplacement = 180 cc/rev` (vs `194.5`), `stickStroke = 1500 mm` (vs `1755`), `bucketStroke = 1000 mm` (vs `1150`), `boomStroke = 1450 mm` (vs `1440`), `pumpPRV = 350`, `swingPRV = 260`, `fcnPRV = 400 bar`, `nominalEngineSpeed = 2000 rpm`, `boomUpMaxQ = 700 L/min`. In `runs/j1_rated.csv`, Simscape pumps exhibit `eta_m = 1.000` (`max |shaft - ideal| = 0.000173 kW`), zero internal leakage (`rl/j1_pump.csv:2-3`), and **288.28 kW** peak shaft demand (`1.96×` diesel limit; `544.07 kW` in `rl/j1_fluids.csv`). Moreover, `rl/j1_fluids.csv` and `runs/j1_rated.csv` predate commit `374c703`'s fix to `stickValve.AtoTOrificeAreaVector`.
- **Consequences:** All Simscape Fluids energy/pressure outputs (`j1_fluids.csv`, `j1_rated.csv`, `j1_port_work.csv`, `j1_allocation.csv`) reflect a hybrid generic MathWorks excavator with lossless unregulated pumps, doubled swing torque, shortened stick/bucket strokes, and pre-fix stick A-to-T valve area.
- **Recommended Fix:** Create a dedicated DX300LCA parameter overlay script (keeping MathWorks defaults cleanly isolated), set LCA strokes (`1440/1755/1150 mm`), swing (`194.5 cc/rev`, `ig = 1280/9.9`), pump (`140 cc/rev`, `1900 rpm`, realistic volumetric/mechanical efficiency and cross-sensing torque-limiter controller), and verified relief settings, then regenerate all Fluids runs.
- **Acceptance Criteria:** Parameter audit confirms zero unflagged generic MathWorks hydraulic parameters in DX300LCA Simscape runs; peak Simscape shaft power respects `147.10 kW` torque-limiting regulator; all `j1_fluids`/`j1_rated`/`j1_port_work` artifacts regenerated post-`374c703`.
- **Dependencies:** Missing OEM Spec #1, #2, #3, #4; MATLAB/Simscape license execution.
- **Responsible Agent:** Hydraulics + Simscape Engineer.

### W02-06 — Optimistic Independent-Pressure Pooling in `j1_hydraulics.dispatch` Ignores Multi-Actuator Manifold Metering Losses
- **Severity:** **P2**
- **Location:** `dx300sim/j1_hydraulics.py:11-28, 59-71`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Run `ws02_hydraulic_audit.py` Section 6 comparing `sum(p_i * Q_i)` vs 2-bank shared pressure (`bm+bk`, `ar+sw`) and single-rail common pressure (`max(p) * sum(Q_pos)`).
- **Consequences:** `dispatch` treats every actuator as having its own variable-displacement pump (zero parallel-spool metering loss). On the J1 cycle, neglecting shared-manifold pressure matching underestimates hydraulic energy by **`+6.2%` to `+8.4%`** (2-bank) and **`+32.0%` to `+37.4%`** (single-rail), and underestimates peak hydraulic power during clay `dig` (`104.44 kW` vs `120.80 kW`) and `lift_swing` (`71.38 kW` vs `103.32 kW`) — before adding open-center bypass losses, valve $\Delta p$, or pump efficiency.
- **Recommended Fix:** Implement explicit 2-pump bank assignment (matching DX300LCA MCV schematic `SP001752`, including boom/arm confluence and swing priority) so each pump section supplies flow at `max(p_bank) + dp_margin` and meters lower-pressure simultaneous branches across their spools.
- **Acceptance Criteria:** Pump power calculation reflects shared-bank maximum pressure and logs parallel spool throttling losses explicitly.
- **Dependencies:** Missing OEM Spec #2 (`SP001752`).
- **Responsible Agent:** Hydraulics Engineer.

### W02-07 — High Stiffness Uncertainty (`beta = 1.5 GPa`, `Vh = 3 L`), Hardcoded Swing `Vm`, and Stale Empty-Bucket Damping `D`
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof.py:24, 38-41, 89-90, 170-183`, `dx300sim/flex8dof_ctrl.py:54-60, 187-192`, `matlab/flex8dof/dx300_params.m:19, 34-37, 65`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E5**
- **Reproduction:** Run `ws02_hydraulic_audit.py` Section 4. Reducing `beta` from `1.5 GPa` to realistic aerated `0.7 GPa` (`Vh = 3 L` → `8 L`) lowers boom stiffness by **`53.3%–65.4%`** and coupled frequencies from `[1.41, 2.22, 4.91, 18.35] Hz` to `[0.96, 1.31, 2.85, 9.80] Hz`. Inspecting `C.setup(payload_kg=2286)` confirms `D` stays at empty-bucket values, lowering effective diagonal damping ratio to **`[0.0388, 0.0371, 0.0209, 0.0276]`** (vs `0.05` target). Also `k[0]` uses hardcoded `Vm = 0.002` and is not recomputed from `p['beta']` inside `kvec(q, p)`.
- **Consequences:** Resonant frequencies, controller bandwidth margins (especially ADRC/LQR/SAC), and dynamic pressure peaks are sensitive to uncalibrated compliance parameters; changing `p['beta']` in sensitivity scripts (e.g. Lab 18) silently fails to update swing oil stiffness; loaded cycles are >2× under-damped on the arm relative to nominal design intent.
- **Recommended Fix:** (1) Parameterize `Vm` in `p` and compute `k[0]` dynamically from `p['beta']` and `p['Vm']` inside `kvec(q, p)`; (2) define per-cylinder `Vh` cleanly (`2 * Vh_single` for dual boom); (3) run systematic compliance sensitivity across `beta in [0.7, 1.2] GPa` for controller robustness; (4) document or update `D` scaling consistently with physical hydraulic damping.
- **Acceptance Criteria:** Modifying `p['beta']` updates all 4 diagonal stiffness entries including swing; sensitivity table across `beta = 0.7..1.5 GPa` published for controller benchmarks.
- **Dependencies:** Missing OEM Spec #6.
- **Responsible Agent:** Hydraulics + Dynamics Engineer.

### W02-08 — Conflicting Swing Relief Defaults (`275 bar` vs `269.683 bar`) & Legacy `330 bar` / `1.450 m` Remnants
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof.py:48`, `dx300sim/j1_cycle_env.py:31`, `configs/j1_checks.yaml:1`, `matlab/lab08a/dx300_params_lab08a.m:19,27`, `rl/boom_env_real.py:58`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Inspect `flex8dof.py:48` (`p['relief_swing'] = 275e5`), `j1_cycle_env.py:31` (`settings.swing_bar[0] * 1e5 = 275 bar`), `j1_hydraulics.py:6` (`SWING_CRACK_PA = 275 * 98066.5 = 269.682875 bar`), and `configs/j1_checks.yaml` (`[275, 269.7]`).
- **Consequences:** `CycleEnv` and `flex8dof.params()` still default to `275.0 bar` (`+1.97%` above LCA cracking `269.683 bar`), while `j1_hydraulics.SWING_CRACK_PA` is defined but **never imported or used** in `flex8dof.py` or `j1_cycle_env.py`. Meanwhile `configs/j1_checks.yaml` rounds `269.683` to `269.7 bar`. Frozen Lab 08a/09b2/10a boom studies retain `330 bar` and `1.450 m` LC-5/-7 stroke.
- **Recommended Fix:** Wire `SWING_CRACK_PA` (`269.682875 bar`) as the canonical LCA default for new J1/L27 baselines (retaining `275 bar` and `279.49 bar` explicitly as sensitivity/surge brackets), and tag historical `330 bar / 1.450 m` modules explicitly as frozen legacy LC-5/-7 baselines.
- **Acceptance Criteria:** Single canonical constant source (`j1_hydraulics.py` / `dx300_params.py`) used across all active J1 scripts; zero silent unit-conversion mismatches.
- **Dependencies:** Missing OEM Spec #4.
- **Responsible Agent:** Hydraulics + Software Engineer.

### W02-09 — Asymmetric Friction/Loss Modeling (Boom-Only) & Stiff `c_flow = 1e8` Throttle
- **Severity:** **P2**
- **Location:** `dx300sim/flex8dof.py:49-54, 212-225, 257-258`, `dx300sim/flex8dof_pump.py:1-40`, `rl/09b_hyd_params.py:7-13`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E4 / E5**
- **Reproduction:** Run `ws02_part2.py` Test F (`c_flow / J_boom = 5.21e5 s^-1` stiffness; boom alone allowed full `494 L/min`). Inspect `flex8dof.py:257-258`: only `tau[1]` receives friction/flow losses; arm, bucket, and swing have zero cylinder/motor friction, zero leakage, and zero flow limits unless `supply` is enabled.
- **Consequences:** Boom energy comparisons include `~3.7 kJ` cylinder friction while arm/bucket/swing have zero seal/motor losses; `flex8dof_pump.py` + `rl/09b_hyd_params.py` (`20 bar`, `0.85`) only covers single-axis boom moves and cannot represent 4-axis excavator pump energy.
- **Recommended Fix:** Extend calibrated seal/motor friction and leakage laws uniformly to all four axes (once OEM/test data are available), deprecate `c_flow = 1e8` in favor of physical valve/pump flow dynamics, and clearly scope `flex8dof_pump.py` as a historical single-axis proxy only.
- **Acceptance Criteria:** All four actuators share consistent loss modeling and energy attribution; no single-axis stiff penalty throttle remains in active multi-axis models.
- **Dependencies:** Missing OEM Spec #3 & #7.
- **Responsible Agent:** Hydraulics Engineer.

### W02-10 — Complete Absence of Hydraulic Thermal Dynamics & Oil Temperature/Viscosity Effects
- **Severity:** **P3** (becomes **P1** if claiming continuous duty-cycle efficiency or fuel/cooling budgets)
- **Location:** `dx300sim/flex8dof.py`, `dx300sim/j1_hydraulics.py`, `matlab/lab08a/build_stage4.m:102-104`, `matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E5**
- **Reproduction:** Code inspection of all Python and Simscape models (`Isothermal Liquid (IL)` blocks with constant `nu_oil = 46 cSt`, `rho_oil = 870 kg/m³`, `beta = 1.5 GPa`).
- **Consequences:** Relief valve heat (`132 kJ` in a single 3.4 s damped boom-down move in `lab09b2`), throttling heat (`179–311 kJ` valve losses), viscosity shifts (`ISO VG46` drops ~4× from 20°C to 60°C), and cooler fan parasitic load are completely excluded.
- **Recommended Fix:** State explicitly in thesis scope that all simulations are **isothermal single-cycle models** (fixed ~40–50°C ISO VG46 viscosity) and do not predict thermal equilibrium, oil warming, or hydraulic cooler fan power. For multi-cycle duty/fuel claims, add a lumped thermal-oil energy balance.
- **Acceptance Criteria:** Explicit isothermal boundary statement in methods/limitations; heat-rejection accounting if duty-cycle fuel modeling is added later.
- **Dependencies:** Missing OEM Spec #5 & #6.
- **Responsible Agent:** Hydraulics Engineer.

### W02-11 — Synthetic Fault Models (`ml/01`, `ml/02`) Lack Hydraulic Physics; Dead Code & Missing Guards in `j1_hydraulics.py` / `flex8dof.py`
- **Severity:** **P3**
- **Location:** `ml/01_fault_iforest.py:12-21`, `ml/02_lstm_autoencoder.py:15-23`, `dx300sim/j1_hydraulics.py:31-38`, `dx300sim/flex8dof.py:102-103`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E5**
- **Reproduction:** Run `ws02_part2.py` Tests B4 and B5: `H.regulated_drive([np.nan, 0, 0, 0], np.ones(4), 100, 0.85)` returns `[nan, 0, 0, 0]` without raising `ValueError`; `F.boom_cyl` at `L = 0` emits `RuntimeWarning: invalid value encountered in scalar divide` instead of raising `ValueError`. Inspect `ml/01` and `ml/02`: synthetic two-Gaussian curves with arbitrary `350 bar` spikes.
- **Consequences:** `ml/01` and `ml/02` cannot support predictive maintenance or hydraulic fault-detection claims (HYD-011). `regulated_drive` is unreferenced outside `test_j1_balance.py` and lacks NaN/Inf validation. `boom_cyl` lacks a zero-length guard.
- **Recommended Fix:** Quarantine `ml/01` and `ml/02` as toy ML prototypes until physical fault models (calibrated leakage orifice, relief drift, cavitation) or measured DX300 fault logs exist; add `np.isfinite` guard to `regulated_drive` (or remove dead code) and zero-length guard (`if L <= 1e-12: raise ValueError(...)`) to `boom_cyl`.
- **Acceptance Criteria:** Finite-input validation passes adversarial NaN/Inf tests across all `j1_hydraulics.py` functions; `ml/01–02` clearly labeled as synthetic prototypes outside validation scope.
- **Dependencies:** Missing OEM Spec #8.
- **Responsible Agent:** Software + Hydraulics Engineer.

---

## 8. Prioritized Correction Recommendations

| Priority | Action Item | Linked Findings | Concrete Target Outcome |
|---:|---|---|---|
| **1 (Immediate / Blocker)** | **Resolve J1 Dig Flow Shortfall (`552–652 L/min` > `494 L/min`) Before Any Full L27 Training** | W02-01, W02-02 | Adjust J1 cycle waypoints/speeds (`configs/24_flex8dof_cycle_fast.yaml`) OR implement physical flow-limited cylinder/valve dynamics so clay, sand, and gravel cycles stay feasible within `494 L/min` and `147.10 kW` (`eta <= 0.85`, `aux >= 2.3 kW`). Gate `tools/j1_verify.py` on full-cycle flow/power feasibility across all soils. |
| **2 (High)** | **Upgrade Simscape `Excavator_Complete` Parameter Overlay to True DX300LCA Specs & Rerun Fluids** | W02-05, W02-08 | Replace remaining MathWorks defaults (`maxPumpDisp=525`, `swingGearRatio=270`, `swingDisplacement=180`, `stickStroke=1500`, `bucketStroke=1000`, `boomStroke=1450`, `fcnPRV=400`, `2000 rpm`), add pump efficiency/leakage + cross-sensing horsepower limiter (`147.10 kW`), and regenerate `j1_fluids`, `j1_rated`, `j1_port_work`, and `j1_allocation` post-`374c703`. |
| **3 (High)** | **Transition Hydraulic Validation Plant to Two-Chamber Pressure States with Physical Relief & Anti-Cavitation** | W02-02, W02-03, W02-04 | Replace single-chamber `p_equiv` + static `relief_cap` with two-chamber compressible oil ODEs ($p_A, p_B$), relief discharge flow/heat accounting, and anti-cavitation make-up/regeneration valves. Eliminates dynamic overpressure (`340.7 / -357.9 bar`), backpressure masking (`109` vs `245 bar`), and `elastic_gradient` conflict. |
| **4 (Medium)** | **Add 2-Bank Shared-Pressure Manifold Accounting & Calibrated Auxiliary Load to Supply Screen** | W02-06, W02-08 | Account for P1/P2 tandem bank max-pressure metering losses (`+6–8%` to `+32–37%` energy impact), populate pilot pump baseline (`~2.33 kW` shaft + fan/parasitic bracket), and adopt `SWING_CRACK_PA` (`269.683 bar`) consistently as the canonical LCA default. |
| **5 (Medium)** | **Fix Compliance/Damping Hygiene & Run Aerated-Oil Sensitivity (`beta = 0.7–1.5 GPa`)** | W02-07, W02-09 | Parameterize `Vm` and recompute swing `k[0]` inside `kvec(q, p)`; fix `Vh` dual-cylinder scaling; address stale empty-bucket `D` under payload; extend seal friction beyond boom; publish controller robustness over `beta in [0.7, 1.5] GPa`. |
| **6 (Low / Hygiene)** | **Harden Edge Guards & Scope Boundaries** | W02-10, W02-11 | Add `np.isfinite` guard to `regulated_drive` (or prune dead code), guard `L == 0` in `boom_cyl`, explicitly state isothermal single-cycle scope, and quarantine `ml/01–02` as synthetic non-physical prototypes until real fault data exist. |
