# Workstream 03 — Energy and Diesel Engine Engineering Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Audited Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Prior Audit Baseline:** `199421d` (Codex remediation window: `38d7373..70163d6`, 7 commits)  
**Audit Role:** Workstream 03 — Energy and Diesel Engine Engineering (Senior Powertrain & Energy Systems Engineer)  
**Report Path:** `/home/ahmed/ahmed/dx300-sim/audits/comprehensive_verification/03_ENERGY_DIESEL_AUDIT.md`

---

## Evidence Classification & Severity Legend

| Code | Definition |
|---|---|
| **E1** | Primary OEM documentation traced in repository parameter/source registers (`SP002026`, `SP000031`, `SP000068`, `SP001751`, `SP002030`, `DX300LCA` / `DX300LC` / `DX300LC-5` / `DX300LC-7` brochures, Kawasaki `K5V140` catalogue in `docs/j1_parameters.csv` & `docs/j1_sources.csv`). |
| **E2** | Secondary academic/engineering literature and standard heavy-duty powertrain thermodynamics (Willans-line affine IC engine theory, ISO 8178 C1 / SAE J1995 Tier-2/3 8 L diesel BSFC bounds, mobile open-center hydraulic loss literature). |
| **E3** | Independent numerical computation or adversarial test executed directly on commit `70163d6` via `.venv/bin/python` (exact commands and observed values recorded below; scratch scripts preserved in session scratch). |
| **E4** | Direct static inspection of tracked repository source, configuration, CSV/MAT logs, and MATLAB/Simscape files at SHA `70163d6`. |
| **E5** | Unverified estimate, placeholder (`PH` / `[CHECK]`), missing hardware measurement, or external evidence outside the audit sandbox. |

**Severity:** `P0` = Critical (physical invalidity, impossible power/flow demand, or core missing subsystem blocking fuel/energy claims), `P1` = High (major quantitative energy-chain omission, accounting defect, or non-conservative artifact), `P2` = Medium (edge-case accounting bug, deprecated terminology, or surrogate uncertainty gap), `P3` = Low, `P4` = Informational / Scope boundary.

**Inaccessible External Evidence (Explicit Note):** External Thesis Hub / Google Drive documents (`R01–R09`) and `/home/ahmed/ahmed/SETUPO/` are outside the audit sandbox and could not be inspected (**E5**). All OEM specifications below are verified through tracked repo registers (`docs/j1_parameters.csv`, `docs/j1_sources.csv`, `docs/j1_evidence.md`), and all dynamic/energy claims are verified independently from repo source code and saved Simscape traces (`runs/j1_*.csv`).

---

## 1. Executive Summary & Audited State

An independent powertrain, hydraulic-to-mechanical energy boundary, and full-cycle energy conservation audit was performed at commit `70163d6b0795e60c3447e6c9f85862e2fd86018e`. We independently inspected `dx300sim/flex8dof.py`, `dx300sim/flex8dof_cycle.py`, `dx300sim/flex8dof_ctrl.py`, `dx300sim/flex8dof_env.py`, `dx300sim/flex8dof_pump.py`, `dx300sim/j1_hydraulics.py`, `dx300sim/j1_cycle_env.py`, `dx300sim/bucket_soil.py`, `tools/j1_energy.py`, `tools/j1_verify.py`, `tools/j1_duty.py`, `tools/j1_screen.py`, `tools/j1_evidence.py`, `rl/09b_hyd_params.py`, `rl/lab09_common.py`, `matlab/excavator3d/`, `matlab/flex8dof/`, and `paper/`, and executed independent full-cycle energy-balance, relief-cap, supply-mode, Simscape-trace, and Willans-line/BSFC calculations using `.venv/bin/python`.

### Bottom-Line Assessment

1. **Zero Diesel Engine Physics Exists Anywhere in Python or Simscape (W03-01, P0):** Neither the Python 8-DOF digital twin nor the MATLAB/Simscape `Excavator_Complete.slx` model contains a diesel engine model—no crankshaft speed state $\omega_e$, rotational inertia $J_e$, torque-speed curve $T_{\max}(\omega_e)$, governor droop, EPPR speed-sensing pump-torque regulator, BSFC map, fuel-rate integrator, or parasitic fan/alternator/pilot load dynamics. In Simscape, `nominalEngineSpeed = 2000` (`Excavator_Init_Params.m:161`) is an **unused dead variable**; the actual prime mover is an infinite-torque constant-speed source (SID `:164`, hardcoded `1500 rpm` in backup / overridden to `1900 rpm` in `j1_rated`). Consequently, `fluids_backup` draws **544.07 kW** (`3,463.7 N·m` = **3.70×** DE08TIS rated power / **4.11×** peak torque), and `j1_rated` (`140 cc/rev @ 1900 rpm`) draws **288.28 kW** (`1,448.9 N·m` = **1.96×** rated power / **1.72×** peak torque), exceeding `147.10 kW` for **11.73 s (37.8%)** and exceeding peak engine torque (`843.4 N·m`) for **10.75 s**.
2. **Mechanical 8-DOF Energy Balance Closes to `0.002%–0.026%` ONLY When `elastic_gradient=True` (E3):** Our independent term-by-term integrator confirms that when `elastic_gradient=True` and `relief_cap=False`, mechanical energy closure holds to **+0.0103 kJ (0.0021%)** on 18 s clay (`486.05 kJ` gross drive), **+0.0319 kJ (0.0077%)** on sand (`411.73 kJ`), and **+0.0312 kJ (0.0066%)** on gravel (`473.16 kJ`). However, `elastic_gradient` remains **`False` by default** in `F.params()`, `C.setup()`, `rl/21,24,25,26`, `FlexBoomEnv`, and `matlab/flex8dof/dyn_flex.m` (injecting exact parametric stiffness drift `+0.084` to `+0.161 kJ` per cycle), and `relief_cap=True` (permitted when `elastic_gradient=False`) produces **8.285 kJ** peak phantom stored-energy drift in `0.25 s` with zero relief-dissipation accounting (**W03-06, P1**).
3. **Every Benchmark Cycle Violates the `494 L/min` Pump Flow Limit, and `j1_hydraulics.supply_state()` Fails Both Strictly and Softly (W03-03, P0):** Independent full-cycle screening reveals pooled inlet demand exceeds the official `494 L/min` (`2 × 247 L/min`) DX300LCA delivery in **all** 18 s and 23.85 s cycles during digging: **611.4 L/min** (`clay`, `1.100 s > 494`), **552.4 L/min** (`sand`, `1.260 s`), **652.3 L/min** (`gravel`, `1.345 s`), **535.1 L/min** (`none`, `1.395 s`), and **535.1 / 511.3 L/min** (`Lab 21` `dig` + `lift`, `2.930 s`). Strict supply mode crashes at `t = 0.975 s` (`ValueError: Infeasible inlet flow or shaft power`); soft mode (`reject_shortfall=False`) scales torque without constraining velocity, breaking continuity and **raising peak flow from `611.4` to `620.0 L/min`**.
4. **Actuator Mechanical Work Captures Less Than Half of Engine Shaft Demand (W03-04, P1):** On the 18 s clay cycle, `486.05 kJ` of gross actuator drive includes `252.12 kJ` (**51.9%**) of negative/overrunning work (100% throttled to heat in a conventional DX300LCA) and omits valve pressure margins (`+164.3` to `+302.6 kJ`), tandem-pump load-interference throttling (`+13%` to `+72%` on simultaneous multi-axis moves), pump inefficiency (`+79.7` to `+222.4 kJ`), and continuous auxiliaries (`+144.0` to `+324.0 kJ` at `8–18 kW`, including `2.19 kW` continuous pilot pump shaft draw). Realistic nominal engine shaft energy is **`1,037.0 kJ`** (`57.6 kW` mean, `39.2%` load factor, **`164.1 kW` peak** exceeding `147.1 kW` for `0.540 s`), more than **2.13×** the model's `486.05 kJ` actuator metric. The legacy boom-only proxy (`flex8dof_pump.py`) gives `359.15 kJ` (**−65.4%** below nominal engine demand).
5. **Hidden Accounting Defects in `tools/j1_energy.py` & Stale Committed CSVs (W03-05, P1):** `tools/j1_energy.py:127-129` bypasses `F.actuator_torque()`/`F.drive_power()`, silently ignoring `p["supply"]` (**+615.0% power overreport** when supply throttling is active: `546.94 kW` vs `76.50 kW`), ignores `p["sat"]`/`p["boom_losses"]`, assumes `dig` is always step `k=0` (`log[k]`), and evaluates initial storage with `payload=0`. Furthermore, committed `rl/j1_l25.csv`, `rl/j1_l26.csv`, and `configs/27_j1_protocol.yaml` are stale pre-Codex artifacts (`clay`: committed `1380.5 kg / 507.52 kJ post-loss / 2.25° boom error` vs live `1467.8 kg / 486.00 kJ pre-loss / 8.68° boom error`).
6. **Bounded Diesel Fuel & Productivity Surrogate (E2/E3/E4, Non-OEM):** Using a physically grounded Willans-line + Tier-2/3 8 L BSFC framework for DE08TIS (`1900 rpm`, `8.071 L`), the 18 s clay cycle burns **`13.5–18.1–24.0 L/h`** (`90.3 mL/cycle` nominal, `5.93%–7.18%–8.57%` overall fuel-to-useful-work efficiency, **`0.093–0.111–0.134 L/m³`** at `163.1 m³/h` theoretical / `135.9 m³/h` at 83% job efficiency). Crucially, slowing from the 18.00 s cycle (`Lab 24`) to 23.85 s (`Lab 21`) reduces hourly burn (`15.2 vs 17.4 L/h`) but **increases fuel per bucket by +15.9%** (`100.7 vs 86.9 mL/cycle`) because FMEP + auxiliary parasitics run 5.85 s longer per cycle—a powertrain effect completely invisible to mechanical-work optimization.

---

## 2. Diesel Engine Specification & Model Gap Audit

### 2.1 DX300 Engine Specifications Across Machine Generations

All OEM figures are verified against `docs/j1_parameters.csv` and `docs/j1_sources.csv` (**E1**), with derived torque, torque-reserve, BMEP, and corner-power quantities computed independently (**E3**).

| Machine Generation | Engine Model | Displacement $V_d$ [L] | Rated Power [kW @ rpm] | Rated Torque $T_r$ [N·m] | Peak Torque $T_{\max}$ [N·m @ rpm] | Torque Reserve [%] | Power @ $T_{\max}$ [kW] | BMEP Rated / Peak [bar] | Main Pumps [L/min] | Pilot [cc/rev, L/min] | Evid. |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **DX300LCA (5001+)** *(J1 primary target)* | **Doosan DE08TIS** (6-cyl turbo-intercooled, mech. gov.) | `8.071` | `147.10` (`200 PS`, `147 kW` net J1349) @ `1900` | `739.3` | `843.4` (`86 kgf·m`) @ `1300` | `14.1%` | `114.8` | `11.5 / 13.1` | `2 × 247` (`K5V140DT`) | `15`, `28.5 @ 1900` | **E1, E3** |
| **DX300LC** *(Tier-3 sibling)* | **Doosan DL08** (6-cyl common rail) | `7.640` | `147.00` (net) @ `1900` | `738.8` | `911.0` @ `1300` | `23.3%` | `124.0` | `12.2 / 15.0` | `2 × 247` | `28.5` | **E1, E3** |
| **DX300LC-5** *(Tier-4F)* | **Doosan DL08P** *(not Scania DC09)* | `7.640` | `202.0` gross / `198.8` net (J1349) @ `1800` | `1071.6` / `1054.7` | `1275.0` @ `1300` | `19.0%` / `20.9%` | `173.6` | `17.6 / 21.0` | `2 × 248 @ 1800` | `27` | **E1, E3** |
| **DX300LC-7** *(Stage V)* | **Doosan DL08V** *(not Scania DC09)* | `7.640` | `202.0` gross @ `1800` | `1071.6` | `1275.0` @ `1300` | `19.0%` | `173.6` | `17.6 / 21.0` | `2 × 248 @ 1800` | `27` | **E1, E3** |

**Key Variant Discrepancies & Corrections:**
1. **Scania DC09 clarification:** The DX300LC-5 and DX300LC-7 do **not** use the Scania DC09 engine; `docs/j1_parameters.csv:32-34` confirms Doosan's in-house 7.64 L **DL08P** (LC-5) and **DL08V** (LC-7) at `202 kW @ 1800 rpm` and `1275 N·m @ 1300 rpm`. (Scania DC09 powers larger 34–38 t Doosan excavators such as DX340LC-5 / DX380LC-5.)
2. **DE08TIS vs DL08 lugging difference:** Despite identical `147 kW @ 1900 rpm` ratings, the common-rail DL08 has **+8.0% higher peak torque** (`911 vs 843.4 N·m`) and **23.3% vs 14.1% torque reserve**. Under transient digging spikes, the DE08TIS lugs down and approaches stall significantly earlier than the DL08, making EPPR speed-sensing pump-torque control (`SP002030 pp.57–58`) critical.
3. **DE08TIS vs DL08P/V power gap:** Transferring LC-5/-7 operating weights, bucket masses, or cycle speeds to a DE08TIS plant ignores a **+37.3% rated power** and **+51.2% peak torque** disparity.
4. **Hydraulic Corner Power vs Engine Rating (E3):**
   - Official DX300LCA main relief `330 kgf/cm² = 323.61945 bar` × `494 L/min` = **`266.45 kW` (`1.81×` DE08TIS rated power)** (`dx300sim/j1_hydraulics.py:8`).
   - Pressure-up mode `350 kgf/cm² = 343.23275 bar` × `494 L/min` = **`282.59 kW` (`1.92×` DE08TIS rated power)**.
   - Note: `paper/sec5_method.tex:24` still quotes the pre-14-Dec stale value `271.7 kW` (computed with `330 bar` instead of `330 kgf/cm²`).
   - Because hydraulic corner power is `1.81×` engine power, simultaneous high-pressure full-flow operation is **physically impossible** without Kawasaki `K5V140DT` hyperbolic constant-power destroking (`Q_pump ≤ η_p (P_eng - P_aux) / p_pump`).
5. **Continuous Pilot Pump Parasitic Draw (E1, E3):** The DX300LCA pilot gear pump is `15 cm³/rev` at `40 kgf/cm² = 39.2266 bar` (`docs/j1_parameters.csv:13,22`). At `1900 rpm`, delivery is `28.50 L/min`, imposing **`1.86 kW` hydraulic** (`2.19 kW` shaft at `85%` gear-pump efficiency) continuously—even at high idle with all joysticks centered.

### 2.2 Codebase Powertrain Model Inventory (What Exists vs What Is Missing)

A full repository search (`grep` across `dx300sim/`, `tools/`, `configs/`, `rl/`, `matlab/`, `paper/`) confirms the following powertrain capability matrix (**E4**):

| Powertrain / Energy Component | Python `dx300sim/` Status | Simscape `Excavator_Complete.slx` Status | Physical Impact of Omission |
|---|---|---|---|
| **Engine speed state $\omega_e(t)$ & inertia $J_e$** | **Absent** | **Absent** (SID `:164` Constant block `1500` or `1900 rpm`; `nominalEngineSpeed = 2000` in `Excavator_Init_Params.m:161` is unused!) | Zero engine lugging, zero speed droop, infinite transient shaft inertia |
| **Torque-speed curve $T_{\max}(\omega_e)$ & governor** | **Absent** (only static scalar `shaft_kw` in opt-in `j1_hydraulics.py`, unused in all configs) | **Absent** (infinite torque source: hits `3,463.7 N·m` in backup, `1,448.9 N·m` in `j1_rated`) | Physically impossible `288–544 kW` peaks without stalling |
| **BSFC map / Willans fuel rate / idle burn** | **Absent** | **Absent** | Cannot compute L/h, g/kWh, L/m³, CO₂, or cycle-time vs idle fuel trade-offs |
| **EPPR / cross-sensing P-Q pump torque control** | **Absent** (`j1_hydraulics.supply_state` scales torque only, no displacement dynamics or velocity continuity) | **Absent** (`j1_bound` freezes displacement at `70.68 cc/rev`, cutting bucket travel `-40.6%`) | Cannot simulate real constant-power destroking under load |
| **Pump volumetric & hydromechanical losses** | **Absent** in ODE (`eta` scalar only in post-hoc `j1_allocation.csv` / `j1_hydraulics.py` / `09b_hyd_params.py`) | **Zero loss!** (`rl/j1_pump.csv`: `shaft_kJ == logged_hyd_kJ` to 10 digits, `peak_leak_kg_s == 0`) | Underpredicts shaft demand by `12%–25%` (`1/η_p - 1`) |
| **Valve metering, load-interference & relief bypass** | **Absent** in 8-DOF ODE (only `c_flow` boom throttle; constant `20 bar` in legacy `09b`) | Present in Simscape, but uncalibrated (`400 bar` fcn PRV, open-center loses `59.5%–70.8%` of shaft energy!) | Underpredicts real hydraulic energy by `25%–75%` in Python |
| **Auxiliary loads (pilot, cooling fan, alternator, HVAC)** | Optional constant `auxiliary_kw` in `j1_hydraulics.py:62` (defaults `0.0`, unused in all configs/scripts; omitted in `j1_evidence.py:162`) | **Absent** | Underpredicts engine shaft load by `8–18 kW` (`144–324 kJ` per 18 s cycle) |
| **Transient smoke limit / turbocharger lag** | **Absent** | **Absent** | Overstates acceleration responsiveness during sudden dig impact |

---

## 3. Independent Full-Cycle Energy Balance & Subsystem Boundary Audit

### 3.1 Subsystem Energy Boundary Map (Fuel-to-Soil)

A physically complete excavator energy chain spans nine boundaries:

$$\dot{E}_{\text{fuel}} \xrightarrow{\eta_{\text{ind}},\,\text{FMEP}} P_{\text{brake}} \xrightarrow{-P_{\text{aux}}} P_{\text{pump,shaft}} \xrightarrow{\eta_{\text{pump}}} P_{\text{hyd,out}} \xrightarrow{-\Delta P_{\text{valve,relief,interf}}} P_{\text{act,gross}} \xrightarrow{-P_{\text{fric,B,D}}} P_{\text{link}} \longrightarrow \dot{E}_{\text{KE}}+\dot{E}_{\text{PE}}+\dot{V}_{\text{el}}+P_{\text{soil}}+P_{\text{mass}}$$

In `dx300sim/flex8dof.py` + `flex8dof_cycle.py`, **only the rightmost three stages** ($P_{\text{act,gross}} \to P_{\text{link}} \to$ mechanical/elastic/soil/mass states) are dynamically modeled, and actuator friction is modeled on the **boom axis only** (`boom_losses=True`; arm, bucket, and swing cylinder/motor friction are `0`).

### 3.2 Exact 8-DOF Mechanical Energy Balance Equations

For the 8-DOF state $x = [q, \dot q, \theta, \dot\theta]^\top \in \mathbb{R}^{16}$, total stored mechanical + elastic energy is:

$$E_{\text{stored}}(x, m_p) = \underbrace{\frac{1}{2}\dot q^\top M(q, m_p)\dot q}_{\text{KE}_{\text{links}}} + \underbrace{\frac{1}{2}\dot\theta^\top J \dot\theta}_{\text{KE}_{\text{act}}} + \underbrace{\frac{1}{2}(\theta - q)^\top K(q)(\theta - q)}_{V_{\text{elastic}}} + \underbrace{g\,m_{\text{empty}}^\top z_{\text{COM}}(q)}_{\text{PE}_{\text{links}}} + \underbrace{g\,m_p\,z_{\text{COM},3}(q)}_{\text{PE}_{\text{payload}}}$$

Taking the exact time derivative along trajectories of `F.dyn()` (with constant payload $m_p$ inside each 50 ms hold, using $\dot q^\top h = \frac{1}{2}\dot q^\top \dot M \dot q$):

$$\frac{dE_{\text{stored}}}{dt} = \underbrace{\tau_{\text{act}}^\top \dot\theta}_{P_{\text{drive,net}}} - \underbrace{\tau_{\text{boom,loss}}\dot\theta_2}_{P_{\text{boom,loss}}} - \underbrace{\dot\theta^\top B\dot\theta}_{P_B} - \underbrace{(\dot\theta-\dot q)^\top D(\dot\theta-\dot q)}_{P_D} + \underbrace{\tau_{\text{ext}}^\top \dot q}_{P_{\text{soil}}} + \underbrace{\mathbb{I}_{\neg\text{grad}}\,\frac{1}{2}(\theta-q)^\top \dot K(q)(\theta-q)}_{P_{\text{param},K}\text{ (error if grad OFF)}} + \underbrace{\mathbb{I}_{\text{cap}}\,(s_{\text{lin}}-s_{\text{cap}})^\top(\dot\theta-\dot q)}_{P_{\text{clip}}\text{ (unaccounted if relief\_cap ON)}}$$

Integrating across all $N$ control holds with instantaneous payload updates $m_{p,k} \to m_{p,k+1}$ at step boundaries $t_k$ gives the exact discrete-continuous open-control-volume energy balance:

$$R = \underbrace{(E_{\text{drive,gross}} - E_{\text{drive,neg}})}_{E_{\text{drive,net}}} - E_{\text{boom,loss}} - E_B - E_D + E_{\text{soil}} + E_{\text{mass,jump}} - \Delta E_{\text{stored}}$$

where $E_{\text{mass,jump}} = \sum_k \big[E_{\text{stored}}(x(t_k), m_{p,k+1}) - E_{\text{stored}}(x(t_k), m_{p,k})\big]$. For a conservative elastic model (`elastic_gradient=True`, `relief_cap=False`), $R \equiv 0$ up to quadrature/ODE tolerance.

### 3.3 Independent Full-Cycle Energy Balance Verification (E3)

We independently simulated and integrated **10 full working cycles** at SHA `70163d6` (`fine = 0.005 s`, `dt = 0.05 s`, `Radau rtol=1e-6, atol=1e-8`, evaluating exact left and right limits at every 50 ms hold boundary; script `ws03_energy_audit.py`).

| Case (`SHA 70163d6`, `fine=5 ms`) | $T$ [s] | Peak Pay. [kg] | $E_{\text{gross}}$ [kJ] | $E_{\text{neg}}$ [kJ] | $E_{\text{boom,loss}}$ [kJ] | $E_B+E_D$ [kJ] | $E_{\text{soil}}$ [kJ] | $E_{\text{mass}}$ [kJ] | $\Delta E_{\text{stored}}$ [kJ] | $E_{\text{param},K}$ [kJ] | Residual $R$ [kJ] | $|R|/E_{\text{gross}}$ [%] | $Q_{\max}$ [L/min] | $P_{\max}$ [kW] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`clay_grad_on`** *(L27 match)* | 18.00 | 1467.8 | **486.05** | 252.12 | 3.37 | 5.88 | −137.53 | −92.53 | −5.40 | −0.160 | **+0.0103** | **0.0021%** | **611.4** | 104.4 |
| **`clay_grad_off`** *(default!)* | 18.00 | 1467.8 | 486.34 | 252.39 | 3.37 | 5.88 | −137.53 | −92.48 | −5.48 | −0.161 | **+0.1708** | **0.0351%** | 611.6 | 104.6 |
| **`sand_grad_on`** | 18.00 | 1734.7 | **411.73** | 251.62 | 3.30 | 5.80 | −49.82 | −106.57 | −5.40 | −0.084 | **+0.0319** | **0.0077%** | **552.4** | 73.5 |
| **`sand_grad_off`** *(default!)* | 18.00 | 1735.1 | 411.96 | 251.89 | 3.30 | 5.80 | −49.82 | −106.51 | −5.49 | −0.084 | **+0.1163** | **0.0282%** | 552.5 | 73.6 |
| **`gravel_grad_on`** | 18.00 | 1728.7 | **473.16** | 253.90 | 3.32 | 5.90 | −109.78 | −105.63 | −5.40 | −0.142 | **+0.0312** | **0.0066%** | **652.3** | 73.4 |
| **`none_full_grad_on`** *(L24)* | 18.00 | 2286.0 | **442.21** | 279.95 | 3.74 | 6.44 | 0.00 | −157.40 | −5.38 | −0.137 | **+0.0520** | **0.0118%** | **535.1** | 94.7 |
| **`none_full_grad_off`** *(L24 def.)* | 18.00 | 2286.0 | 442.50 | 280.24 | 3.74 | 6.44 | 0.00 | −157.36 | −5.46 | −0.138 | **+0.1888** | **0.0427%** | 534.7 | 94.8 |
| **`none_zero_payload`** | 18.00 | 0.0 | **263.38** | 259.03 | 3.66 | 6.14 | 0.00 | **0.00** | **−5.38** | +0.082 | −0.0706 | 0.0268% | **535.1** | 57.3 |
| **`lab21_23p86s_grad_on`** *(L21)* | 23.85 | 2286.0 | **458.20** | 285.50 | **12.87** | 6.88 | 0.00 | −158.10 | −5.26 | −0.157 | +0.1183 | 0.0258% | **535.1** | 108.4 |
| **`clay_supply_soft`** *(147kW/494Lpm)* | 18.00 | 1465.7 | 485.79 | 252.09 | 3.37 | 5.88 | −137.40 | −92.45 | −5.40 | −0.160 | +0.0104 | 0.0021% | **620.0** | 102.9 |

*(Cross-check against `python -m tools.j1_verify` at `fine = 2.5 ms` on `clay_grad_on`: `drive_kJ = 485.9977 kJ`, `negative_kJ = 252.0358 kJ`, `loss_kJ = 3.3711 kJ`, `damping_kJ = 5.9264 kJ`, `soil_kJ = -137.5300 kJ`, `mass_kJ = -92.5348 kJ`, `stored_change_kJ = -5.3994 kJ`, `residual_kJ = -0.000857 kJ [0.00018%]` — exact agreement!)*

### 3.4 Forensic Findings From the Term-by-Term Decomposition

#### (a) Non-Conservative Elastic Potential (`elastic_gradient=False` Default)
Comparing `grad_off` vs `grad_on` proves the exact analytical identity $R_{\text{off}} - R_{\text{on}} = -E_{\text{param},K}$:
- Clay: `+0.1708 − (+0.0103) = +0.1605 kJ` vs `-E_param_K = +0.1605 kJ` (residual inflated **16.6×**).
- Sand: `+0.1163 − (+0.0319) = +0.0844 kJ` vs `-E_param_K = +0.0844 kJ` (residual inflated **3.6×**).
- None (full): `+0.1888 − (+0.0520) = +0.1368 kJ` vs `-E_param_K = +0.1375 kJ` (residual inflated **3.6×**).

Although Codex verified conservative releases in `tests/test_j1_energy_audit.py` and enabled `elastic_gradient=True` inside `j1_cycle_env.py:30` and `tools/j1_energy.py:64`, **`F.params()` (`dx300sim/flex8dof.py:18-94`), `C.setup()`, `rl/21,24,25,26`, `FlexBoomEnv`, and `matlab/flex8dof/dyn_flex.m` ALL still default to `elastic_gradient=False`**.

#### (b) Relief Torque Clipping (`relief_cap=True`) Destroys Energy Without Accounting
We executed an independent zero-damping, zero-command release (`B=0, D=0, tau_fn=0`, `t ∈ [0, 0.25 s]`, `RK45 rtol=1e-7, atol=1e-9`) starting from `130%` of static relief spring deflection (`q = [0, 20, -85, -55]°`, `v = [0, 0.2, -0.2, -0.2] rad/s`):
- Conflict guard verified: `F.dyn()` raises `ValueError("Conservative stiffness requires unclipped elastic torque")` if both `elastic_gradient=True` and `relief_cap=True` (`dx300sim/flex8dof.py:261-262`).
- **With default `elastic_gradient=False` + `relief_cap=False`:** $E_0 = 116.8950\text{ kJ}$, $E_{\text{end}} = 116.8628\text{ kJ}$, $\Delta E = -0.0322\text{ kJ}$, peak drift `0.0562 kJ` (pure omitted stiffness gradient).
- **With default `elastic_gradient=False` + `relief_cap=True`:** $E_0 = 116.8950\text{ kJ}$, $E_{\text{end}} = 116.3941\text{ kJ}$, $\Delta E = -0.5009\text{ kJ}$, **peak phantom stored-energy drift = `8.2852 kJ` (`8,285 J`!)**, unaccounted clipping work integral = `-1.2534 kJ`. Clipping $s$ inside `spring_torque()` without a hydraulic pressure state, relief flow discharge, or thermal dissipation sink breaks conservation by kilojoules during transient shocks.

#### (c) Instantaneous Payload Mass-Jump Discontinuities & Non-Periodic End-State Deficit
Decomposing `E_mass_jump` and `delta_stored` in `clay_grad_on`, `sand_grad_on`, and `none_full_grad_on` reveals three subtle physical artifacts (**E3**):

| Energy Artifact Term [kJ] | `clay_grad_on` (`1467.8 kg`) | `sand_grad_on` (`1734.7 kg`) | `gravel_grad_on` (`1728.7 kg`) | `none_full_grad_on` (`2286.0 kg`) | `lab21_23p86s` (`2286.0 kg`) |
|---|---:|---:|---:|---:|---:|
| `pickup_PE` (mass added below ground, $z_{\text{COM}} \approx -2.1\text{ to }-1.6\text{ m}$) | `−33.193` | `−40.316` | `−39.515` | `−36.182` | `−36.168` |
| `dump_PE` (mass removed at truck height, $z_{\text{COM}} \approx +4.2\text{ to }+5.3\text{ m}$) | `−60.536` | `−67.604` | `−67.458` | `−121.162` | `−121.926` |
| **Net useful payload lift** $= -(\text{pickup\_PE}+\text{dump\_PE})$ | **`+93.729`** | **`+107.920`** | **`+106.972`** | **`+157.344`** | **`+158.094`** |
| **`pickup_KE` (unphysical free KE injected on mass pickup!)** | **`+1.196`** | **`+1.351`** | **`+1.347`** | `+0.001` | `+0.001` |
| **`dump_KE` (KE lost on instant release at end of dump)** | `−0.001` | `−0.002` | `−0.002` | `−0.059` | `−0.005` |
| **`delta_PE_links` (closed-cycle boom-lag PE deficit!)** | **`−5.659`** | **`−5.662`** | **`−5.662`** | **`−5.642`** | **`−5.291`** |
| `delta_KE_links + delta_V_elastic` (residual end motion/strain) | `+0.260` | `+0.259` | `+0.260` | `+0.260` | `+0.034` |
| **`delta_stored_total`** (should be `0` on periodic cycle) | **`−5.399`** | **`−5.403`** | **`−5.403`** | **`−5.382`** | **`−5.257`** |
| End boom tracking error `q_end[1] - q_start[1]` [deg] | **`−1.460°`** | **`−1.461°`** | **`−1.461°`** | **`−1.456°`** | **`−1.371°`** |

1. **Free KE injection during digging (`+1.20` to `+1.35 kJ`):** When `run_cycle` steps `m[2]` upward at fixed velocity $\dot q$ without an accretion momentum-drag force $F_{\text{acc}} = -\dot m v_{\text{tip}}$, the open-system mass jump injects $+\frac{1}{2}\Delta m\,v^2 = +1.20\text{ to }+1.35\text{ kJ}$ of free kinetic energy (physically, accelerating stationary soil up to bucket speed requires $2 \times \frac{1}{2}\dot m v^2$ of actuator work—half to KE and half to inelastic collision heat).
2. **Instantaneous step dump at `t = 12.46 s`:** In `configs/24_flex8dof_cycle_fast.yaml:16`, the full `1,468–2,286 kg` payload stays inside the bucket for the entire `3.15 s` `dump` phase while the bucket opens to `0°`, then vanishes instantaneously at the start of `swing_back`, inflating dump-phase torque and creating an unphysical gravity-step transient.
3. **Non-periodic cycle end-state (`−5.40 kJ` borrowed from boom PE):** Because the economical PD finishes `swing_back` sagging **`−1.46°`** below `-5.0°`, every simulated 18 s cycle (even with **zero payload**: `none_zero_payload` gives `delta_stored = −5.38 kJ`) borrows `5.40 kJ` from front-attachment gravitational PE instead of closing a true periodic orbit.

#### (d) Pre-Loss vs Post-Loss Sign-Clipping Bias & Lab 21 Throttle Spike
- On `clay_grad_on`, boom friction totals `3.372 kJ` (`2.851 kJ` Coulomb + `0.521 kJ` viscous + `0.000 kJ` throttle). Subtracting friction *before* splitting positive/negative power shifts `E_drive_gross` down by `−1.657 kJ` (`486.046 → 484.388 kJ`) and inflates `E_drive_neg` by `+1.715 kJ` (`252.118 → 253.833 kJ`).
- On `lab21_23p86s_grad_on`, the single-axis stiff boom flow-throttle (`c_flow = 1e8 N·m·s/rad` in `flex8dof.py:223`) **fires during the unoverlapped `lift` phase**, burning **`8.900 kJ`** of artificial throttle work (`boom_loss = 12.868 kJ = 3.196 Coulomb + 0.772 viscous + 8.900 throttle`), causing a **`−10.949 kJ` (`−2.4%`)** post-loss underreporting discrepancy!
- While Codex fixed `drive_power` to pre-loss in `flex8dof.py`, `flex8dof_cycle.py`, `j1_cycle_env.py`, and `tools/j1_energy.py`, **both `FlexBoomEnv` (`dx300sim/flex8dof_env.py:80`) and `C.run_move` (`dx300sim/flex8dof_ctrl.py:241`) still integrate absolute transmitted link power `|s[1] * qd[1]|`**, and committed CSVs (`rl/21_*`, `rl/24_*`, `rl/25_*`, `rl/26_*`) still label non-recovered braking work as `E_regen_kJ`.

#### (e) Full-Cycle Flow Shortfall & `j1_hydraulics.supply_state()` Failure (E3)

| Phase (`clay_grad_on`, `T = 18.00 s`) | Dur. [s] | $E_{\text{gross}}$ [kJ] | $E_{\text{neg}}$ [kJ] | $E_{\text{soil}}$ [kJ] | $V_{\text{swept,all}}$ [L] | $V_{\text{swept,pos}}$ [L] | Peak $Q_{\text{all}}$ [L/min] | Time $Q > 494$ [s] | Peak $P_{\text{gross}+}$ [kW] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`dig`** *(stiff boom + arm + bucket)* | 3.80 | 155.87 | 3.83 | −137.53 | 25.5 | 24.1 | **611.4** *(123.8%)* | **1.100** | **104.4** |
| **`lift_swing`** | 5.55 | 252.10 | 21.63 | 0.00 | 29.1 | 26.2 | 412.1 | 0.000 | 71.4 |
| **`dump`** | 3.15 | 47.46 | 19.60 | 0.00 | 12.1 | 9.3 | 298.8 | 0.000 | 25.6 |
| **`swing_back`** | 5.50 | 30.61 | **207.06** | 0.00 | 19.8 | 6.0 | 278.1 | 0.000 | 27.1 |
| **Total 18 s Clay Cycle** | **18.00** | **486.05** | **252.12** | **−137.53** | **86.5** | **65.7** | **611.4** | **1.100** | **104.4** |

- **Every single cycle exceeds `494 L/min`** during `dig` (`clay 611.4`, `sand 552.4`, `gravel 652.3`, `none 535.1 L/min`) and also during `lift` in `Lab 21` (`511.3 L/min`, total `2.930 s > 494 L/min`).
- **Strict mode (`reject_shortfall=True`)** crashes immediately at `t = 0.975 s` (`ValueError: Infeasible inlet flow or shaft power`, confirming `tools/j1_screen.py`).
- **Soft mode (`reject_shortfall=False`)** in `dx300sim/j1_hydraulics.py:59-80` has two structural physics flaws proven by E3 testing:
  1. Scaling only torque (`torque * fraction`) without enforcing kinematic velocity limits fails to bound flow—in `clay_supply_soft`, peak flow actually **increases from `611.4` to `620.0 L/min`** (`125.5%` of pump capacity)!
  2. Overrunning branches (`torque * speed < 0`) are pooled at zero gauge pressure into the `494 L/min` inlet sum: on an adversarial test (boom lifting at `356.1 L/min` + arm overrunning at `492.4 L/min`, sum `848.5 L/min`), `supply_state()` cuts the boom's positive torque from **`614.6` to `357.8 kN·m` (`−41.8%`)** while leaving the overrunning arm unconstrained!

#### (f) Hidden Accounting Bugs in `tools/j1_energy.py` & Stale Committed CSVs
1. **Supply bypass bug (`tools/j1_energy.py:127-129`):** Hardcodes `applied = np.clip(tau, lo, hi)` and `F.boom_losses(...)` instead of calling `F.drive_power()`. Direct adversarial reproduction with `supply=dict(shaft_kw=100, efficiency=0.85, auxiliary_kw=10, reject_shortfall=False)` yields actual `F.actuator_torque` power = **`76.500 kW`**, while `tools/j1_energy.py:128` computes **`546.940 kW`** (**`+470.44 kW` = `+615.0%` error**)!
2. **Brittle `log[k]` indexing (`tools/j1_energy.py:101`):** Indexes `contact.log` by global step `k`, which silently breaks if `dig` is not segment 0.
3. **Initial storage payload mismatch (`tools/j1_energy.py:150`):** Calls `storage(X[0], p)` with `payload=0` rather than `h["payload"][0]`.
4. **Stale committed CSVs (`rl/j1_l25.csv`, `rl/j1_l26.csv`, `configs/27_j1_protocol.yaml`):** Committed `rl/j1_l25.csv` (Dec 16) reports clay `payload = 1380.53 kg`, `drive_kJ = 507.52 kJ` (post-loss), `residual = +0.157 kJ (0.0309%)`, `peak_boom_deg = 2.25°`. Live `tools/j1_verify.py` / `tools/j1_energy.py` at SHA `70163d6` (with `nominal_control=True` + `elastic_gradient=True` + forward-projected soil fill) produces `payload = 1467.76 kg (+6.3%)`, `drive_kJ = 486.00 kJ (−4.2%, pre-loss)`, `residual = −0.000857 kJ`, and **`peak_boom_deg = 8.68° (+286% boom sag!)`**, while `rl/j1_l25_v2.csv` was never generated or committed.

#### (g) Simscape Fluids 31 s Traces vs DE08TIS Engine Limits (E3)

| Simscape Run (`runs/j1_*.csv`, `T = 31.0 s`) | Pump Limit [cc/rev] | Shaft Speed [rpm] | Peak Flow [L/min] | Peak Shaft Power [kW] | Peak / Rated DE08TIS | Peak Shaft Torque [N·m] | Time $> 147.1\text{ kW}$ [s] | Time $> T_{\max}$ (`843.4 N·m`) [s] | Shaft Energy [kJ] | 3-Axis Port Work [kJ] | 3-Axis / Shaft [%] | Bucket Travel [mm] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`fluids_backup`** | `525` *(demo)* | `1500` | `1342.0` | **544.07** | **3.70×** | **3463.7** | **13.97** *(45.1%)* | *(>14 s)* | 5545.3 | 1618.4 | **29.2%** | 2069.3 |
| **`displacement`** | `140` *(K5V140)* | `1500` | `418.5` | **227.11** | **1.54×** | **1445.8** | **8.22** *(26.5%)* | **9.23** | 2367.6 | 1142.2 | 48.2% | 1763.1 |
| **`rated`** | `140` *(K5V140)* | `1900` | `528.0` | **288.28** | **1.96×** | **1448.9** | **11.73** *(37.8%)* | **10.75** | 3398.3 | 1376.1 | **40.5%** | 1948.1 |
| **`bound`** | `70.68` *(fixed)* | `1900` | `268.3` | 145.07 | 0.99× | 729.1 | 0.00 | 0.00 | 1525.5 | 810.8 | 53.2% | **1158.0** *(−40.6%)* |

Moreover, `rl/j1_allocation.csv` (generated by `tools/j1_evidence.py:153-176`) curtails `j1_rated` without deducting `auxiliary_kw`, and shows **35.42 L** (ideal `η=1.0`, `100%` mode) to **59.22 L** (`η=0.80`, `85%` mode) of the `152.27 L` requested volume (`23.3%–38.9%`) remains unserved—confirming that the Simscape demo cannot be used for DX300LCA energy or fuel claims.

---

## 4. Fuel Consumption & BSFC Surrogate Assessment (Explicit E2/E4 Bounds)

> **CRITICAL PROVENANCE DISCLAIMER:** No OEM BSFC contour map, governor droop table, or field fuel-flow measurement exists for the Doosan DE08TIS in the repository (**E5**). All fuel rates below are **explicitly bounded thermodynamic/engineering surrogates (E2/E3/E4)** designed to quantify powertrain operating regimes, uncertainty bands, and sensitivity to cycle time—**never** to be reported as validated OEM fuel predictions.

### 4.1 Physically Bounded DE08TIS Willans-Line & BSFC Framework

For a 4-stroke turbocharged heavy-duty Tier-2/3 8.071 L diesel engine (ULSD: $\text{LHV} = 42.7\text{ MJ/kg}$, $\rho_f = 0.835\text{ kg/L}$, energy density $= 35.65\text{ MJ/L}$), fuel chemical power follows the Willans affine law:

$$P_{\text{fuel}}(P_b, N) = \frac{P_b + P_{\text{FMEP}}(N)}{\eta_i}, \qquad P_{\text{FMEP}}(N) = \text{FMEP}(N)\cdot V_d \cdot \frac{N}{120}$$

$$\dot{m}_f = \frac{P_{\text{fuel}}}{\text{LHV}}, \qquad \dot{V}_f = \frac{\dot{m}_f}{\rho_f}, \qquad \text{BSFC}_{\text{eff}}(P_b, N) = \frac{3.6\times 10^6}{\eta_i\,\text{LHV}}\left(1 + \frac{P_{\text{FMEP}}(N)}{P_b}\right)\;[\text{g/kWh}]$$

Using textbook heavy-duty 8 L off-road diesel parameter bounds (**E2**):
- **Low-fuel bound (`willans_low`):** $\eta_i = 0.46$, $\text{FMEP}_{1900} = 1.30\text{ bar}$ ($P_{\text{FMEP}} = 16.6\text{ kW}$)
- **Mid-estimate (`willans_mid`):** $\eta_i = 0.44$, $\text{FMEP}_{1900} = 1.65\text{ bar}$ ($P_{\text{FMEP}} = 21.1\text{ kW}$)
- **High-fuel bound (`willans_high`):** $\eta_i = 0.42$, $\text{FMEP}_{1900} = 2.00\text{ bar}$ ($P_{\text{FMEP}} = 25.6\text{ kW}$)
- Speed scaling: $\text{FMEP}(N) = \text{FMEP}_{1900}\cdot(0.65 + 0.35\,N/1900)$.

#### DE08TIS Operating-Point Calibration Check (E2, E3)

| Operating Regime | Engine Speed [rpm] | Brake Shaft Power $P_b$ [kW] | Load Factor [%] | $P_{\text{FMEP}}$ (lo/mid/hi) [kW] | Fuel Rate (lo / mid / hi) [L/h] | Implied BSFC (lo / mid / hi) [g/kWh] |
|---|---:|---:|---:|---:|---:|---:|
| **Low idle** *(~4 kW aux)* | `850` | `4.00` | `2.7%` | `6.0 / 7.6 / 9.2` | **`2.19 / 2.66 / 3.18`** | `458 / 556 / 664` |
| **High idle, zero brake** *(pure FMEP)* | `1900` | `0.00` | `0.0%` | `16.6 / 21.1 / 25.6` | **`3.65 / 4.84 / 6.14`** | $\infty$ |
| **High idle, machine ready** *(12 kW aux)* | `1900` | `12.00` | `8.2%` | `16.6 / 21.1 / 25.6` | **`6.28 / 7.59 / 9.03`** | `437 / 528 / 628` |
| **25% load** | `1900` | `36.77` | `25.0%` | `16.6 / 21.1 / 25.6` | `11.72 / 13.28 / 14.99` | `266.1 / 301.5 / 340.2` |
| **40% load** *(typical dig/load mean)* | `1900` | `58.84` | `40.0%` | `16.6 / 21.1 / 25.6` | `16.56 / 18.34 / 20.29` | `235.0 / 260.3 / 287.9` |
| **50% load** | `1900` | `73.55` | `50.0%` | `16.6 / 21.1 / 25.6` | `19.79 / 21.72 / 23.83` | `224.7 / 246.5 / 270.5` |
| **75% load** | `1900` | `110.32` | `75.0%` | `16.6 / 21.1 / 25.6` | `27.86 / 30.16 / 32.67` | `210.9 / 228.2 / 247.2` |
| **100% rated power** | `1900` | `147.10` | `100.0%` | `16.6 / 21.1 / 25.6` | **`35.93 / 38.59 / 41.51`** | **`204.0 / 219.1 / 235.6`** |
| **Peak torque sweet spot** | `1300` | `114.81` | `78.0%` | `10.1 / 12.8 / 15.6` | `27.42 / 29.29 / 31.34` | **`199.4 / 213.0 / 227.9`** |

Notice two crucial thermodynamic checks: (1) At full rated load (`147.1 kW`), the Willans model reproduces standard Tier-2/3 8 L rated BSFC (`204–236 g/kWh`, mid `219 g/kWh`). (2) At typical excavator mean load factors (`30%–40%`), **fixed-BSFC estimates (`205–245 g/kWh`) systematically underpredict fuel consumption by `12%–22%`** because they ignore the `16.6–25.6 kW` FMEP parasitic penalty that drives effective cycle BSFC to `250–310 g/kWh`!

### 4.2 Hydraulic-to-Shaft Mapping Tiers & Duty-Cycle Fuel / Productivity Results (E3/E4)

To bound the unmodeled hydraulic-to-engine losses on the simulated cycles, we define three explicit mapping tiers (**E4**):
- **Optimistic (Low-Loss):** $\Delta p_{v+} = 15\text{ bar}$ on positive swept volume, $\Delta p_{v-} = 0\text{ bar}$ on overrunning volume, $\eta_p = 0.88$, $P_{\text{aux}} = 8\text{ kW}$.
- **Nominal (Realistic Open-Center DX300LCA):** $\Delta p_{v+} = 25\text{ bar}$, $\Delta p_{v-} = 15\text{ bar}$ (meter-out/anti-cavitation back-pressure), $\eta_p = 0.83$, $P_{\text{aux}} = 12\text{ kW}$ (`2.2 kW` pilot + `~6.8 kW` fan + `~3 kW` alt/misc).
- **Conservative (High-Loss / Hot-Day):** $\Delta p_{v+} = 35\text{ bar}$, $\Delta p_{v-} = 35\text{ bar}$ (partial proxy for load-interference + bypass), $\eta_p = 0.78$, $P_{\text{aux}} = 18\text{ kW}$.

| Cycle Case (`grad_on`) | Tier | $W_{\text{useful}}$ (dig+lift) [kJ] | $E_{\text{eng}}$ [kJ] | $\bar{P}_{\text{eng}}$ [kW] (LF%) | $P_{\text{eng,pk}}$ [kW] ($t>147$ s) | Const BSFC `225` [L/h] | Willans Fuel (lo/mid/hi) [L/h] | Fuel / Cyc (mid) [mL] | $\eta_{\text{hyd-mech}}$ [%] | $\eta_{\text{overall}}$ (Willans mid) [%] | Prod. 100% / 83% [m³/h] ([t/h]) | SFC (mid) [L/m³] ([L/t]) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Clay 18 s** (`0.815 m³`, `1468 kg`) | Optimistic | 231.3 | 808.3 | 44.9 (`30.5%`) | 141.6 (`0.00`) | 12.10 | `13.5 / 15.1 / 16.9` | 75.7 | 28.6% | 8.57% | `163.1 / 135.9` (`293.6 / 244.6`) | `0.0929` (`0.0516`) |
| **Clay 18 s** *(Nominal)* | **Nominal** | **231.3** | **1037.0** | **57.6 (`39.2%`)** | **164.1 (`0.54`)** | 15.52 | **`16.3 / 18.1 / 20.0`** | **90.3** | **22.3%** | **7.18%** | `163.1 / 135.9` (`293.6 / 244.6`) | **`0.1107`** (`0.0615`) |
| **Clay 18 s** | Conserv. | 231.3 | 1335.1 | 74.2 (`50.4%`) | **191.1 (`1.18`)** | 19.99 | `19.9 / 21.9 / 24.0` | 109.3 | 17.3% | 5.93% | `163.1 / 135.9` (`293.6 / 244.6`) | `0.1340` (`0.0745`) |
| **Sand 18 s** (`1.084 m³`, `1735 kg`) | **Nominal** | 157.7 | 946.6 | 52.6 (`35.7%`) | 120.4 (`0.00`) | 14.17 | **`15.2 / 16.9 / 18.8`** *(band `12.5–22.7`)* | 84.5 | 16.7% | **5.23%** | `216.8 / 180.7` (`346.9 / 289.1`) | **`0.0780`** (`0.0487`) |
| **Gravel 18 s** (`0.910 m³`, `1729 kg`) | **Nominal** | 216.7 | 1020.5 | 56.7 (`38.5%`) | 124.0 (`0.00`) | 15.28 | **`16.1 / 17.8 / 19.8`** *(band `13.3–23.7`)* | 89.2 | 21.2% | **6.81%** | `182.0 / 151.6` (`345.7 / 288.1`) | **`0.0981`** (`0.0516`) |
| **Lab 24 `none` 18 s** (`1.27 m³`, `2286 kg`) | **Nominal** | 157.3 | 984.3 | 54.7 (`37.2%`) | **149.3 (`0.13`)** | 14.73 | **`15.7 / 17.4 / 19.3`** *(band `12.8–23.4`)* | **86.9** | 16.0% | **5.08%** | `254.0 / 211.7` (`457.2 / 381.0`) | **`0.0685`** (`0.0380`) |
| **Lab 21 `none` 23.85 s** (`1.27 m³`, `2286 kg`) | **Nominal** | 158.1 | 1077.5 | 45.2 (`30.7%`) | **167.7 (`2.42`)** | 12.17 | **`13.6 / 15.2 / 17.0`** *(band `11.2–20.5`)* | **100.7** | 14.7% | **4.40%** | `191.7 / 159.7` (`345.1 / 287.5`) | **`0.0793`** (`0.0441`) |

**Three Major Powertrain Engineering Insights:**
1. **Sanity check against field 30-tonne class excavators (E2):** Our bounded nominal-to-conservative Willans range (`15–24 L/h` for 18 s truck loading) aligns squarely with published 30-tonne class hydraulic excavator duty-cycle fuel burn (`18–26 L/h` medium-to-heavy loading, `12–18 L/h` light duty, `3–6 L/h` idle). Real-world field cycles with full load-interference throttling, relief blows, and track repositioning will sit in the upper half (`18–25 L/h`).
2. **Transient fuel penalty omitted:** Real diesel transient fuel enrichment (turbo lag + governor overshoot during the `0.8–2.5 s` digging impact) adds an estimated **+3% to +8%** above steady-state Willans predictions (**E2**), widening total fuel uncertainty to roughly **`±25%–35%`** until OEM maps and field telemetry are acquired.
3. **18.00 s vs 23.85 s cycle trade-off (`Lab 24` vs `Lab 21`):** Slowing the cycle by `+32.5%` reduces hourly fuel burn by `−12.5%` (`15.2 vs 17.4 L/h`) **only because hourly production drops `−24.5%`** (`191.7 vs 254.0 m³/h`). Per bucket moved, the slower 23.85 s cycle consumes **`+15.9%` MORE fuel** (`100.7 vs 86.9 mL/cycle`, SFC `0.0793 vs 0.0685 L/m³`) due to longer FMEP + auxiliary parasitic exposure AND the `8.90 kJ` boom throttle loss! Optimizing purely for mechanical actuator work (`E_drive_gross`) misses this entire powertrain effect.

---

## 5. Energy Loss Breakdown & Efficiency Uncertainty Analysis

### 5.1 Full Fuel-to-Soil Loss Cascade (18 s Clay Cycle, Nominal Tier)

| Energy Channel (18.00 s Clay Cycle, `1467.8 kg`, `0.815 m³`) | Energy [kJ] | % of Fuel Chemical Input | Modeled in `flex8dof.py`? | Source / Uncertainty |
|---|---:|---:|:---:|---|
| **0. Diesel fuel chemical input** (`90.3 mL @ 35.65 MJ/L`) | **`3,219.0`** | **`100.0%`** | No | E2/E3 Willans mid (`2,700–3,897 kJ`, `±20%`) |
| 1. Diesel thermodynamic + exhaust + coolant heat loss `(1 - η_i)` | `−1,802.6` | `56.0%` | No | E2 (`η_i ∈ [0.42, 0.46]`) |
| 2. Engine mechanical friction & pumping (`P_FMEP = 21.1 kW`) | `−379.4` | `11.8%` | No | E2 (`FMEP ∈ [1.3, 2.0] bar`) |
| **= Engine brake shaft output ($E_{\text{eng}}$)** | **`1,037.0`** | **`32.2%`** | No | `808–1,335 kJ` (`LF = 30.5–50.4%`) |
| 3. Continuous auxiliaries (`12 kW`: `2.19 kW` pilot + fan + alt.) | `−216.0` | `6.7%` | No *(opt-in scalar `0`)* | E1 (pilot) + E2 (`8–18 kW`) |
| 4. Tandem hydraulic pump losses (`η_p = 0.83`) | `−139.6` | `4.3%` | No | E2 (`η_p ∈ [0.78, 0.88]`) |
| 5. Valve margin & meter-out throttling (`25 / 15 bar`) | `−195.4` | `6.1%` | No | E2 (`99–303 kJ`; **excludes load interference!**) |
| *(5b. Omitted tandem-pump load-interference + relief bypass)* | *(+50 to +250 kJ extra!)* | *(+1.5–7.5%)* | No | E3 illustrative calc: `+13% to +72%` on shared pump |
| **= Gross positive actuator work ($E_{\text{drive,gross}}$)** | **`486.05`** | **`15.1%`** | **Yes** | E3 (`flex8dof.py` + `flex8dof_cycle.py`) |
| 6. Non-recovered overrunning/braking work (`E_drive_neg`: `208.4` boom + `38.9` swing) | `−252.12` | `7.8%` | Tracked *(0% regen)* | E3 (100% throttled to oil heat in open-center DX300LCA) |
| 7. Boom cylinder Coulomb + viscous friction (`2.85 + 0.52 kJ`) | `−3.37` | `0.10%` | Boom only | E5 (`Fc, cv` estimated; arm/bkt/swing = `0`) |
| 8. Actuator & oil-column damping (`B = 5.70`, `D = 0.18 kJ`) | `−5.88` | `0.18%` | Yes | E5 (`B, D` placeholder) |
| 9. Non-periodic end-state deficit (`ΔE_stored = −5.40`) + pickup KE (`+1.20`) | `+6.60` | *(−0.21%)* | Artifact | E3 (boom end lag `−1.46°` + unmodeled accretion drag) |
| **= Net useful physical output ($W_{\text{useful}} = |E_{\text{soil}}| + W_{\text{lift}}$)** | **`231.26`** | **`7.18%`** | **Yes** | `137.53 kJ` dig (`4.27%`) + `93.73 kJ` lift (`2.91%`) |

### 5.2 Tandem-Pump Load-Interference Throttling & Legacy Proxy Comparison (E3)

1. **Load-interference throttling omitted by `j1_hydraulics.py`:** Because `j1_hydraulics.py:61` sets independent branch pressure `bar = 0.6 * power / flow`, it assumes lossless independent load-sensing. On a tandem two-pump DX300LCA (`K5V140DT`), two simultaneous actuators on one pump both force pump discharge to $\max(p_i) + \Delta p_m$. Independent calculation at representative clay operating states shows:
   - **Dig (`Arm 139 bar / 180 L/min` + `Bucket 102 bar / 140 L/min`):** ideal `65.5 kW` → `+25 bar` margin `78.8 kW` → shared-pump `87.5 kW` (**`+8.6 kW` / `+13.2%` pure interference loss**).
   - **Lift+Swing w/ Boom-2 merge (`Swing 238 bar / 120 L/min` + `Boom2 150 bar / 90 L/min`):** ideal `70.1 kW` → shared-pump `92.1 kW` (**`+13.2 kW` / `+18.8%` interference loss**).
   - **Dump (`Boom hold 191 bar / 30 L/min` + `Arm 140 bar / 150 L/min` + `Bucket 43 bar / 100 L/min`):** ideal `51.7 kW` → shared-pump `100.8 kW` (**`+37.4 kW` / `+72.3%` interference loss**).
2. **Legacy boom-only pump proxy (`dx300sim/flex8dof_pump.py` + `rl/09b_hyd_params.py`):**
   - On `clay_grad_on`, `PU.pump_terms` gives `W_pos = 233.92 kJ`, `V_boom = 35.7 L`, `E_pump = (233.92 + 2.0×35.7)/0.85 = 359.15 kJ`.
   - It omits `251.05 kJ` (`51.7%`) of swing/arm/bucket actuator work, uses link speed `qd[1]` and transmitted torque `s[1]` instead of pre-loss actuator power `tau_act[1]*thd[1]`, omits auxiliaries/relief/load-interference, and underestimates nominal 4-axis engine shaft demand (`1,037.0 kJ`) by **`−65.4%`**. As `rl/09b2_energy_check.md` already established, on single-axis boom-down it underpredicts Simscape hydraulic output by **`−54.9%` to `−90.9%`**.

---

## 6. Findings Register

### W03-01 — Complete Absence of Diesel Engine, Governor, Torque Curve, BSFC & Fuel Model (Python & Simscape)
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py`, `dx300sim/j1_hydraulics.py:41-81`, `matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m:160-161`, `matlab/excavator3d/dx300_excavator/Scripts_Data/j1_displacement.m:19-27`
- **Description:** No diesel engine dynamics, speed state, torque-speed envelope (`DE08TIS`: `739.3 N·m @ 1900 rpm`, `843.4 N·m @ 1300 rpm`), governor, EPPR load control, BSFC map, or fuel integrator exists anywhere in the repo. In Simscape, `nominalEngineSpeed = 2000` is unused; SID `:164` is an infinite-torque constant-speed block (`1500` or `1900 rpm`), allowing `fluids_backup` to pull `544.07 kW` (`3,463.7 N·m` = `3.70×` rated power) and `j1_rated` to pull `288.28 kW` (`1,448.9 N·m` = `1.96×` rated power, exceeding `147.10 kW` for `11.73 s` and peak torque for `10.75 s`) with `100%`-efficient zero-leakage pumps (`rl/j1_pump.csv`). Static displacement throttling (`j1_bound`, `70.68 cc/rev`) avoids overload only by collapsing bucket travel by `−40.6%`.
- **Evidence:** **E1** (`j1_parameters.csv:2-4,18-25`), **E3** (`ws03_energy_audit.py` Section 4), **E4**.
- **Repro:** Inspect `Excavator_Init_Params.m:160-161`, `j1_displacement.m:22-27`, `rl/j1_pump.csv`, and run `.venv/bin/python .../ws03_energy_audit.py`.
- **Consequences:** Neither Python nor Simscape can predict engine lugging, stall risk, real pump destroking under power limits, fuel consumption, or controller fuel savings.
- **Recommended Fix:** Implement an explicit 1-DOF engine-pump shaft subsystem (`J_e ω̇_e = T_gov(ω_e, ω_set) - T_pump(p_1, p_2, D_1, D_2) - T_aux`) coupled to a hyperbolic constant-power pump torque regulator (`D_i ≤ D_max`, `p_1 D_1 + p_2 D_2 ≤ 2π η_hm (T_avail - T_aux)`) and a clearly tagged Willans-line surrogate fuel module (replacing with OEM BSFC once acquired).
- **Acceptance Criteria:** Simulated shaft power never exceeds `T_max(ω_e)·ω_e`; engine droop stays within governor band (`~5%–8%`) under digging transients; cycle completes without `−40%` travel collapse; fuel module passes Willans identity and idle-rate unit tests.
- **Dependencies:** W03-02, W03-03, W02 (Hydraulics) | **Responsible Agent:** Powertrain & Hydraulics Engineer.

### W03-02 — Engine-Variant Mixing Risk & Unreconciled Hydraulic Corner-Power / Paper Reference
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `docs/j1_parameters.csv:2-4,27-36`, `dx300sim/j1_hydraulics.py:8`, `paper/sec5_method.tex:24`
- **Description:** Repository assets span four distinct DX300 powertrains (`DE08TIS 8.071 L 147.1 kW / 843.4 N·m` LCA; `DL08 7.64 L 147.0 kW / 911 N·m` LC; `DL08P/V 7.64 L 202 kW / 1275 N·m` LC-5/-7). Hydraulic corner power (`266.45 kW`) is `1.81×` DE08TIS rating, while `paper/sec5_method.tex:24` still quotes `271.7 kW` (from obsolete `330 bar` instead of `330 kgf/cm²`).
- **Evidence:** **E1** (`j1_parameters.csv`), **E3**, **E4**.
- **Repro:** Compare `dx300sim/j1_hydraulics.py:8` (`266.45 kW`) against `paper/sec5_method.tex:24` (`271.7 kW`) and engine table in Section 2.1.
- **Consequences:** Mixing LC-5/-7 mass/cycle/bucket assumptions with LCA `147.1 kW` power limits biases load factor, overload duration, and fuel estimates by up to `37%`.
- **Recommended Fix:** Lock a single target machine configuration via serial/plate verification (DE08TIS for DX300LCA 5001+), update `paper/sec5_method.tex:24` to `266.5 kW` (noting it is a dimensional normalization constant, not engine power), and parameterize engine specs in a dedicated `configs/engine_de08tis.yaml`.
- **Acceptance Criteria:** Single authoritative engine config referenced across Python and MATLAB; zero cross-generation engine/pump mixing; manuscript numbers match code constants.
- **Dependencies:** W01-01 | **Responsible Agent:** Researcher / Systems Engineer.

### W03-03 — Universal Pooled Flow Shortfall (`535–652 L/min` > `494 L/min`) & Broken Continuity in `j1_hydraulics.supply_state()`
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/j1_hydraulics.py:41-81`, `configs/24_flex8dof_cycle_fast.yaml:18-20`, `configs/21_flex8dof_cycle.yaml:18-20`, `tools/j1_screen.py:17-59`
- **Description:** Every simulated cycle exceeds the `494 L/min` (`2 × 247 L/min`) DX300LCA pump limit during `dig` (`clay 611.4`, `sand 552.4`, `gravel 652.3`, `none 535.1 L/min`; plus `Lab 21 lift 511.3 L/min` with `2.930 s > 494`). Enabling `j1_hydraulics.supply_state()` in strict mode crashes at `t = 0.975 s`. In soft mode (`reject_shortfall=False`), scaling only positive torque without enforcing kinematic flow continuity allows cylinders to sweep **`620.0 L/min`** (worse than unconstrained `611.4 L/min`!), AND pooling zero-pressure overrunning make-up flow into the `494 L/min` cap artificially cuts active-axis torque by `−41.8%` on simultaneous lift + overrun. Under nominal hydraulic+aux losses, unconstrained clay shaft power also peaks at **`164.1 kW`** (`0.540 s > 147.1 kW`).
- **Evidence:** **E1**, **E3** (`tools.j1_screen`, `ws03_energy_audit.py`, overrun test), **E4**.
- **Repro:** Run `.venv/bin/python -m tools.j1_screen` and `.venv/bin/python .../ws03_energy_audit.py`.
- **Consequences:** All 18 s and 23.85 s cycle times, productivity rates, and L25–L27 controller benchmarks are hydraulically infeasible on a DX300LCA; `supply_state(..., reject_shortfall=False)` is physically inconsistent and cannot be used to fix them.
- **Recommended Fix:** Replace torque-only derating with either (a) a pressure-flow hydraulic state model (`p_1, p_2` with spool orifices, anti-cavitation make-up check valves from tank, and P-Q pump regulator) so velocity is kinematically bounded by actual delivered flow, or (b) flow-feasible multi-axis reference scaling (`Σ Q_i ≤ 494 L/min`, `P_shaft ≤ 147.1 kW`) for the reduced 8-DOF plant.
- **Acceptance Criteria:** Pooled positive pump inlet flow never exceeds `494 L/min` (or `Q_P-Q(p)`) and shaft power never exceeds `P_rated - P_aux` across every phase of `clay`, `sand`, `gravel`, and `none` without crashing or violating flow continuity.
- **Dependencies:** W03-01, W02 | **Responsible Agent:** Hydraulics & Simulation Engineer.

### W03-04 — Unmodeled Hydraulic-to-Shaft Losses (`+113%` Above Actuator Work) & Legacy Boom-Proxy Inadequacy
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:49-54,212-234`, `dx300sim/flex8dof_pump.py:15-40`, `dx300sim/j1_hydraulics.py:11-81`, `tools/j1_evidence.py:153-176`, `rl/09b_hyd_params.py:9-13`
- **Description:** The 8-DOF plant models only mechanical actuator drive (`486.05 kJ` clay) + boom friction (`3.37 kJ`), omitting arm/bucket/swing friction, valve margins (`164–303 kJ`), shared-pump load-interference throttling (`+13%` to `+72%` on simultaneous moves), pump inefficiency (`80–222 kJ`), relief bypass, and continuous auxiliaries (`144–324 kJ` at `8–18 kW`, including `2.19 kW` pilot pump). Nominal engine shaft energy (`1,037.0 kJ`) is `2.13×` `E_drive_gross`. Meanwhile, `tools/j1_evidence.py:162` omits `auxiliary_kw` from `rl/j1_allocation.csv`, and legacy `flex8dof_pump.py` (`359.15 kJ`) uses link speed/torque on the boom alone, missing `−65.4%` of nominal 4-axis engine demand.
- **Evidence:** **E1**, **E2**, **E3** (`ws03_energy_audit.py` Section 5 & tandem-pump calc), **E4**.
- **Repro:** Run `ws03_energy_audit.py` and the tandem-pump load-interference script.
- **Consequences:** Controller energy rankings based on `E_drive_gross` or `flex8dof_pump.py` cannot be extrapolated to hydraulic or diesel fuel savings; simultaneous-motion controllers may reduce mechanical work while *increasing* tandem-pump load-interference throttling.
- **Recommended Fix:** Add a two-pump bank-assignment hydraulic loss estimator (`P_pump,k = max_{i ∈ bank k}(p_i) + Δp_spool(Q_i)`) with calibrated pump efficiency map `η_p(p, D, N)` and explicit auxiliary power `P_aux(N)` (starting with `2.19 kW` pilot + fan/alternator); retire `flex8dof_pump.py` from full-cycle comparisons; include `auxiliary_kw` in `tools/j1_evidence.py:pumps()`.
- **Acceptance Criteria:** End-to-end shaft energy accounting tracks actuator work, meter-in/meter-out throttling, load interference, relief bypass, pump losses, and auxiliaries separately and closes against Simscape / field shaft torque within defined uncertainty bounds.
- **Dependencies:** W03-01, W03-03 | **Responsible Agent:** Hydraulics & Powertrain Engineer.

### W03-05 — Accounting Bugs in `tools/j1_energy.py` (`supply` Bypass, `log[k]`, Init Payload) & Stale Committed Energy CSVs
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `tools/j1_energy.py:101,127-130,150,232`, `rl/j1_l25.csv`, `rl/j1_l26.csv`, `configs/27_j1_protocol.yaml:5-9`
- **Description:** (1) `tools/j1_energy.py:127-129` hardcodes `np.clip(tau, lo, hi)` and `F.boom_losses()` instead of calling `F.drive_power()`, overreporting power by **`+615.0%`** (`546.94 vs 76.50 kW`) when `p["supply"]` is active, and ignoring `p["sat"]`/`p["boom_losses"]`. (2) Line `101` indexes `contact.log[k]` by global hold index `k`, breaking silently if `dig` is not segment 0. (3) Line `150` uses caller's `p` (`payload=0`) for initial storage instead of `h["payload"][0]`. (4) Committed `rl/j1_l25.csv`, `rl/j1_l26.csv`, and `configs/27_j1_protocol.yaml` still reflect pre-Codex code (`clay`: `1380.5 kg / 507.52 kJ post-loss / 2.25° boom error`) versus live SHA `70163d6` (`1467.8 kg / 486.00 kJ pre-loss / 8.68° boom error`), and `rl/j1_l25_v2.csv` was never generated.
- **Evidence:** **E3** (`tools.j1_verify` output, supply-bypass repro script), **E4**.
- **Repro:** Run `.venv/bin/python -m tools.j1_verify` and compare with `rl/j1_l25.csv:7` and `configs/27_j1_protocol.yaml:5-9`; run supply-bypass snippet.
- **Consequences:** `tools/j1_energy.py` silently invalidates any supply-limited audit; committed J1 tables and L27 protocol scales contradict the live codebase (`rms_rad = 0.0791` vs frozen scale `0.0135` → reward `−12,723`).
- **Recommended Fix:** Delegate `tools/j1_energy.py:124-132` directly to `F.drive_power(t[n], X[n], ...)`, track a dedicated `soil_idx` iterator for `contact.log`, use `C.with_payload(p, h["payload"][0])` at `t=0`, add regression tests covering `supply` and non-initial `dig`, and regenerate `rl/j1_l25_v2.csv` / `rl/j1_l26.csv` after baseline freeze.
- **Acceptance Criteria:** `tools/j1_energy.py` closes mechanical residual `< 0.05%` with `supply` active, with `boom_losses=False`, and with `dig` as segment 1; committed CSVs match live script outputs byte-for-byte on re-run.
- **Dependencies:** W03-03, W03-06 | **Responsible Agent:** Software & Verification Engineer.

### W03-06 — Non-Conservative Defaults (`elastic_gradient=False`), `relief_cap=True` Energy Destruction (`8.29 kJ`), Mass-Pickup KE Injection & Non-Periodic End Deficit
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:18-94,236-268`, `dx300sim/flex8dof_cycle.py:160-170`, `dx300sim/bucket_soil.py:151-169`, `matlab/flex8dof/dyn_flex.m:16-25`
- **Description:** (1) `elastic_gradient` defaults to `False` in `F.params()`, `C.setup()`, `rl/21,24,25,26`, `FlexBoomEnv`, and MATLAB `dyn_flex.m`, injecting `+0.084` to `+0.161 kJ` parametric energy drift per cycle (`16.6×` larger clay residual). (2) Enabling `relief_cap=True` with default `elastic_gradient=False` produces **`8.285 kJ` peak phantom energy drift** in `0.25 s` with zero relief-dissipation channel. (3) Stepwise payload addition in `run_cycle` without reactive accretion drag $F_{\text{acc}} = -\dot m v_{\text{tip}}$ injects **`+1.20` to `+1.35 kJ`** of free kinetic energy during `dig`, while `dump` holds `100%` payload until an unphysical step removal at `t = 12.46 s`. (4) Every 18 s cycle ends with `−1.46°` boom sag, borrowing **`−5.40 kJ`** from link gravitational PE (non-periodic cycle).
- **Evidence:** **E3** (`ws03_energy_audit.py` Sections 1 & 3), **E4**.
- **Repro:** Run `ws03_energy_audit.py` comparing `grad_on` vs `grad_off`, `none_zero_payload`, and `audit_relief_cap()`.
- **Consequences:** Default plant runs are non-conservative; `relief_cap=True` silently destroys kilojoules without logging thermal relief loss; open-cycle PE borrowing (`5.40 kJ`, `~1.1%` of `E_drive_gross`) biases controller energy comparisons when terminal boom errors differ (`PD −5.40 kJ`, `LQR −3.82 kJ`, `ADRC −7.88 kJ` in `rl/j1_l26.csv`!).
- **Recommended Fix:** Make conservative elastic dynamics the default for all new J1/L27 studies (keeping legacy toggle explicit for frozen L15–20 reproduction); forbid `relief_cap=True` in energy audits until replaced by a dissipative relief-flow model; add $-\dot m v_{\text{tip}}$ accretion force and progressive bucket-angle discharge during `dump`; normalize controller energy comparisons by correcting for terminal stored-energy difference $\Delta E_{\text{stored}}$ (or enforcing periodic start/end settling).
- **Acceptance Criteria:** Default new-plant runs close $< 0.01\%$ residual; `E_mass_pickup_KE` accounted via accretion work; periodic-corrected energy metric reported alongside raw `E_drive_gross` for all controller benchmarks.
- **Dependencies:** W01-04, W01-06 | **Responsible Agent:** Multibody & Energy Systems Engineer.

### W03-07 — Inconsistent Power Metric Across Envs (`|s·qd|` vs Pre-Loss `max(tau·thd, 0)`), Deprecated `E_regen_kJ` Label & Lab 21 Throttle Artifact
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof_env.py:80`, `dx300sim/flex8dof_ctrl.py:241`, `dx300sim/flex8dof_cycle.py:264`, `rl/21_flex8dof_cycle.py:124`, `rl/25_cycle_soil.py:50`, `rl/26_cycle_controllers.py:67`
- **Description:** While `j1_cycle_env.py` and `flex8dof_cycle.py` now integrate pre-loss gross positive power $\max(\tau_{\text{act}}\dot\theta, 0)$, `FlexBoomEnv` / `FlexBoomResidualEnv` and `C.run_move` still integrate `|s[1] * qd[1]|` (double-charging braking work and omitting actuator friction). On `Lab 21` (`23.85 s`), the stiff boom throttle (`c_flow = 1e8`) burns `8.900 kJ` during `lift`, creating a `−10.95 kJ` pre-loss vs post-loss gap. Legacy CSVs and scripts still export `E_regen_kJ` for non-recovered braking energy (`252–286 kJ`).
- **Evidence:** **E3** (`ws03_energy_audit.py`), **E4**.
- **Repro:** Inspect cited lines and compare `lab21_23p86s_grad_on` pre-loss (`458.20 kJ`) vs post-loss (`447.26 kJ`) in `ws03_results.json`.
- **Consequences:** Cross-lab energy numbers (`L15–20`, `B1`, `L21–27`) mix incompatible energy definitions; `E_regen_kJ` misleads readers into assuming hydraulic energy recovery exists.
- **Recommended Fix:** Document the exact boundary definition per lab cohort in a unified energy dictionary; migrate new `rl/25+` outputs from `E_regen_kJ` to `E_negative_kJ` (retaining frozen L01–L14 untouched); report pre-loss gross drive and separate dissipation channels uniformly.
- **Acceptance Criteria:** Zero use of `E_regen_kJ` in non-legacy outputs; every energy column explicitly specifies boundary (actuator pre-loss vs transmitted link vs hydraulic port vs engine shaft).
- **Dependencies:** W03-05 | **Responsible Agent:** Software & Documentation Engineer.

### W03-08 — Missing OEM BSFC Map, Auxiliary Duty Profile & Transient Fuel Characterization
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `docs/j1_missing.csv:9`, `docs/j1_evidence.md:49`
- **Description:** Without OEM DE08TIS BSFC contours, cooling-fan/pilot/alternator power curves, and transient turbocharger fuel-enrichment data, fuel consumption estimates carry an irreducible `±25%–35%` uncertainty band (`13.5–24.0 L/h` on 18 s clay, Section 4.2).
- **Evidence:** **E2**, **E3**, **E5**.
- **Repro:** Sensitivity sweep across tiers and Willans bounds in `ws03_energy_audit.py`.
- **Consequences:** Any thesis claim quantifying fuel savings (e.g., `2%–5%` from RL/ADRC control) is currently **below the `±25%–35%` powertrain-modeling uncertainty floor** and cannot be statistically substantiated without hardware fuel/hydraulic calibration.
- **Recommended Fix:** Preserve the bounded Willans-line framework (Section 4) strictly as an E2/E4 scoping tool with explicit uncertainty bands; do not claim absolute L/h or % fuel savings from RL/controller benchmarks until experimental validation (Section 7) narrows hydraulic and BSFC uncertainty below the controller effect size.
- **Acceptance Criteria:** Any manuscript discussion of fuel consumption states E2/E4 surrogate status and full uncertainty interval; fuel-saving claims gated on field/dynamometer calibration.
- **Dependencies:** W03-01, W03-04 | **Responsible Agent:** Researcher / Experimental Engineer.

---

## 7. Recommendations for Experimental Validation

To promote the DX300LCA digital twin from a mechanical-work research surrogate to a physically validated powertrain and energy digital twin, execute the following staged field instrumentation campaign on the target DX300LCA (serial 5001+, verified nameplate & attachment ID):

1. **Synchronized Hydraulic & Engine CAN/DAQ Acquisition (`≥ 200 Hz`, anti-aliased, common hardware clock):**
   - **Engine:** Crankshaft speed `N_e` [rpm], fuel rack / injector flowmeter (Coriolis or differential positive-displacement fuel meter, `±0.5%` accuracy), intake boost pressure & exhaust/coolant temperature (to separate cold vs hot viscous/fan states), and ECU/governor throttle dial position (`Power` vs `Standard` mode).
   - **Main Pumps (`K5V140DT` Front & Rear):** Discharge pressures `p_P1, p_P2` (`0–400 bar`), suction pressure, outlet flows `Q_P1, Q_P2` (turbine/gear flowmeters or calibrated swashplate angle sensors + case-drain leakage flow `Q_drain`), EPPR control current [mA] and pilot/EPPR secondary pressures [bar], and hydraulic oil temperature `T_oil` (`°C`, needed for viscosity and bulk modulus).
   - **Actuators & Kinematics:** Bilateral cylinder pressures (head & rod sides on boom, arm, bucket; A/B ports on swing motor), joint angle encoders / IMUs (`q_1..q_4`), and weigh-bridge / onboard payload scale for bucket mass tare and soil mass per cycle.
2. **Calibration Protocol (Isolating Subsystems Before Full Cycles):**
   - **Test 1 — Idle & Parasitic Baseline (`30 s` steady holds at `850, 1200, 1500, 1750, 1900, 2000 rpm`, joysticks neutral):** Directly identifies high/low-idle fuel burn (`L/h`), standby open-center bypass pressure drop, pilot pump power, and cooling fan load (fan clutch engaged vs disengaged).
   - **Test 2 — Static Relief & P-Q Regulation Sweep (`100, 135, 180, 240, 320 kgf/cm²` per `SP001751 p.24`):** Populates the blank service flow table, verifies exact pump P-Q destroking knee, engine speed droop under full load, and full-load fuel rate (`~36–41 L/h`), calibrating both `η_p(p, Q)` and the Willans slope `1/(η_i·LHV)` + `P_FMEP(N)` to `< 3%` error.
   - **Test 3 — Single-Axis Friction & Meter-Out Characterization:** Constant-speed boom/arm/bucket/swing sweeps (empty vs known test weight) to identify real seal friction (`Fc, cv`), valve pressure margins `Δp_spool(Q)`, and boom-down regeneration/meter-out losses.
   - **Test 4 — Multi-Axis Truck-Loading Validation Cycles (`≥ 10` consecutive cycles in homogeneous soil):** Independently validates full-cycle shaft energy, load-interference throttling, real cycle time under `494 L/min` + `147.1 kW` limits, volumetric productivity (`m³/h`), and cumulative fuel consumption (`mL/cycle`, `L/m³`) against model predictions on held-out trials.
3. **Validation Gate Criteria Before Publishing Fuel / Energy-Saving Claims:**
   - Cycle-integrated hydraulic pump energy $\int (p_1 Q_1 + p_2 Q_2)\,dt$ agrees within **`≤ 5%`** of measured trials;
   - Cumulative multi-cycle fuel burn (`L`) agrees within **`≤ 5%`** (and relative controller/duty-cycle deltas exceed `2×` combined measurement + model uncertainty).
