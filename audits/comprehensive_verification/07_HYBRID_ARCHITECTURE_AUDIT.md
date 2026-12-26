# Workstream 07 — Hybrid Excavator Architecture and Energy Management Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Audited Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Audit Role:** Workstream 07 — Hybrid Heavy-Equipment Powertrain & Energy Management Engineer  
**Report Path:** `/home/ahmed/ahmed/dx300-sim/audits/comprehensive_verification/07_HYBRID_ARCHITECTURE_AUDIT.md`  
**Reproducible Analysis Scripts (Scratch, Non-Repo):**  
- `/home/ahmed/.gemini/antigravity/brain/974785cc-5279-46c9-a42e-8b8cce67119a/scratch/ws07_regen_analysis.py`  
- `/home/ahmed/.gemini/antigravity/brain/974785cc-5279-46c9-a42e-8b8cce67119a/scratch/ws07_fuel_bounds.py`

---

## Evidence Classification & Severity Legend

| Code | Definition |
|---|---|
| **E1** | Primary OEM documentation traced in repository parameter/source registers (`SP002026`, `SP000031`, `SP000068`, `SP001751`, `SP002030`, `DX300LCA` brochure, Kawasaki `K5V140` catalogue in `docs/j1_parameters.csv` & `docs/j1_sources.csv`). |
| **E2** | Secondary academic/engineering literature and commercial heavy-equipment benchmarks (Komatsu HB215/HB365, Caterpillar 336E H, Volvo EC300E Hybrid, Liebherr ERC, Li et al. 2020, Casoli et al. 2016, SAE J1711). |
| **E3** | Independent numerical computation executed directly on commit `70163d6` via `.venv/bin/python` using the repository's 8-DOF dynamics and soil models (`ws07_regen_analysis.py`, `ws07_fuel_bounds.py`). |
| **E4** | Direct static inspection of tracked repository source, configuration, CSV/NPZ outputs, MATLAB scripts, and manuscript `.tex` files at SHA `70163d6`. |
| **E5** | Unverified estimate, placeholder (`PH` / `[CHECK]`), missing hardware measurement, or external document inaccessible from the audit sandbox. |

**Severity:** `P0` = Critical (physical invalidity or misleading scientific claim), `P1` = High (major missing subsystem, unverified capacity violation, or quantitative error), `P2` = Medium (deprecated naming persistence, incomplete scoping, or modeling simplification), `P3` = Low, `P4` = Informational / Research Roadmap.

> **Inaccessible External Evidence (Explicit Notice — E5):** The external Thesis Hub document **`R07 — Hybrid Diesel-Electric Architecture and Energy Management`** (Google Docs ID `1ZQJyyXYqTFlWlxvQM4D7OHx6NUIsNSDFV8UUYMNv_bg`, listed in `MASTER_CONTINUATION.md:133` as *"Thesis backlog only"*) and all other Google Drive documents (`R01–R09`) and `/home/ahmed/ahmed/SETUPO/` are **inaccessible from the audit sandbox** and could not be independently audited. All hybrid architecture evaluations, component sizing calculations, and fuel-savings bounds in this report are independently derived from the audited `dx300-sim` codebase at SHA `70163d6` (**E3/E4**) and OEM specifications recorded in `docs/j1_parameters.csv` (**E1**), with all unverified powertrain parameters explicitly tagged **E3/E5**.

---

## 1. Executive Summary & Audit of Current Repository Regeneration Claims

### 1.1 Current Repository State Regarding Hybridization & Regeneration (E4)
Static inspection of commit `70163d6b0795e60c3447e6c9f85862e2fd86018e` confirms that **the repository models strictly a conventional, idealized mechanical-actuator surrogate of the DX300 front attachment — NOT a hybrid excavator and NOT a fuel-consuming powertrain**:

1. **Zero Hybrid / Powertrain Subsystems Exist:** There is no diesel engine torque/BSFC map (DE08TIS), no motor-generator unit (MGU/ISG), no electric swing drive, no DC bus or power electronics, no battery or ultracapacitor state-of-charge (SOC) / state-of-health (SOH) dynamics, no hydraulic regeneration or accumulator circuit, and no Energy Management Strategy (EMS) anywhere in `dx300sim/`, `rl/`, `configs/`, or `matlab/`.
2. **`E_negative_kJ` (formerly `E_regen_kJ`) Is Strictly an Uncaptured Mechanical Upper Bound:**
   - In `dx300sim/flex8dof_cycle.py:227,250-251,264`, `phase_summary()` integrates gross actuator power $P_i(t) = \tau_{\text{act},i}(t)\,\dot{\theta}_i(t)$ (from `flex8dof.drive_power()`, `flex8dof.py:227-233`) split by sign:
     $$E_{\text{drive},i} = \int \max\bigl(\tau_{\text{act},i}\dot{\theta}_i,\,0\bigr)\,dt, \qquad E_{\text{negative},i} = \int \max\bigl(-\tau_{\text{act},i}\dot{\theta}_i,\,0\bigr)\,dt.$$
   - `E_negative_kJ` measures total **opposing (braking/lowering) mechanical work** absorbed at the four actuator shafts before any hydraulic valve throttling, pump/motor inefficiency, generator/inverter loss, or energy storage round-trip loss. On a conventional DX300LCA, virtually 100% of this energy is **dissipated as heat** across the main control valve (MCV) meter-out orifices and swing counterbalance/relief valves.
   - `dx300sim/j1_hydraulics.py:1,41-81` correctly enforces *"no assumed storage or regenerative credit"* (`power = np.maximum(torque * speed, 0)` on line 60), and `tools/j1_energy_movie.py:83,91` and `docs/j1_followup.md:279-282` explicitly caution that instantaneous multi-axis overlap (`63.786 kJ` on saved clay) *"assumes lossless immediate reuse"* and *"No battery or fuel benefit follows from it."*
   - `README.md:72,141` and `docs/engineering_review.md:15,135` correctly disclaim fuel savings and note that *"Actual energy recovery would depend on a separate circuit and its losses."*
   - `paper/sec2_intro.tex:5-7` and `paper/sec3_related.tex:13-17` mention hydraulic hybrids (`casoli_hydraulic_2016`) and boom flywheel/flow recovery (`li_novel_2020`) solely as related literature background while scoping the paper strictly to single-boom controller work on an unmodified circuit.
3. **Residual Misleading Terminology & Active Supply Omissions Persist (Findings W07-01, W07-02):**
   - Although `flex8dof_cycle.py:227,264` renamed the primary key to `E_negative_kJ` and marked `E_regen_kJ` as a deprecated alias, **every active lab runner and exported CSV still writes and prints `E_regen_kJ` / `cycle_E_regen_kJ` / `cycle_regen_kJ`**:
     - `rl/21_flex8dof_cycle.py:124,131-132,138` → exports `E_regen_{swing,boom,arm,bucket}_kJ` in `rl/21_flex8dof_cycle_phases.csv`, `rl/21b_flex8dof_cycle_relief3236_phases.csv`, `rl/24_flex8dof_cycle_fast_phases.csv`, and `runs/runs.csv`.
     - `rl/25_cycle_soil.py:50,58,61` → exports `cycle_E_regen_kJ` and `E_regen_kJ` in `rl/25_cycle_soil_summary.csv` and `rl/25_cycle_*_phases.csv`.
     - `rl/26_cycle_controllers.py:67` → exports `cycle_regen_kJ` in `rl/26_cycle_controllers.csv`.
     - `matlab/flex8dof/run_12d_speed.m:5,19` → prints `E drive/regen kJ`.
   - Furthermore, `rl/21`, `rl/24`, `rl/25`, and `rl/26` execute **without `p["supply"]` enabled**. Independent E3 checks below show that during `dig`, simultaneous positive flow demand reaches **555.9–649.1 L/min** across sand/clay/gravel — exceeding the DX300LCA's official `2 × 247 = 494 L/min` K5V140DT rated delivery by **+12.5% to +31.4%**.

### 1.2 Key Quantitative Conclusions (Preview)
- **Boom Lowering Dominates Recoverable Energy (5.5–5.8× Larger Than Swing on Lab 24 Cycles):** Across all four 18.00 s cycles (`Clay`, `Sand`, `Gravel`, `None/2286 kg`), **Swing + Boom account for 97.3%–98.7% (`264.96–270.42 kJ`)** of all negative work (`268.88–277.91 kJ`), while Arm + Bucket contribute only **1.3%–2.7% (`3.47–7.49 kJ`)** and are economically unrecoverable. Boom alone accounts for **`225.72–228.57 kJ` (82.2%–84.0%)** at up to **`47.9–48.0 kW`** lowering power (`321.6–357.7 L/min` cap-side flow).
- **Energy Storage Is Physically Mandatory:** Instantaneous multi-axis overlap (`E_overlap = 62.81–69.80 kJ`) captures at most **23%–25%** of total negative work; over **75%** occurs during `swing_back` when net four-axis machine power is strongly negative (`−47.6 kW` to `−72.0 kW`).
- **Swing Speed Sensitivity Explains Field-vs-Sim Gap:** Lab 24 caps swing speed at `0.40 rad/s` (`3.82 rpm`, only `38.6%` of the DX300LCA's `9.9 rpm` rating), yielding `39.0–41.9 kJ/cycle` swing braking work (`14.6–17.1 kJ` KE per half-swing). Realistic fast quarry swinging at `0.70 rad/s` (`6.7 rpm`) triples swing kinetic energy (`44.8–52.2 kJ`/half-swing, `~90–105 kJ/cycle`).
- **400,000 Micro-Cycles/Year Cycle-Life Wall Dictates Ultracapacitors or LTO:** At `18.00 s/cycle` (`200 cycles/hr` × `2,000 hr/yr` = `400,000 cycles/yr`, `2,000,000 cycles` over 10,000 hr), an EV-grade NMC battery would require **`92.5 kWh (~694 kg)`** and high-power LFP **`34.7 kWh (~360 kg)`** just to survive 10,000 hr throughput (`138.7 MWh`), whereas an **EDLC ultracapacitor bank (`3.5–5.4 F @ 700 V`, `40–82 kg`)** or **LTO battery (`10.0 kWh, ~193 kg`)** easily meets both `100 kW` peak power and 10,000 hr life.
- **Defensible Fuel-Saving Bounds (18 s Clay Cycle, Nominal):** Swing-only Parallel Hybrid (HB-style): **6.8%** (range `4.4–9.6%`); Parallel ISG + Electric Swing + Boom Electric Recovery: **19.5%** (`14.4–24.3%`); Hydraulic-Hybrid Boom Accumulator: **23.9%** (`17.7–29.5%`); Series Hybrid (retaining throttling MCV): **18.8%** (`−0.7%` to `36.7%` — can *increase* fuel burn if conversion losses exceed recovery + BSFC gain); Full Valve-Less EHA: **31.4%** (`13.6–45.8%`).

---

## 2. E3 Axis-by-Axis & Phase-by-Phase Regenerative Energy Availability

### 2.1 Simulation Protocol & Reproducibility (E3)
All figures in this section were computed directly on commit `70163d6` via `.venv/bin/python` running `ws07_regen_analysis.py` against `dx300sim/flex8dof_cycle.py` with `configs/24_flex8dof_cycle_fast.yaml` (`dt = 0.05 s`, `fine = 0.005 s`, `bucket_L = 1.802 m`, `boom_losses = True`, `relief = True`, `stiff_boom = ('dig',)`), upgraded with J1's physically consistent flags `elastic_gradient = True` and `relief_swing = 269.682875 bar` (`275 kgf/cm²` cracking per `SP000031 p.12`). Lab 21 (`configs/21_flex8dof_cycle.yaml`, `23.85 s` unoverlapped) and saved `runs/j1_clay.npz` (`2.5 ms`, `7201` samples) were cross-checked in the same run.

**Cross-Check Against Saved `runs/j1_clay.npz`:** Re-integrating link-side power $s(q,\theta)\cdot\dot{q}$ on `runs/j1_clay.npz` yielded `[43.28, 255.43, 139.23, 66.02]` kJ positive (sum `503.96 kJ`) and `[40.08, 229.87, 3.03, 1.20]` kJ negative (sum `274.18 kJ`), matching `docs/j1_followup.md:279-280` (`503.957 / 274.183 kJ`) to `<0.01 kJ`. Live `ws07_regen_analysis.py` on `clay` with `elastic_gradient=True` gives `508.38 kJ` gross actuator positive / `268.88 kJ` gross actuator negative (`502.95 / 273.85 kJ` link-side, plus `3.72 kJ` boom cylinder friction loss).

### 2.2 Per-Axis Positive & Negative Work, Peak Power, and RMS Power Across All Cycles (E3)

| Cycle (18.00 s, stiff-dig) | Axis | $E_{\text{pos}}$ [kJ] | $E_{\text{neg}}$ [kJ] | $E_{\text{neg}}$ Share [%] | $P_{\text{pos,pk}}$ [kW] | $P_{\text{neg,pk}}$ [kW] | $P_{\text{rms}}$ [kW] | Recoverability Class |
|---|---|---:|---:|---:|---:|---:|---:|---|
| **Clay** (`1,381.4 kg`) | Swing | 44.52 | 39.01 | 14.5% | 26.38 | 30.30 | 8.76 | **High** (87.6% of own drive) |
| | Boom | 257.66 | 225.95 | 84.0% | 54.39 | 47.86 | 34.70 | **Primary** (87.7% of own drive) |
| | Arm | 139.60 | 2.90 | 1.1% | 64.17 | 8.60 | 16.41 | Impractical (brief transients) |
| | Bucket | 66.60 | 1.02 | 0.4% | 38.95 | 2.57 | 9.57 | Impractical (negligible) |
| | **Total (Simul.)** | **508.38** | **268.88** | **100.0%** | **102.81** | **72.02** | **43.43** | **Recov. Sw+Bm: 264.96 kJ (98.5%)** |
| **Sand** (`1,625.4 kg`) | Swing | 45.49 | 39.77 | 14.8% | 26.39 | 30.30 | 8.94 | **High** |
| | Boom | 271.49 | 225.72 | 83.9% | 57.35 | 47.91 | 35.77 | **Primary** |
| | Arm | 89.19 | 2.35 | 0.9% | 21.31 | 4.38 | 8.57 | Impractical |
| | Bucket | 37.12 | 1.12 | 0.4% | 14.11 | 2.88 | 4.36 | Impractical |
| | **Total (Simul.)** | **443.29** | **268.96** | **100.0%** | **83.15** | **72.02** | **38.23** | **Recov. Sw+Bm: 265.49 kJ (98.7%)** |
| **Gravel** (`1,614.5 kg`) | Swing | 45.44 | 39.73 | 14.6% | 26.39 | 30.30 | 8.93 | **High** |
| | Boom | 270.84 | 226.88 | 83.6% | 57.22 | 47.91 | 35.73 | **Primary** |
| | Arm | 128.94 | 3.59 | 1.3% | 43.34 | 11.48 | 13.82 | Impractical |
| | Bucket | 59.48 | 1.16 | 0.4% | 27.31 | 2.91 | 7.92 | Impractical |
| | **Total (Simul.)** | **504.70** | **271.37** | **100.0%** | **82.97** | **72.02** | **41.94** | **Recov. Sw+Bm: 266.62 kJ (98.2%)** |
| **None / Full Payload** (`2,286.0 kg`) | Swing | 48.14 | 41.85 | 15.1% | 29.19 | 32.54 | 9.44 | **High** |
| | Boom | 308.67 | 228.57 | 82.2% | 65.57 | 47.99 | 38.79 | **Primary** |
| | Arm | 67.53 | 5.98 | 2.2% | 25.85 | 7.95 | 8.20 | Impractical |
| | Bucket | 15.76 | 1.51 | 0.5% | 10.26 | 3.76 | 2.24 | Impractical |
| | **Total (Simul.)** | **440.10** | **277.91** | **100.0%** | **94.51** | **72.02** | **40.42** | **Recov. Sw+Bm: 270.42 kJ (97.3%)** |
| **Lab 21 (23.85 s, Unoverlapped, 2,286 kg)** | Swing | 44.25 | 39.13 | 13.7% | 23.95 | 27.66 | 7.22 | **High** |
| | Boom | 331.44 | 238.47 | 83.6% | 108.35 | 50.55 | 40.51 | **Primary** |
| | Arm + Bucket | 82.65 | 7.81 | 2.7% | 25.73 / 10.20 | 8.37 / 4.15 | — | Impractical |
| | **Total (Simul.)** | **458.34** | **285.42** | **100.0%** | **108.35** | **68.02** | **41.40** | **Recov. Sw+Bm: 277.60 kJ (97.3%)** |

### 2.3 Phase-by-Phase Energy, Peak Power, and Pooled Flow Breakdown (E3)

#### 18.00 s Clay Cycle (`1,381.4 kg` soil collected, stiff-dig)
| Phase | $t_0$ [s] | Dur. [s] | Swing `+/−` [kJ] | Boom `+/−` [kJ] | Arm `+/−` [kJ] | Bucket `+/−` [kJ] | $P_{\text{pos,pk}}$ [kW] | $P_{\text{neg,pk}}$ [kW] | $Q_{\text{pos,pk}}$ [L/min] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `dig` | 0.00 | 3.76 | 0.0 / 0.0 | 0.9 / 2.9 | 90.5 / 1.0 | 58.7 / 0.0 | **102.8** | 14.2 | **615.2** *(>494!)* |
| `lift_swing` | 3.76 | 5.56 | 21.1 / 19.5 | **252.2** / 0.0 | 0.9 / 1.6 | 0.0 / 0.0 | 79.1 | 28.7 | 445.9 |
| `dump` | 9.31 | 3.14 | 0.0 / 0.1 | 4.2 / 8.7 | 42.2 / 0.2 | 7.9 / 1.0 | 27.2 | 7.6 | 283.4 |
| `swing_back` | 12.46 | 5.54 | 23.4 / 19.5 | 0.2 / **214.4** | 6.0 / 0.0 | 0.0 / 0.0 | 27.8 | **72.0** | 118.2 |
| **Cycle Total** | — | **18.00** | **44.5 / 39.0** | **257.6 / 226.0** | **139.6 / 2.9** | **66.6 / 1.0** | **102.8** | **72.0** | **615.2** |

#### 18.00 s Full-Payload (`2,286 kg`, No Soil) vs Sand (`1,625 kg`) & Gravel (`1,615 kg`) Phase Summary
- **`dig` (`0–3.76 s`):** Soil cutting dominates positive demand (`150.1 kJ` in clay, `128.1 kJ` in gravel, `65.8 kJ` in sand, `10.2 kJ` in air) and drives peak flow violations (`615.2` clay, `649.1` gravel, `555.9` sand L/min vs `494 L/min` rated pump delivery). Practically zero recoverable energy (`1.4–3.9 kJ`).
- **`lift_swing` (`3.76–9.31 s`):** Boom hoisting consumes `252.2–301.3 kJ` while swing accelerates (`21.1–24.7 kJ`) and then decelerates (`19.5–22.3 kJ`, peak `-28.7` to `-32.5 kW`) **simultaneously with boom lift**. This is the primary source of direct multi-axis coincidence (`E_overlap` during `lift_swing` is `~20 kJ` from swing braking feeding boom lift directly if electrically/hydraulically coupled).
- **`dump` (`9.31–12.46 s`):** Arm extends (`42.2–55.6 kJ`) and bucket uncurls (`7.9–10.7 kJ`); boom experiences modest lowering/settling (`8.7–13.7 kJ` negative work).
- **`swing_back` (`12.46–18.00 s`):** **The regeneration goldmine.** Empty boom lowers `-55°` (`+50° → −5°`), releasing **`214.4–214.5 kJ`** of gravitational potential energy (nearly invariant with soil type because the bucket is empty!), while empty swing accelerates (`23.4 kJ`) and brakes (`19.5 kJ`). Peak combined negative power reaches **`72.02 kW`** (`47.9 kW` boom + `24–30 kW` swing), while positive demand is only `27.8 kW` peak (swing accel).

### 2.4 Critical Physical Findings on Energy Availability
1. **Why Boom Lowering Is Nearly Soil-Independent (`225.7–228.6 kJ`):** Because the bucket is emptied before `swing_back`, boom gravitational energy recovery depends almost entirely on the deadweight of the bare boom (`2,330 kg`), arm (`1,050 kg`), and empty bucket (`1,120 kg`) = `4,500 kg`. **Caveat (W07-04 / W01-08):** The model omits `1,080 kg` of cylinder assembly masses (`SP002026 p.14`: `2×260` boom + `340` arm + `220` bucket = `+19.3%` front mass); adding true cylinder mass and realistic CoMs will shift boom lowering potential energy upward by roughly **+12% to +18%** (`~255–270 kJ`) — an **E5** uncertainty that must be resolved before hardware sizing.
2. **Direct Overlap vs Energy Storage Requirement:** Total instantaneous multi-axis overlap is only **`62.81 kJ` (Clay), `64.00 kJ` (Sand), `64.49 kJ` (Gravel), `69.80 kJ` (Full Payload)** — just **23.4%–25.1%** of total negative work (`268.9–277.9 kJ`). The remaining **~200 kJ/cycle (~75%)** arrives during `swing_back` when no actuator needs power. Therefore, **any architecture targeting boom recovery MUST include an energy storage buffer (EDLC, LTO battery, or hydraulic gas accumulator)**.
3. **High Peak-to-Mean Power Ratio Drives Peak Shaving:** Across the four 18 s cycles, mean positive actuator power is only **`24.45–28.24 kW`**, while peak positive actuator power is **`82.97–102.81 kW`** (**Peak/Mean ratio = `2.96×` to `3.87×`**, rising to `5.64×` on unoverlapped Lab 21). Adding realistic conventional hydraulic losses (`η_hyd ≈ 0.62–0.75`) plus `10 kW` auxiliary load pushes peak flywheel demand to `115–147 kW` while cycle mean engine load remains just **`45–56 kW`** (~31%–38% of the `147.1 kW` DE08TIS rating).
4. **Swing-Speed Scaling Warning (Why Swing Appears Small in Lab 24):** Lab 24 restricts swing reference velocity to `vmax = 0.40 rad/s` (`3.82 rpm`) — only **38.6%** of the DX300LCA's official **`9.9 rpm` (`1.037 rad/s`)** max slew speed! Because rotational kinetic energy $E_k = \frac{1}{2} I_{\text{sw}}\omega^2$ scales quadratically with speed:

| Swing Operating Speed | Slew [rpm] | Motor Speed (`ig=129.29`) [rpm] | Empty $E_k$ (Up, `136.9e3 kg·m²`) [kJ] | Loaded $E_k$ (`1,381 kg`, `183.0e3`) [kJ] | Full $E_k$ (`2,286 kg`, `213.3e3`) [kJ] | Est. Cycle Swing Braking (2 half-swings) [kJ] |
|---|---:|---:|---:|---:|---:|---:|
| **Lab 24 Ref (`0.40 rad/s`)** | 3.82 | 515 | 10.9 | 14.6 | 17.1 | **39.0 – 41.9** *(incl. Coriolis)* |
| **Fast Quarry (`0.70 rad/s`)** | 6.68 | 864 | 33.5 | 44.8 | 52.2 | **~90 – 105** |
| **Rated Max (`1.037 rad/s`)** | 9.90 | 1,280 | 73.5 | 98.4 | 114.6 | **~185 – 220** |

*Engineering Implication:* At Lab 24's slow `0.40 rad/s` slew, electric swing regeneration alone recovers too little energy (`~39 kJ`) to justify full electrification on its own. At realistic `90°–180°` quarry loading speeds (`0.65–0.85 rad/s`), swing braking energy triples to `~90–140 kJ/cycle`, explaining why Komatsu's swing-only HB215/HB365 achieves measurable field savings in rapid truck-loading duty.

---

## 3. Hybrid Architecture Comparison Matrix (29.3 t DX300LCA Platform)

**Baseline Platform (E1, `docs/j1_parameters.csv`):** Doosan DX300LCA (serial 5001+), operating mass `29,300–29,600 kg` (shipping `29,200 kg`, counterweight `5,300 kg`, turntable `7,700 kg`), DE08TIS 8.071 L turbo-intercooled diesel rated **`147.10 kW` (`200 PS`) @ `1,900 rpm`** (`86 kgf·m ≈ 843 N·m @ 1,300 rpm`), tandem Kawasaki **`K5V140DT`** axial-piston pumps (`2 × 140 cc/rev` geometric, `2 × 247 L/min` rated, `323.6 bar` main / `343.2 bar` boost), hydraulic swing motor (`194.5 cc/rev`, `ig = 1280/9.9 = 129.293`, `269.7 bar` cracking), `15 cc/rev` pilot gear pump.

| Evaluation Dimension | 1. Parallel: ISG + Electric Swing *(Komatsu HB215/HB365 style)* | 2. Parallel: ISG + Elec. Swing + Elec.-Hyd. Boom Recovery | 3. Series Hybrid: Gen-Set → DC Bus → E-Pumps + E-Swing + Boom Rec. | 4. Distributed Electro-Hydraulic Actuators (EHA) *(Valve-less)* | 5. Hydraulic-Hybrid Boom Accumulator *(Cat 336E H / Volvo EC300E / Liebherr ERC)* |
|---|---|---|---|---|---|
| **Energy Recovery Axes** | Swing braking only (`39–42 kJ` Lab 24; `~100 kJ` fast quarry) | Swing (`39–42 kJ`) + Boom lowering (`226–229 kJ`) = **98.5%** of neg. work | Swing + Boom (`265–270 kJ`) | Swing + Boom (`265–270 kJ`) + optional Arm (`~3 kJ`) | Boom lowering (`226–229 kJ`; optional swing hydraulic accum. adds `~39 kJ`) |
| **Forward Efficiency Chain (Shaft → Actuator)** | Cylinders: **62%** (unchanged MCV); Swing: **82%** (EM) | Cylinders: **62%** (unchanged MCV); Swing: **82%** (EM) | Cylinders: **58–62%** *(gen 91% × inv 95% × EM 91% × pump 85% × MCV 72–78% — double-conversion penalty!)* | Cylinders: **66–78%** *(no MCV throttling! gen 91% × inv 95% × EM 92% × EHA pump 86–90% × cyl 94%)* | Cylinders: **62%** (or higher on boom via 3-chamber ERC / secondary unit); Swing: **55%** |
| **Regen Round-Trip Efficiency (Actuator → Reused Work)** | Swing EM→Inv→EDLC→Inv→EM: **~60–68%** | Swing: **~60–68%**; Boom Cyl→Valve→HydMot→Gen→Inv→ESS→ISG: **~35–48%** | Same as Arch 2 (~35–48% boom, ~60–68% swing) | Boom Cyl→EHA Pump-Mot→EM→Inv→ESS→Inv→EM→Pump→Cyl: **~48–58%** | Direct Boom Cyl→Valve→N₂ Acc→Valve→Cyl (or 3-chamber ERC): **~50–70%** *(no electric conversion!)* |
| **Peak-Shaving & Engine Downsizing** | Moderate (`ISG 30–40 kW`); downsizing limited (`147 → 120 kW`) | **High** (`ISG 50–60 kW`); supports `147 → 95–110 kW` (with travel caveat) | **Maximum** (full speed/torque decoupling; `147 → 80–100 kW` steady-state) | **Maximum** + lowest mean power (`147 → 75–95 kW`) | Moderate (shaves boom-lift peaks by `30–50 kW`; cannot shave pure dig/swing peaks unless paired with swing acc.) |
| **Retrofit Complexity on DX300LCA** | **Low–Medium:** Replace hydraulic swing motor with IPM EM on existing `ig=129.3` gearbox; insert wafer ISG between DE08TIS & K5V140DT | **Medium:** Arch 1 + boom regeneration valve block + fixed/variable hydraulic motor-generator (`~50 kW`) on boom cap line | **High:** Remove direct mechanical pump drive; install `110 kW` gen-set, dual `60–80 kW` e-pumps, heavy power electronics | **Very High (Clean-Sheet):** Replace MCV and main pumps with 3–4 bidirectional variable-speed closed-circuit EHAs (differential-area flow-balance valves needed!) | **Low–Medium:** Add `40–50 L` high-pressure N₂ accumulator(s), proportional manifold / secondary pump-motor (or swap boom cylinders to 3-chamber ERC) |
| **Added Mass & Packaging Impact (vs `5,300 kg` CW)** | **+160–220 kg** *(ISG 55 kg, Swing EM 50 kg, EDLC 25 kg, Inv/DC-DC 45 kg)* — easily offset by trimming counterweight by ~200 kg | **+260–380 kg** *(Arch 1 + 40–80 kg EDLC or 193 kg LTO + 55 kg boom MGU + manifold)* — fits in upper-house pump bay / rear counterweight recess | **+450–700 kg** *(Gen 140 kg + 2×E-pumps 180 kg + LTO/EDLC 150–250 kg + cooling/inv 100 kg)* — tight packaging on 29 t upper structure | **+350–550 kg** (offset by removing MCV ~180 kg & K5V140DT ~160 kg → net `+100–250 kg`), high hose/wire routing complexity along boom | **+140–220 kg** *(40–50 L 330-bar acc. ~95 kg + valve/secondary unit ~70 kg)* — compact, no HV safety system required |
| **Safety, Thermal & Maintenance** | HV (`650 VDC`), modest cooling (`<2 kW`) | HV (`650–700 VDC`), liquid cooling (`2.5–4 kW`) | HV (`700–800 VDC`), heavy cooling (`6–10 kW` continuous) | HV (`700–800 VDC`), distributed cooling, cavitation/asymmetry control risk | **No HV**, standard hydraulic maintenance; N₂ precharge & bladder/piston seal inspection |
| **Commercial TRL & Cost Premium** | **TRL 9** (Komatsu HB215LC-3 / HB365LC-3; >10,000 units sold); `+12–18%` capex | **TRL 7–8** (Kobelco SK210HLC / Hitachi ZH210 / prototype research); `+18–25%` capex | **TRL 6–7** (industrial prototypes, some wheel loaders); `+25–35%` capex | **TRL 5–6** (academic / OEM concept machines, e.g. Liebherr/Bosch Rexroth/Volvo EX2); `+35–50%` capex | **TRL 8–9** (Cat 336E H, Volvo EC300E Hybrid, Liebherr R9xx ERC); **`+8–14%` capex** |
| **Nominal Fuel Saving (18 s Clay Cycle, E3)** | **6.8%** (`4.4–9.6%`) *(higher at fast swing)* | **19.5%** (`14.4–24.3%`) | **18.8%** (`−0.7%–36.7%`) | **31.4%** (`13.6–45.8%`) | **23.9%** (`17.7–29.5%`) |

### 3.1 Engineering Verdict & Recommended Thesis Focus
1. **Best Practical Retrofit for DX300LCA Quarry Deployment (Lowest Capex/Risk per % Fuel Saved):** **Architecture 5 (Hydraulic-Hybrid Boom Accumulator / ERC)** for pure boom-dominated excavation, OR **Architecture 2 (Parallel ISG + Electric Swing + Boom Electric Recovery with EDLC/LTO)** when both boom recovery AND peak-shaving / EMS control flexibility are required.
2. **Best Academic M.Sc. Thesis Architecture for EMS Research (L29–L33):** **Architecture 2 (Parallel Diesel-Electric Hybrid: Coaxial ISG + Electric Swing + Electro-Hydraulic Boom Recovery + 700 V EDLC/LTO ESS)** paired with **Architecture 5 (Hydraulic Boom Accumulator)** as a non-electric baseline benchmark. Architecture 2 exposes the richest multi-source energy management problem (diesel throttle/BSFC optimization + ISG torque split + dual regen capture + storage SOC sustenance) without suffering the Series Hybrid double-conversion penalty during heavy clay digging.

---

## 4. Preliminary Component Sizing Methodology (Tagged E3/E4 — Preliminary Design, Not Hardware-Certified)

> **Provenance & Validation Boundary:** All sizing below is derived analytically from the **E3** simulated trajectories at SHA `70163d6` (`18.00 s` Clay, Sand, Gravel, Full-Payload cycles) combined with **E1** DX300LCA mechanical transmission ratios (`ig = 1280/9.9`, `2×140×95×1440 mm` boom cylinders). Because the plant omits `1,080 kg` of cylinder masses (W01-08) and MCV pressure-drop dynamics (W02), these specifications are **preliminary research sizing envelopes (E3/E5)** suitable for simulation Lab L30 — NOT procurement-ready specifications.

### 4.1 Electric Swing Motor-Generator Sizing (E3/E4)
Using the DX300LCA planetary swing gear ratio `ig = 1280 / 9.9 = 129.293` (`dx300sim/flex8dof.py:39`) and swing cracking pressure `269.68 bar` (`SP000031 p.12`, historical `275 bar`):
- **Simulated 18 s Lab 24 Duty (`vmax = 0.40 rad/s`):**
  - Max motor shaft speed: `514.5 – 516.4 rpm`
  - Peak slewing-ring torque: `94.8 kN·m` (Clay/Sand/Gravel) to `102.3 kN·m` (2,286 kg Full Payload) → motor shaft peak torque **`733.3 – 791.4 N·m`**
  - RMS motor shaft torque (over 18 s): **`272.8 – 293.4 N·m`**
  - Peak mechanical power: **`26.4 – 29.2 kW` motoring**, **`30.3 – 32.5 kW` regenerating**; RMS power **`8.8 – 9.4 kW`**
- **Full-Envelope Hardware Sizing (Covering Rated `9.9 rpm` Slew & Relief Stall Torque):**
  - To match OEM hydraulic swing torque (`269.68 bar → 107.94 kN·m` ring; `275 bar → 110.06 kN·m`), motor peak torque must reach **`835 – 855 N·m`** (`T_cont ≥ 320 N·m` continuous with thermal margin).
  - Corner (base) speed: **`550 – 650 rpm`** (yielding **`48 – 58 kW` peak power** at full torque), with field weakening at constant power up to **`1,280 rpm`** (`9.9 rpm` upper structure slew; `1,500 rpm` overspeed margin).
  - **Recommended Machine Type (E4/E5):** Liquid-cooled Interior Permanent Magnet Synchronous Motor (IPM-PMSM), `~55 kW peak / 22 kW continuous`, `850 N·m peak / 320 N·m continuous`, `650–700 VDC` bus, ~`50–65 kg`, direct-flanged to the existing DX300LCA swing planetary gearbox (retaining a mechanical spring-applied hydraulically/electrically released parking brake for slope holding).

### 4.2 Parallel Coaxial ISG / MGU Sizing (Peak Shaving & Load Leveling, E3)
Assuming `η_hyd,fwd = 0.75` for the remaining hydraulic cylinders (boom/arm/bucket) + `η_sw,fwd = 0.82` for electric swing + `η_sw,rec = 0.78` and `η_bm,rec = 0.60` returned to the DC bus, the net engine+ESS power demand $P_{\text{bus}}(t)$ on the 18 s cycles has:
- **Clay (`1,381 kg`):** Mean = `28.15 kW`, Peak = `137.09 kW`, Min (regen) = `−47.61 kW`
- **Full Payload (`2,286 kg`):** Mean = `22.86 kW`, Peak = `122.70 kW`, Min = `−47.61 kW`
- **Sand (`1,625 kg`):** Mean = `23.30 kW`, Peak = `107.89 kW`, Min = `−47.61 kW`
- **Gravel (`1,615 kg`):** Mean = `27.81 kW`, Peak = `107.65 kW`, Min = `−47.61 kW`

**Peak-Shaving Assist Requirement vs Target Engine Ceiling (Clay Worst-Case + `10 kW` Auxiliaries Held Separate):**

| Engine Shaft Ceiling $P_{\text{eng,cap}}$ [kW] | Peak MGU Assist [kW] (Clay / Full Pay.) | Assist Energy/Cycle [kJ (Wh)] (Clay / Full Pay.) | Duration Above Cap [s] (Clay / Full Pay.) | Feasibility Assessment |
|---:|---:|---:|---:|---|
| 147.1 *(Stock DE08TIS)* | 0.0 / 0.0 | 0.0 / 0.0 | 0.00 / 0.00 | No peak shaving needed; ISG used purely for regen injection & load-leveling |
| **110.0** | **27.1 / 12.7** | **11.4 (3.2) / 3.8 (1.1)** | 0.82 / 0.52 | Very mild assist; `30–40 kW` ISG suffices |
| **100.0** | **37.1 / 22.7** | **20.8 (5.8) / 10.3 (2.9)** | 1.18 / 0.78 | **Sweet spot** for `95–110 kW` downsized engine + `50 kW` ISG |
| **90.0** | **47.1 / 32.7** | **36.1 (10.0) / 19.3 (5.3)** | 1.79 / 1.00 | Requires `55–60 kW` ISG; marginal during sustained quarry travel |
| 75.0 | 62.1 / 47.7 | 68.1 (18.9) / 51.9 (14.4) | 2.42 / 3.50 | High assist duty; risky for continuous heavy digging/travel |
| 60.0 | 77.1 / 62.7 | 126.8 (35.2) / 111.9 (31.1) | 5.11 / 4.39 | Exceeds practical parallel retrofit; requires series/battery buffer |

- **Recommended Parallel ISG Sizing (E3/E5):** Coaxial pancake IPM-PMSM between DE08TIS flywheel and K5V140DT coupling, operating at `1,500–1,900 rpm`: **`50–60 kW` peak / `25–30 kW` continuous**, peak torque **`320–380 N·m`** (at `1,500 rpm`), efficiency `92–95%`, mass `~55–75 kg`.

### 4.3 Boom Energy Recovery Sub-Unit Sizing (E3)
During boom lowering (`+50° → −5°`, stroke change `ΔL = 0.7650 m` of `1.440 m`, combined dual-cylinder cap area `A_cap = 307.9 cm²`, annulus area `A_ann = 166.1 cm²`):
- **Swept Volumes:** Cap side expels **`23.55 L`**; rod/annulus side draws **`12.71 L`** make-up flow (leaving `10.84 L` net excess oil if boom-down internal regen check valve is active, or full `23.55 L` if rod make-up is drawn from low-pressure return).
- **Power & Pressure Profile:** Peak lowering power **`47.86–47.99 kW`** (`50.55 kW` Lab 21), cap-side peak flow **`321.6–357.7 L/min`**, boom cap pressure **`100.5–113.5 bar` mean** (`153.9–191.4 bar` peak at high angle, falling to `~75–85 bar` near ground).
- **Option A — Hydraulic Motor-Generator (Architecture 2):** Bent-axis variable-displacement axial-piston motor (`~110–125 cc/rev`, max `3,000 rpm`, `350 bar` rated) coupled to a **`50 kW` peak / `20 kW` cont.** PMSM generator. Variable displacement is essential to regulate boom lowering speed smoothly as cap pressure drops from `190 bar` to `80 bar`, avoiding throttling valve losses.
- **Option B — Hydraulic N₂ Accumulator (Architecture 5, Polytropic $n = 1.4$ Adiabatic):** To store `215 kJ` per boom-lowering stroke:
  - `p0 = 75 bar, p1 = 85 bar → p2 = 180 bar`: Nominal gas volume **`V0 = 46.3 L`**, displaced oil **`ΔV = 17.6 L`**
  - `p0 = 90 bar, p1 = 100 bar → p2 = 220 bar`: **`V0 = 36.7 L`**, **`ΔV = 14.7 L`**
  - `p0 = 105 bar, p1 = 120 bar → p2 = 260 bar`: **`V0 = 31.9 L`**, **`ΔV = 12.3 L`**
  - **Critical Pressure-Matching Caveat:** Because bare-boom lowering cap pressure averages only `100.5–113.5 bar` (and falls below `90 bar` near the bottom of the stroke), a single passive high-pressure accumulator precharged at `90 bar` cannot capture the final 30–40% of the lowering stroke without throttling or pressure intensification. Commercial solutions solve this via: (i) a **dedicated 3rd-chamber Energy Recovery Cylinder** (Liebherr ERC, constantly balancing boom deadweight at `180–280 bar` across the full stroke), (ii) a **hydraulic transformer / secondary motor-pump** (Volvo EC300E Hybrid), or (iii) **dual-pressure accumulator rails**.

### 4.4 Energy Storage Trade Study: Ultracapacitor (EDLC) vs LTO vs LFP vs NMC (E3/E2)
This is the **single most critical sizing constraint** for a heavy hydraulic excavator:
- **Duty Frequency:** At `18.00 s/cycle` → **`200.0 cycles/hr`** (`199.8` at `18.02 s`) × `2,000 operating hr/yr` = **`400,000 micro-cycles/year`** → **`2,000,000 micro-cycles` over a 10,000-hr (5-year) overhaul life**!
- **Per-Cycle Energy Swing ($\Delta E_{\text{cyc}}$, E3):**
  - Swing-only hybrid (HB-style): **`23.2 – 25.7 kJ` (`6.4 – 7.1 Wh`)**, peak power `32–36 kW`
  - Full Parallel Sw+Bm hybrid (load-leveling + regen): **`245.6 – 309.9 kJ` (`68.2 – 86.1 Wh`)** (`355.5 kJ / 98.8 Wh` on Lab 21), peak power **`72–100 kW`**
- **10,000-hr Cumulative Energy Throughput (at `250 kJ = 69.44 Wh` discharged/cycle):** **`138,735 kWh`** (~`139 MWh`)!

| ESS Technology | Cycle Life (FCE or Micro-Cycles) | Peak / Cont. C-Rate | Min. Capacity for 10,000-hr Life | Min. Capacity for `100 kW` Peak | Governing Sized Pack | $\Delta\text{SOC}$ / Cycle | Est. Pack Mass [kg] | Suitability for DX300LCA Parallel Hybrid |
|---|---|---|---:|---:|---:|---:|---:|---|
| **EDLC Ultracapacitor** (`350–700 V`, 75% usable energy) | **>1,000,000** full cycles (essentially unlimited for 18 s duty) | >50C (`>5 kW/kg`) | `0.18 kWh` (`650 kJ` usable, `2×` margin) → `C = 3.54 F` (`241 Wh` total) | `~0.15 kWh` | **`0.24 – 0.37 kWh`** (`3.54–5.44 F @ 700 V`, `650–1,000 kJ` usable) | `~30–45%` energy (`V: 500–700 V`) | **40 – 82 kg** *(+35 kg DC-DC)* | **Optimal for 18 s micro-cycles** (proven on Komatsu HB); cannot power long engine-off idle/travel |
| **Li-ion LTO** *(Lithium Titanate)* | **15,000 FCE** | `10C / 5C` | `9.2 kWh` | `10.0 kWh` | **`10.0 kWh`** | `0.69%` | **~193 kg** | **Strongest single-battery choice**; handles `-20°C` cold quarry starts, 10C pulses, & multi-min engine-off idle |
| **High-Power LFP** *(LiFePO₄)* | **4,000 FCE** | `5C / 2.5C` | **`34.7 kWh`** | `20.0 kWh` | **`34.7 kWh`** *(life-limited)* | `0.20%` | **~360 kg** | Viable only if oversized `3.5×` above energy need; poor cold-charge acceptance below `0°C` (requires active heating) |
| **Standard EV NMC** | **1,500 FCE** | `3C / 1.5C` | **`92.5 kWh`** | `33.3 kWh` | **`92.5 kWh`** *(severely life-limited!)* | `0.08%` | **~694 kg** | **Unsuitable** for pure 18 s micro-cycling (thermal runaway risk, massive oversizing penalty, fast calendar+cycle fade) |
| **Hybrid ESS (HESS): EDLC + LTO/LFP** | EDLC absorbs 18 s pulses; LFP absorbs slow shifts | Combined | `0.25 kWh` EDLC + `10 kWh` LFP | `100+ kW` | **`3.5 F` EDLC + `10 kWh` LFP** | EDLC buffers 100% of 18 s swing | **~180–210 kg** | **High academic & engineering merit** if extended electric-only / engine-off idling is desired |

### 4.5 DC Bus, Power Electronics, SOH Degradation, and Thermal Management (E4/E5)
- **DC Bus Architecture:** **`650 – 750 VDC`** nominal industrial traction bus (minimizes copper mass/current at `100 kW` → `~143 A` vs `>2,000 A` at `48 V`, while staying within standard `1,200 V` SiC/IGBT module ratings).
  - For **EDLC**, a bidirectional interleaved buck-boost **DC-DC converter** (`100 kW`, `η ≈ 96–97.5%`) is mandatory to decouple the swinging capacitor voltage (`350–700 V`) from the regulated `700 VDC` inverter bus.
  - Traction inverters (Swing EM, Parallel ISG, Boom Gen): `1,200 V` SiC MOSFET or IGBT 3-phase inverters (`η ≈ 95–97%` at rated load).
- **SOC / Voltage Windows & SOH Degradation:**
  - **EDLC:** Operate between `0.5 V_max` and `0.95 V_max` (`350–665 V`), unlocking `70%` of stored energy while avoiding overvoltage cell aging (capacitance drops ~20% and ESR doubles after `~10 yrs / 10^6 cycles` if kept `<55°C` and `<2.7 V/cell`).
  - **LTO / LFP:** Restrict operating SOC window to **`35% – 75% SOC`** to stay on the flat voltage plateau and prevent upper-voltage cathode oxidation and lower-voltage impedance rise. In quarry ambient temperatures (`−10°C` to `+45°C`), LFP cannot accept `>0.5C` regen charging below `0°C` without lithium plating — requiring either an EDLC buffer, LTO chemistry (zero-strain anode, zero plating down to `−20°C`), or glycol preheating.
- **Thermal Management:** At `~250 kJ/cycle` cycled every `18 s`, average ESS throughput power is `~14 kW` (RMS `~30–40 kW`). With `~4–6%` combined ESS + DC-DC + inverter losses (EDLC ESR + semiconductor switching), continuous heat rejection is **`~2.5 – 4.5 kW`** — requiring a dedicated `55–65°C` water-glycol cooling loop separate from the `90°C` diesel radiator and `50–60°C` hydraulic oil cooler.

### 4.6 Diesel Engine Downsizing Bounds (`147.1 kW → 90–110 kW` Class) & Mandatory Caveats
- **Theoretical Downsizing Opportunity (E3):** Because mean hybrid bus demand across all four 18 s digging cycles is only **`22.9–28.2 kW`** (`+10 kW` auxiliaries = `33–38 kW` mean engine shaft load) and peak demand exceeds `100 kW` for just `0.4–1.2 s` per cycle (`1.8–20.8 kJ`), a downsized **`95–110 kW`** (e.g., 4.5–6.0 L 4-cylinder Stage V diesel, saving `~250–350 kg` engine mass and lowering friction/idle fuel burn by `~25–35%`) paired with a `50 kW` ISG + EDLC/LTO buffer can execute the 18 s truck-loading cycle with **zero productivity loss**.
- **Five Mandatory Heavy-Equipment Caveats (Why Downsizing Below `~100 kW` Is Risky Without Full Duty-Cycle Validation):**
  1. **Continuous Grade Climbing & Quarry Tramming:** Travel motors can demand **`100–130 kW` continuously for 2–10 minutes** — exhausting a `0.25 kWh` EDLC in `<15 s` and even a `10 kWh` LTO pack in `~10 min`.
  2. **Continuous Hydraulic Attachments:** Hydraulic rock breakers, crushers, and mulcher heads draw steady `80–120 kW` with zero regenerative return.
  3. **Pump Flow & Torque Matching:** Retaining the stock `K5V140DT` (`2 × 140 cc/rev`) on a smaller engine requires recalibrating the EPPR torque-limiter map (`SP002030`) so simultaneous high-pressure digging does not stall the downsized engine if the ESS is depleted.
  4. **Cold-Oil Startup & High-Altitude Derating:** High hydraulic viscosity at `0°C` adds `10–20 kW` parasitic churning; altitudes `>2,000 m` derate turbocharged diesels by `8–15%`.
  5. **Model Fidelity Gap:** Current E3 cycle mean power (`~28 kW`) omits MCV throttling losses, pilot pump (`~3 kW`), cooling fan (`~6–8 kW`), and continuous bucket breakout stall events — true quarry mean shaft load on a 30 t excavator is typically **`55–85 kW`**, limiting realistic downsizing to **`100–115 kW`** (`~22–32%` reduction), NOT `60 kW`.

---

## 5. Energy Management Strategy (EMS) Research Plan

### 5.1 Four-Tier EMS Benchmarking Hierarchy

| EMS Tier | Formulation & Control Law | Real-Time Feasibility | Information Requirement | Role in Thesis (L31–L32) |
|---|---|---|---|---|
| **1. Rule-Based (RB) / Thermostatic Load-Leveling** | Engine tracks filtered load band `[P_min, P_max]` near minimum-BSFC island; ISG shaves peaks `> P_max` and absorbs excess when `SOC < SOC_hi`; regen prioritized into EDLC/LTO up to `V_max` / `I_chg,max`. | Trivial (`<0.1 ms` per step) | Measured `SOC/V_bus`, `P_hyd`, `ω_eng` only (strictly causal) | **Mandatory online industrial baseline** |
| **2. ECMS & Adaptive-ECMS (A-ECMS)** | Instantaneous minimization of equivalent fuel rate at each control step $k$: $\min_{u_k} \Bigl[\dot{m}_f(P_{\text{eng},k}) + s(t)\,\frac{P_{\text{ess},k}}{Q_{\text{LHV}}}\Bigr]$ with PI/proportional co-state adaptation $s(t) = s_0 + K_p(\text{SOC}_{\text{ref}} - \text{SOC}(t)) + K_i \int (\text{SOC}_{\text{ref}} - \text{SOC})\,dt$. | Real-time (`<0.5 ms` per 50 ms step) | Strictly causal (`SOC`, instantaneous power demand, engine BSFC map) | **Primary causal near-optimal controller** (typically within `1–3%` of global DP on cyclic duty!) |
| **3. Model Predictive Control (MPC)** | Receding-horizon optimization (`H = 2–6 s`, `dt = 0.05–0.1 s`) minimizing cumulative fuel + SOC terminal penalty + engine torque-slew penalty subject to `P_eng`, `P_mgu`, `V_bus/SOC`, and thermal constraints; load forecast via phase classifier (`dig / lift_swing / dump / swing_back`) or Markov chain. | Feasible (`5–20 ms` via CasADi/acados QP/NLP) | Causal phase estimator + short-horizon cyclic load predictor | **Best online controller for quasi-periodic digging cycles**; directly exploits known upcoming `swing_back` boom-regen event! |
| **4. Dynamic Programming (DP)** | Offline backward Bellman recursion $J_k^*(x_k) = \min_{u_k}\bigl[L(x_k, u_k)\Delta t + J_{k+1}^*(f(x_k, u_k))\bigr]$ over discretized `SOC` (`100–200` grid points) and `ω_eng` with exact `SOC(T) = SOC(0)` terminal equality constraint. | Offline only (non-causal) | Full cycle trajectory known a priori | **Gold-standard global theoretical lower bound**; exposes the exact optimality gap of RB, ECMS, MPC, and any RL-EMS |

> **RL-EMS Caution (Lessons from Labs 03–20):** If reinforcement learning (SAC/PPO) is later tested for hybrid EMS, it **MUST** be evaluated strictly against **DP (lower bound)**, **A-ECMS**, and **MPC** on **unseen randomized multi-soil, variable-speed, variable-swing-angle cycles** (not a single deterministic 18 s clay cycle, where a static lookup table or ECMS trivially matches DP).

### 5.2 Strict Scientific Fairness & Charge-Sustaining Protocol (Mandatory Gate)
Every EMS comparison in future thesis labs MUST enforce all six fairness invariants:
1. **Strict Charge-Sustaining Equivalence (`ΔSOC = 0`):** Enforce `|SOC(T) - SOC(0)| ≤ 0.5%` (or `|ΔE_ess| ≤ 0.5%` of total fuel energy) across multi-cycle sequences (`≥ 5` consecutive cycles after steady-state warmup). For residual `ΔSOC ≠ 0`, apply **SAE J1711 / WLTP linear fuel-equivalence correction** by evaluating each controller at ≥ 3 initial SOC values and interpolating to `ΔE_ess = 0` — **never** report raw fuel consumption while draining the battery/capacitor!
2. **Identical Cycle Productivity (`m³/h`) & Cycle Time:** Identical cycle duration (`T = 18.00 ± 0.1 s`), identical collected soil mass `m_s` (`±0.5%`), and identical bucket tip path/dump height. (Slower execution trivially saves fuel at the expense of quarry productivity!)
3. **Identical Soil Work & Actuator Constraints:** Same soil model (`bucket_soil.py` after W01-03 fix), same relief pressure limits (`323.6 bar` main / `269.7 bar` swing), same hydraulic pump flow caps (`494 L/min`), and same tracking error tolerance.
4. **Equal Observability Budget:** Causal controllers (RB, A-ECMS, MPC, RL-EMS) receive **only** physically measurable signals (engine RPM, pump pressures, swashplate/EPPR signals, joystick/reference commands, DC bus voltage/current/temperature) — **no oracle soil parameters or future payload** (reserved strictly for offline DP).
5. **Thermal & Power-Limit Feasibility:** Enforce continuous vs peak current/torque derating (`I²t` thermal model) on the Swing EM, ISG, and ESS so controllers cannot abuse 30 s peak ratings continuously.
6. **Transparent Component-Loss Accounting:** Report a closed energy balance (`E_fuel = E_eng_loss + E_aux + E_hyd_loss + E_elec_loss + E_ess_loss + E_soil + ΔE_stored`, closure residual `<0.5%`) for every run.

---

## 6. Defensible Fuel-Savings Bounding Analysis (E3/E2)

### 6.1 Explicit Efficiency Chain & Baseline Assumptions
To prevent inflated claims from raw `E_negative_kJ / E_drive_kJ = 52.9%–63.1%`, `ws07_fuel_bounds.py` bounds diesel fuel savings across three explicit parameter brackets (`Conservative`, `Nominal`, `Optimistic`), including a realistic **`P_aux = 10.0 kW`** (`180 kJ/cycle`) parasitic load (pilot pump `~2.2 kW` hyd / `~3 kW` shaft + cooling fan + alternator + pump churning) and baseline DE08TIS cycle-average **`BSFC_base = 235 g/kWh`** (`ρ_diesel = 0.84 kg/L`):

| Parameter | Conservative | Nominal | Optimistic | Engineering Basis (E1/E2/E5) |
|---|---:|---:|---:|---|
| Conv. cylinder path $\eta_{\text{conv,cyl}}$ (pump × MCV × cyl) | 0.68 | 0.62 | 0.55 | K5V140DT (`0.85`) × open-center/NC MCV (`0.70–0.86`) × cyl (`0.92`) |
| Conv. swing path $\eta_{\text{conv,sw}}$ | 0.60 | 0.55 | 0.50 | Hydraulic swing motor + counterbalance/relief throttling |
| Electric swing fwd $\eta_{\text{sw,fwd}}$ / regen $\eta_{\text{sw,rec}}$ | 0.78 / 0.65 | 0.82 / 0.74 | 0.86 / 0.80 | Inv (`0.95`) × IPM EM (`0.90–0.94`) × gear (`0.95`) × EDLC (`0.92–0.96`) |
| Boom elec.-hyd. regen to DC bus $\eta_{\text{bm,elec,rec}}$ | 0.45 | 0.56 | 0.65 | Cyl (`0.94`) × valve (`0.90`) × hyd. motor (`0.80–0.88`) × gen (`0.90`) × inv (`0.95`) × ESS (`0.92`) |
| Boom hyd. accumulator direct round-trip $\eta_{\text{bm,acc,rt}}$ | 0.50 | 0.62 | 0.72 | Cyl (`0.94`) × valve (`0.90`) × gas thermal/hysteresis (`0.85–0.92`) × reuse valve/cyl (`0.82–0.90`) |
| Bus-to-shaft re-injection $\eta_{\text{bus}\to\text{shaft}}$ | 0.75 | 0.81 | 0.86 | ESS disch × DC-DC × Inv × Parallel ISG |
| Series fwd cylinder path $\eta_{\text{ser,cyl}}$ (via MCV) | 0.58 | 0.62 | 0.68 | Gen (`0.91`) × Inv × EM × variable-speed pump × MCV |
| Valve-less EHA fwd $\eta_{\text{eha,cyl}}$ / boom regen $\eta_{\text{eha,rec}}$ | 0.66 / 0.58 | 0.72 / 0.66 | 0.78 / 0.72 | Throttle-free closed-circuit variable-speed pump-controlled cylinders |
| Engine BSFC shift (Sw-only / Parallel / Series-EHA / Hyd-Acc) | 1% / 1% / 4% / 0% | 2% / 4% / 8% / 2% | 4% / 8% / 11% / 4% | Load-leveling + mild downsizing toward `~210–225 g/kWh` sweet spot |

### 6.2 Defensible Fuel-Savings Bounds Across All Four 18.00 s DX300 Cycles (E3)

| Architecture | **Clay (`1,381 kg`)** Cons / **Nom** / Opt | **Sand (`1,625 kg`)** Cons / **Nom** / Opt | **Gravel (`1,615 kg`)** Cons / **Nom** / Opt | **Full Payload (`2,286 kg`)** Cons / **Nom** / Opt | Clay Nom. Engine Work [kJ/cyc] & Fuel [L/h] |
|---|---:|---:|---:|---:|---:|
| **0. Conventional DX300LCA (Baseline)** | 0.0% / **0.0%** / 0.0% | 0.0% / **0.0%** / 0.0% | 0.0% / **0.0%** / 0.0% | 0.0% / **0.0%** / 0.0% | `1,009.1 kJ` (`15.68 L/h`) |
| **1. Parallel: ISG + Elec. Swing (HB-style)** | 4.4% / **6.8%** / 9.6% | 4.8% / **7.5%** / 10.4% | 4.5% / **6.9%** / 9.8% | 5.0% / **7.8%** / 10.8% | `959.6 kJ` (`14.62 L/h`) |
| **2. Parallel: ISG + Elec. Swing + Boom Elec.** | 14.4% / **19.5%** / 24.3% | 16.0% / **21.4%** / 26.4% | 14.6% / **19.7%** / 24.6% | 16.6% / **22.0%** / 27.0% | `846.3 kJ` (`12.63 L/h`) |
| **3. Hydraulic-Hybrid Boom Accum. (Cat/Volvo)** | 17.7% / **23.9%** / 29.5% | 19.7% / **26.5%** / 32.5% | 17.9% / **24.2%** / 29.8% | 20.1% / **26.9%** / 33.0% | `783.2 kJ` (`11.93 L/h`) |
| **4. Series Hybrid + Sw + Boom Elec. (w/ MCV)** | **−0.7%** / **18.8%** / 36.7% | 2.1% / **21.2%** / 38.7% | **−0.4%** / **19.0%** / 37.0% | 2.8% / **21.8%** / 39.3% | `891.0 kJ` (`12.74 L/h`) |
| **5. Full EHA / Distributed Valve-Less** | 13.6% / **31.4%** / 45.8% | 16.2% / **33.7%** / 47.6% | 13.8% / **31.7%** / 46.0% | 16.8% / **34.3%** / 48.2% | `752.0 kJ` (`10.75 L/h`) |

### 6.3 Critical Scientific Guardrails Against Unverified Fuel Claims
1. **Never Equate `E_negative_kJ / E_drive_kJ` (`52.9%–63.1%`) with Fuel Savings:** Even under optimistic EHA assumptions, round-trip losses and unrecoverable parasitic/digging loads cut practical fuel savings to less than half of the raw negative-work ratio; for swing-only hybridization at Lab 24 speeds, fuel savings are just **4.4%–10.8%**.
2. **Series Hybrid Pitfall (`−0.7%` Conservative Clay):** Adding an electric generator + rectifier + inverter + electric motor in series with a conventional throttling MCV degrades forward digging efficiency by ~15%. Without eliminating MCV throttling losses OR achieving large engine BSFC shifts (`≥8%`) AND high boom regen (`≥55%`), a Series Hybrid can burn **more** fuel than a Parallel Hybrid on heavy clay/gravel digging.
3. **Why Baseline Fuel Rate (`14.0–15.7 L/h`) Is Lower Than Field DX300 Averages (`18–25 L/h`):** Our `18.00 s` reference cycle runs at moderate actuator speeds (`0.40 rad/s` swing, `0.30 rad/s` boom) and omits `1,080 kg` cylinder mass, MCV standby pressure drops, relief-valve dump events during rock stall, and non-productive operator idle/travel segments. All fuel-rate figures above are strictly **E3 bounding estimates**, NOT validated DX300LCA field consumption predictions.

---

## 7. Hybrid Validation Requirements & Recommended Future Thesis Labs (L29–L33)

### 7.1 Prerequisites Before Starting Hybrid Labs (Hard Gating Criteria)
Do **NOT** launch hybrid simulation labs (`L29–L33`) until J1 physical foundations are closed:
- **Gate H0 (Geometry & Mass Closure):** Close W01-01/W01-08 (reconciled DX300LCA pin coordinates, closed lengths, and `1,080 kg` cylinder assembly mass ledger) and W01-03 (McKyes blade adhesion term) so boom potential energy and digging work are physically grounded.
- **Gate H1 (Conventional Hydraulic Loss & Engine Baseline):** Close W02 hydraulic MCV metering losses, dynamic `K5V140DT` P–Q/EPPR pump regulation (`≤494 L/min` enforced dynamically), and acquire a verified **DE08TIS** (or matched Stage V downsized) engine BSFC + full-load torque map (currently absent from repo — **E5**).
- **Gate H2 (Field Duty-Cycle Diversity):** Expand beyond the single slow `0.40 rad/s` Lab 24 reference to a multi-duty test suite: (a) 90° fast truck loading (`0.70 rad/s` swing), (b) 180° deep trenching (`0.80 rad/s` swing, high soil resistance), (c) leveling/grading (low boom regen, high arm/bucket metering), and (d) quarry tramming/idle mix.

### 7.2 Recommended Thesis Laboratory Roadmap (`L29–L33`, Separate From J1 Scope)
Per `AGENTS.md` / `MASTER_CONTINUATION.md`, every lab below uses Hydra configs in `configs/`, `dx300sim.runlog`, pytest invariants first, and strict `ΔSOC = 0` accounting:

| Lab | Title & Objective | Core Engineering Deliverables | Acceptance / Validation Criteria |
|---|---|---|---|
| **L29** | **Conventional Powertrain & Fuel Baseline (`DE08TIS + K5V140DT + MCV`)** | Coupled dynamic pump swashplate (`≤494 L/min`), MCV pressure-drop & meter-out dissipation, auxiliary parasitic load (`10–15 kW`), and DE08TIS BSFC + torque-lug model on multi-duty cycles. | Energy balance closure `<0.5%`; zero pump flow/power violations; baseline fuel rate (`L/h`) cross-checked against OEM/quarry field logs (**E1**). |
| **L30** | **Hybrid Powertrain Models (Parallel Arch 2 vs Hydraulic-Hybrid Arch 5)** | Modular `dx300sim/hybrid/` package: IPM Swing EM (`55 kW / 850 N·m`), Coaxial ISG (`55 kW`), Boom Hyd-Motor-Gen (`50 kW`), `700 V` EDLC (`4.5 F`) & `10 kWh` LTO SOC/ESR/thermal submodels + Hydraulic N₂ Accumulator (`40 L`) thermal-polytropic model. | Unit tests for passivity, efficiency bounds (`0 < η < 1`), EDLC voltage/current clipping, LTO C-rate/SOC limits, and exact energy ledger closure (`<0.5%`) across full 18 s cycles. |
| **L31** | **Global Optimal DP Benchmark & Causal RB / A-ECMS EMS** | Offline DP solver (Bellman recursion, exact `SOC(T) = SOC(0)`) establishing theoretical fuel floor; Causal Rule-Based and Adaptive-ECMS controllers across 4 duty cycles × 3 soils. | Strictly charge-sustaining (`|ΔSOC| ≤ 0.5%` + SAE J1711 correction); identical cycle time & soil mass (`±0.5%`); A-ECMS within `<3–5%` of DP fuel floor. |
| **L32** | **Cycle-Aware MPC & Downsized Engine / HESS Trade Study** | Phase-recognizing receding-horizon MPC (`CasADi` / `acados`, `H = 4 s`); engine downsizing sweep (`147 / 110 / 95 kW`) including 5-min grade-climb check; EDLC vs LTO vs HESS 10,000-hr SOH/throughput aging study. | Real-time solver latency `<20 ms` per `50 ms` step on CPU; quantified fuel, SOH, mass, and travel-margin Pareto frontier. |
| **L33** | **Real-Time HIL & Subsystem Bench Validation** | Scaled electric swing + boom-regen bench or dSPACE/Speedgoat HIL validation of A-ECMS/MPC; sensitivity to `−10°C / +45°C` ambient temperatures and sensor noise. | Closed-loop HIL real-time determinism (`<5%` jitter), verified against offline L31–L32 traces within `<2%` fuel/SOC deviation. |

---

## 8. Findings Register (Workstream 07)

| ID | Sev | Location (`file:line`) | Evid. | Summary | Status |
|---|---|---|---|---|---|
| **W07-01** | **P0** | `rl/21_flex8dof_cycle.py:124,131-132`, `rl/25_cycle_soil.py:50,58,61`, `rl/26_cycle_controllers.py:67`, `matlab/flex8dof/run_12d_speed.m:5,19`, `dx300sim/flex8dof_cycle.py:264` | E3, E4 | Active lab scripts, CSVs, and MATLAB still export uncaptured mechanical negative work under misleading `E_regen_kJ` / `cycle_regen_kJ` labels | Open |
| **W07-02** | **P1** | `rl/25_cycle_soil.py:27-37`, `configs/24_flex8dof_cycle_fast.yaml`, `dx300sim/j1_hydraulics.py:41-81` | E1, E3, E4 | Soil digging cycles (`rl/25`, `rl/26`) run without shared pump supply limits, exceeding `K5V140DT` `494 L/min` delivery by `+12.5%` to `+31.4%` (`556–649 L/min`) | Open |
| **W07-03** | **P1** | Repo-wide (`dx300sim/`, `configs/`, `docs/j1_parameters.csv`) | E1, E4, E5 | Zero engine BSFC/torque map, MCV throttling loss model, electric machine, DC bus, ESS, or EMS models exist; fuel-saving claims cannot be substantiated on current plant | Open (Scope) |
| **W07-04** | **P1** | `dx300sim/flex8dof.py:31`, `docs/j1_parameters.csv:53` | E1, E3, E5 | Omission of `1,080 kg` cylinder assembly masses biases boom potential energy recovery (`226–229 kJ`) low by an estimated `12–18%` and understates swing inertia | Open (Dep. W01-08) |
| **W07-05** | **P2** | `configs/24_flex8dof_cycle_fast.yaml:19-20` | E1, E3, E4 | Conservative `0.40 rad/s` (`3.82 rpm`) swing reference understates quarry swing regenerative potential by `2.5–3×` vs realistic `0.70 rad/s` operation | Open |
| **W07-06** | **P2** | `ws07_regen_analysis.py` (Design Constraint) | E2, E3 | `400,000 micro-cycles/yr` (`138.7 MWh / 10,000 hr`) causes severe cycle-life oversizing on NMC (`92.5 kWh`) and LFP (`34.7 kWh`); EDLC or LTO is mandatory | Advisory / Gate |
| **W07-07** | **P2** | `ws07_fuel_bounds.py` (Architecture Risk) | E2, E3 | Series hybrid retaining a throttling MCV risks negative fuel savings (`−0.7%` clay conservative) due to double electro-mechanical conversion losses | Advisory / Gate |
| **W07-08** | **P3** | `MASTER_CONTINUATION.md:133` (External `R07`) | E4, E5 | External Thesis Hub document `R07` is inaccessible from sandbox; any claims/sizing inside `R07` remain unverified against commit `70163d6` | Blocked (Access) |

---

### Detailed Findings Entries (SHA `70163d6b0795e60c3447e6c9f85862e2fd86018e`)

#### W07-01 — Persistent `E_regen_kJ` Labeling of Uncaptured Mechanical Negative Work Across Active Lab Runners & Exports
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E3, E4**
- **Location:** `dx300sim/flex8dof_cycle.py:227,264`; `rl/21_flex8dof_cycle.py:124,131-132,138`; `rl/25_cycle_soil.py:50,58,61`; `rl/26_cycle_controllers.py:67`; `matlab/flex8dof/run_12d_speed.m:5,19`.
- **Repro:** `grep -rn "E_regen\|cycle_regen" dx300sim/ rl/2*.py matlab/flex8dof/` and inspect `rl/24_flex8dof_cycle_fast_phases.csv:1`, `rl/25_cycle_soil_summary.csv:1`, `rl/26_cycle_controllers.csv:1`.
- **Description & Consequences:** While `flex8dof_cycle.py:264` introduced `E_negative_kJ` and labeled `E_regen_kJ` a deprecated alias, all downstream lab scripts (`rl/21`, `rl/25`, `rl/26`, `run_12d_speed.m`) still read `ph['E_regen_kJ']` and export CSV headers named `E_regen_*_kJ` / `cycle_regen_kJ`. A reader or reviewer inspecting `rl/24_flex8dof_cycle_fast_phases.csv` or `rl/25_cycle_soil_summary.csv` could misinterpret `268.9–282.1 kJ` (`53–63%` of drive work) as recoverable regenerative energy when in reality it is an uncaptured mechanical upper bound dissipated across conventional MCV valves (and includes `1.3–2.7%` unrecoverable arm/bucket noise).
- **Recommended Action:** Emit a `DeprecationWarning` on access to `E_regen_kJ` (or keep it only for frozen legacy tests), rename output columns in all new/regenerated J1/L27+ tables to `E_negative_mech_kJ` with an explicit header note (`upper bound, uncaptured`), and update `matlab/flex8dof/run_12d_speed.m`. Preserve frozen historical CSVs per `AGENTS.md` Rule 3–4.
- **Acceptance Criteria:** Zero new scripts/CSVs/plots in J1/L27+ emit `E_regen` without an explicit hybrid recovery model; automated grep test in `tests/` enforces no `E_regen` column in `tools/` or `dx300sim/j1_*`.
- **Dependencies:** None | **Responsible Agent:** Hydraulics / Software Engineer.

#### W07-02 — Unenforced Shared Pump Flow Cap (`494 L/min`) During Closed-Loop Soil Digging Cycles
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E1, E3, E4**
- **Location:** `rl/25_cycle_soil.py:27-37`, `rl/26_cycle_controllers.py:44-49`, `configs/24_flex8dof_cycle_fast.yaml:6-9`, `dx300sim/j1_hydraulics.py:41-81`.
- **Repro:** Run `ws07_regen_analysis.py` on `clay`, `sand`, `gravel` (`18.00 s`, `stiff_boom=('dig',)`). Peak simultaneous positive actuator flow reaches **`615.2 L/min` (Clay)**, **`555.9 L/min` (Sand)**, and **`649.1 L/min` (Gravel)** during `dig` (`t = 0–3.76 s`), exceeding the official DX300LCA `K5V140DT` rated delivery of **`494 L/min`** (`2 × 247 L/min`, `docs/j1_parameters.csv:21`) by `+12.5%` to `+31.4%`.
- **Consequences:** Peak digging power (`102.8 kW` actuator / `137.1 kW` hydraulic bus at `η=0.75`) and cycle duration (`3.76 s` dig) are physically optimistic because `p["supply"]` is not enabled by default; hybrid peak-shaving and engine-downsizing calculations built on unconstrained flow traces will misestimate true pump saturation and dig-phase duration.
- **Recommended Action:** Enable `p["supply"]` (upgraded to a dynamic two-pump P–Q flow-sharing regulator rather than strict `ValueError` rejection) in L29 before sizing hybrid peak-shaving components or comparing conventional vs hybrid cycle times.
- **Acceptance Criteria:** Pooled positive actuator flow stays `≤ 494 L/min` (or dynamic two-pump `247 L/min` per section with boom/arm confluence logic) throughout all digging phases without solver failure.
- **Dependencies:** W02 (HYD-002) | **Responsible Agent:** Hydraulics & Powertrain Engineer.

#### W07-03 — Absence of Engine BSFC, Hydraulic Metering Loss, and Hybrid Powertrain Submodels (Baseline Fuel Gap)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E1, E4, E5**
- **Location:** `dx300sim/` (no engine, MCV, EM, ESS, or EMS modules); `docs/j1_parameters.csv` (lists only rated `147 kW @ 1,900 rpm` and peak torque `86 kgf·m @ 1,300 rpm`, no BSFC map).
- **Repro:** Inspect `ls dx300sim/` and `grep -i bsfc docs/j1_parameters.csv` (0 matches).
- **Consequences:** Mechanical work differences between controllers (e.g., L26 PD vs LQR vs ADRC `~0.7%` difference) or raw `E_negative_kJ` totals cannot be translated into diesel fuel savings (`L/h`) or hybrid ROI without fabricating unverified efficiency assumptions.
- **Recommended Action:** Execute Lab L29 (DE08TIS BSFC/torque map + K5V140DT volumetric/mechanical loss map + MCV pressure-drop & auxiliary load model) before attempting any hybrid fuel-saving publication claim.
- **Acceptance Criteria:** Verified DE08TIS (or Stage V replacement) BSFC map documented in `docs/j1_parameters.csv` with source citation; L29 baseline fuel consumption validated against quarry/OEM reference data.
- **Dependencies:** Gate H1, OEM/field engine data | **Responsible Agent:** Powertrain & Energy Systems Engineer.

#### W07-04 — Omitted Cylinder Assembly Masses (`1,080 kg`) Bias Boom Potential Energy Recovery Low
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E1, E3, E5**
- **Location:** `dx300sim/flex8dof.py:31` (`m = [2330, 1050, 1120]`), `docs/j1_parameters.csv:53` (`2×260` boom + `340` arm + `220` bucket cyl = `1,080 kg`).
- **Repro:** Compare `sum(F.params()['m']) = 4,500 kg` against `SP002026 p.14` front + cylinder total `5,580 kg` (`-19.3%` mass omission).
- **Consequences:** Boom gravitational lowering energy (`225.7–228.6 kJ` in Section 2.2) and boom cap lowering pressure (`100.5–113.5 bar` mean) are systematically underestimated by ~`12–18%`, which directly affects boom-recovery motor-generator power rating and hydraulic accumulator precharge pressure (`p0`) selection.
- **Recommended Action:** Close W01-08 mass/CoM ledger before finalizing L30 boom recovery and accumulator precharge sizing.
- **Acceptance Criteria:** Reconciled front-attachment mass ledger including cylinder barrel/rod mass splits integrated into `flex8dof_dyn.py` and verified against static boom-holding pressure on a real DX300LCA.
- **Dependencies:** W01-08 | **Responsible Agent:** Multibody Dynamics Engineer.

#### W07-05 — Single Slow Swing Reference (`0.40 rad/s`) Understates Realistic Quarry Swing Regeneration by `2.5–3×`
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E1, E3, E4**
- **Location:** `configs/24_flex8dof_cycle_fast.yaml:19` (`vmax: [0.40, 0.30, 0.25, 0.50]`).
- **Repro:** Compare `vmax[0] = 0.40 rad/s` (`3.82 rpm`) against DX300LCA max swing speed `9.9 rpm` (`1.037 rad/s`, `flex8dof.py:39`); compute $E_k = \frac{1}{2}I_{\text{sw}}\omega^2$ (`14.6–17.1 kJ` at `0.40 rad/s` vs `44.8–52.2 kJ` at `0.70 rad/s`).
- **Consequences:** Designing or rejecting a swing-hybrid architecture solely from the `0.40 rad/s` Lab 24 reference severely underestimates both swing motor peak power requirements (`30 kW` vs `50–60 kW` at fast quarry slew) and swing-only hybrid fuel savings (`6.8%` vs `~12–18%` in rapid 90°–180° truck loading).
- **Recommended Action:** Include a multi-speed, multi-angle quarry duty-cycle suite (`0.40 / 0.70 / 0.90 rad/s` slew; `90° / 180°` swing angles) in L29–L32.
- **Acceptance Criteria:** Hybrid architecture rankings and component sizing evaluated across at least 4 standardized duty cycles (truck loading 90°, deep trenching 180°, grading, tramming/idle).
- **Dependencies:** Gate H2 | **Responsible Agent:** Powertrain & Controls Engineer.

#### W07-06 — 400,000 Micro-Cycles/Year Cycle-Life Constraint Precludes Standard NMC/LFP Batteries Without Severe Oversizing
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E2, E3**
- **Location:** Analytical sizing constraint from `ws07_regen_analysis.py` (`T = 18.00 s` → `200 cycles/hr` → `2,000,000 cycles / 10,000 hr`, `138.7 MWh` throughput).
- **Repro:** Run storage sizing block of `ws07_regen_analysis.py`: `138,735 kWh / 1,500 FCE = 92.5 kWh` (NMC, `~694 kg`); `138,735 / 4,000 FCE = 34.7 kWh` (LFP, `~360 kg`); `138,735 / 15,000 FCE = 9.2 → 10.0 kWh` (LTO, `~193 kg`); `3.54–5.44 F @ 700 V` EDLC (`40–82 kg`).
- **Consequences:** Selecting an undersized `5–10 kWh` NMC or LFP pack for a parallel hybrid excavator would exhaust its cycle life in `6–18 months` (`1,000–3,000 hr`) and trigger cold-weather lithium plating during `50–100 kW` boom-lowering regen pulses.
- **Recommended Action:** Mandate **EDLC (`3.5–5.4 F @ 700 V`)**, **LTO (`≥10 kWh`)**, or **EDLC+LFP HESS** in L30, and include an explicit cycle-throughput/SOH aging metric in all EMS evaluations (L31–L32).
- **Acceptance Criteria:** L30–L32 ESS models enforce C-rate, voltage/SOC window, temperature derating, and cumulative Ah/energy throughput life check (`≥10,000 hr` to 80% SOH).
- **Dependencies:** L30 | **Responsible Agent:** Energy Storage & Powertrain Engineer.

#### W07-07 — Series Hybrid With Conventional MCV Risks Net Negative Fuel Savings During Heavy Digging
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E2, E3**
- **Location:** Analytical bounding calculation in `ws07_fuel_bounds.py` (Section 6.2).
- **Repro:** Run `ws07_fuel_bounds.py`: Conservative Series Hybrid yields **`−0.7%` (Clay)** and **`−0.4%` (Gravel)** fuel savings vs conventional baseline, whereas Parallel ISG + Swing + Boom yields **`+14.4%` to `+14.6%`** under the same conservative assumptions.
- **Consequences:** Pursuing a naive Series Hybrid architecture while keeping the DX300LCA's throttling MCV incurs double electro-mechanical conversion losses on `100%` of digging/lifting power, potentially degrading efficiency on soil-dominated cycles.
- **Recommended Action:** Prioritize **Parallel Hybrid (Arch 2)** and **Hydraulic-Hybrid Boom Recovery (Arch 5)** for DX300LCA retrofit studies; consider Series/Electric powertrain architectures **only** when paired with throttle-free **EHA / independent metering** (Arch 4/5 in Section 6).
- **Acceptance Criteria:** Architectural selection gate in L30 formally documents forward-path vs recovery-path efficiency trade-offs across all 4 soils before committing to EMS controller design.
- **Dependencies:** L29 | **Responsible Agent:** Hybrid Architecture Lead.

#### W07-08 — External Thesis Hub Document `R07` Inaccessible From Audit Sandbox
- **Severity:** `P3` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` | **Evidence:** **E4, E5**
- **Location:** `MASTER_CONTINUATION.md:133` (`https://docs.google.com/document/d/1ZQJyyXYqTFlWlxvQM4D7OHx6NUIsNSDFV8UUYMNv_bg/edit`).
- **Repro:** Sandbox has no network access to Google Drive; no local copy of `R07` exists in the tracked repository.
- **Consequences:** Any hybrid component specs, fuel-saving numbers, or EMS claims written in `R07` have not been cross-checked against the audited `dx300-sim` codebase and must be treated as **E5 (unverified)** until reconciled.
- **Recommended Action:** Cross-check `R07` manually against Tables 2.2, 3, 4.4, and 6.2 of this audit report when outside the sandbox, flagging any fuel-saving claim in `R07` that exceeds the bounding intervals in Section 6.2 or neglects the 400,000 cycles/yr battery life wall (W07-06).
- **Acceptance Criteria:** Reconciliation log created comparing `R07` claims against `07_HYBRID_ARCHITECTURE_AUDIT.md`, with any unverified claims downgraded or corrected before thesis proposal/manuscript submission.
- **Dependencies:** Researcher access to Google Drive | **Responsible Agent:** Researcher / Thesis Author.
