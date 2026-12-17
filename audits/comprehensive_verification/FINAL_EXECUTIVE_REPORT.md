# DX300 Excavator Digital Twin — Final Executive Engineering Audit Report

**Prepared For:** Ahmed Ayyad (M.Sc. Candidate) & Dr. Can Gökçe (Thesis Advisor), Automotive Mechatronics Engineering, Istanbul Okan University  
**Audited Repository:** `Ahmedayyadw/dx300-sim` (`/home/ahmed/ahmed/dx300-sim`)  
**Exact Audited State:** Branch `codex/j1-corrections` · Commit SHA `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Audit Date:** 17 December 2026  
**Baseline Automated Tests:** `.venv/bin/pytest -q -ra` → **224 passed, 4 warnings** (`142.66 s`)  
**Audit Independence:** Read-only verification against source, configs, MATLAB/Simscape scripts, CSVs, and manuscript; zero repository source/test/config/result files edited; every critical finding backed by independent SymPy derivations, numerical checks, or adversarial Python reproductions (`E3`).

---

## 1. Executive Verdict

The `dx300-sim` repository contains a mathematically sound **4-link rigid-body Lagrangian core** (independently verified in SymPy to `< 1.2e-15` relative error, `E3`), bitwise-deterministic ODE execution, and constructive recent remediation commits by Codex (`38d7373..70163d6`) that fixed mechanical energy closure in opt-in release tests, added causal ADRC/LQR discretization, and began separating gross positive work from negative overrunning work.

**However, the project is NOT READY for journal submission (J1), full L27 RL training, or physical DX300 digital-twin validation claims.** Across nine independent engineering workstreams, this campaign identified **100 traceable findings** (**13 P0, 36 P1, 36 P2, 14 P3, 1 P4**), consolidating into **14 root-cause clusters**:

- **Five Immediate P0/P1 Scientific & Engineering Blockers** invalidate current J1 soil cycles, pin moments, pump feasibility, and controller rankings:
  1. **P0 McKyes FEE Tangential Blade-Adhesion Bug (`W01-03`, `W04-01`):** `dx300sim/soil.py:82` and `dx300sim/bucket_soil.py:156` omit the direct blade-adhesion vector $C_a = c_a w d/\sin\alpha$ from horizontal and vertical force projections `H` and `V` (causing `-89.3%` draft error at `10°` rake, `-7.45 kN` vertical error on Lab 24/25 clay, and crashes on sticky cohesive soils). This symbolically resolves the long-standing open `MECH-08`/`CHK-1` negative-$N_a$ anomaly.
  2. **P0 Universal Dual-Pump Flow Violation (`W02-01`, `W03-03`, `W07-02`):** Every benchmark working cycle exceeds the DX300LCA Kawasaki K5V140DT dual-pump capacity (`494 L/min`) during digging (`611.5 L/min` clay, `552.4` sand, `652.4` gravel, `535.1` Lab 21). Strict supply enforcement aborts clay digging at `t = 0.95–0.975 s`, while soft supply mode violates flow continuity (`620.0 L/min`) and bypasses overrunning flows (`944.9 L/min`).
  3. **P0 Broken L27 Protocol & Inverted L26 Controller Ranking (`W06-01`, `W05-01`):** Switching to non-oracle `nominal_control=True` without re-baselining `configs/27_j1_protocol.yaml` (`1380.5 kg / 0.01349 rad` stale vs live `1467.8 kg / 0.07910 rad`) makes `ok_mass` permanently `False` even for zero-residual PD, inflates the RL tracking penalty `34.4×` (`-12,723`), and inverts the L26 ranking relative to committed `rl/j1_l26.csv` and `rl/j1_common.csv`.
  4. **P0 Mixed-Generation Geometry & P1 Pin-Moment Leak (`W01-01`, `W01-02`, `W01-04`, `W04-02`, `W05-03`):** Connected stroke-branch L23 misses SP002026 reach/depth by `+2.24/+2.62/+3.38%` and minimum reach `L` by `+312.2%` (`2.576 m` vs `0.625 m`); `strict_geometry` and `elastic_gradient` remain OFF by default; enabling `elastic_gradient=True` leaks `0.5–4.7 kN·m` of unclosed Euler pitching moment per link in `F.forces()`/`pin_forces()`, while piecewise-linear `0.05°` table differentiation gives `13.9%` bucket derivative error and crashes near stroke boundaries.
  5. **P0 Absent Powertrain Physics, Active `E_regen_kJ` Mislabeling & Leaked FDD Toys (`W03-01`, `W07-01`, `W08-01..03`):** Zero diesel engine/BSFC/hybrid models exist (`>50%` of shaft energy is unmodeled; Simscape pulls `288–544 kW` vs `147.1 kW` DE08TIS; `tools/j1_energy.py:127` overreports supply power by `+615%`); active runners still export `E_regen_kJ`; and `ml/01–02` are disconnected synthetic toys with train=test data leakage and `47–97.5%` OOD false-positive collapse.
- **Zero Physical DX300 Experimental Validation Exists (Tiers 5 & 6 = NONE):** All 224 passing tests verify software/numerical consistency only. No physical DX300LCA pin measurements, chamber pressures, pump flows, strain gauges, fuel rates, or site soil shear tests accompany any result.

---

## 2. Consolidated Workstream Highlights (What Is Verified vs. Broken vs. Unverified)

### Workstream 01 — Mechanical & Multibody ([01_MECHANICAL_AUDIT.md](01_MECHANICAL_AUDIT.md))
- **Verified (`E3`):** Rigid-body `M(q), h(q,qdot), G(q)` and FK/Jacobian match independent Lagrangian & finite-difference derivations to `< 1e-10` (masses/CoMs/inertias remain `E4`).
- **Broken:** Mixed LCA/LC-5/Design-A geometry fails L23 (`L=2.576 m`, rank `4/6`); `strict_geometry` and `elastic_gradient` default OFF; `F.forces()`/`pin_forces()` leak `530–2,040 N·m` Euler moments with `elastic_gradient=True`; `50 ms` soil holds leak up to `750 N·m` and `+99.9 kW` active power; commit `374c703` broke `tools/animate_cycle_2d.py:57` (`NameError: math`); `1,080 kg` cylinder masses (`19.3%` front mass) and `TIP-1` tipping checks are omitted; Simscape isotropic `[Ic;Ic;Ic]` inflates swing inertia `+5,628 kg·m²`.

### Workstream 02 — Hydraulic Engineering ([02_HYDRAULIC_AUDIT.md](02_HYDRAULIC_AUDIT.md))
- **Verified (`E1`/`E3`):** DX300LCA cylinder areas/thrusts (`996.35 kN` dual boom cap @ `323.62 bar`), swing torque (`107.94 kN·m` @ `269.68 bar`), and corner power (`266.45 kW` = `1.81×` diesel) match OEM documents.
- **Broken:** All digging cycles exceed `494 L/min` (`552–652 L/min`); `supply_state(reject_shortfall=False)` breaks flow continuity and ignores overrunning flows (`944.9 L/min`); `relief_cap=False` allows dynamic ringing (`340.7 / -357.9 bar`) while `relief_cap=True` errors with `elastic_gradient=True`; single-chamber `p_equiv` hides backpressure and cavitation (in `lab09b2`, undamped rod chamber cavitates `81.5%` of lowering); Simscape retains generic MathWorks defaults (`525 cc`, `ig=270`, strokes `1450/1500/1000 mm`, `288–544 kW`); boom-only friction & stiff `c_flow=1e8` throttle (`5.2e5 s⁻¹`).

### Workstream 03 — Energy & Diesel Powertrain ([03_ENERGY_DIESEL_AUDIT.md](03_ENERGY_DIESEL_AUDIT.md))
- **Verified (`E3`):** Mechanical energy closure with `elastic_gradient=True` is exact (`+0.0103 kJ` / `0.0021%` on `5 ms` clay; `-0.86 J` at `2.5 ms`).
- **Broken / Missing:** Complete absence of diesel engine dynamics, governor, torque curve, and BSFC map; actuator work (`486.05 kJ`) omits `>50%` of realistic engine shaft demand (`~1,037 kJ` nominal + `+13–72%` tandem metering); `tools/j1_energy.py:127` bypasses `F.drive_power()` (`+615%` error under `supply`); `relief_cap=True` destroys `8.29 kJ` phantom energy in `0.25 s`; bounded DE08TIS Willans surrogate puts 18 s clay fuel at `13.5–18.1–24.0 L/h` (`±25–35%` uncertainty — dwarfing `2–5%` controller differences).

### Workstream 04 — Scientific & Mathematical Verification ([04_SCIENTIFIC_AUDIT.md](04_SCIENTIFIC_AUDIT.md))
- **Verified (`E3`):** SymPy 4-link Lagrangian matches `flex8dof_dyn.py` and MATLAB to `3.5e-16` (`M, G`) and `1.1e-15` (`h`) with exact passivity; LQR DARE (`1.3e-15`) and discrete ADRC triple pole `exp(-wo*dt)` exact.
- **Broken:** Proved symbolically that `soil.py:82` omits tangential blade adhesion $C_a$ in `H, V`; proved `stiffness_gradient` `0.05°` table gives `13.91%` bucket derivative error; proved dual-boom `Vh=0.003 m³` inflates boom stiffness `1.15–1.95×`; exposed severe `paper/refs.bib` contamination (11 unrelated V2X/GLOSA papers, 1 rat morphine paper `anderson_maturation_1975`, local Zotero paths) and obsolete Nov 2026 1-DOF manuscript.

### Workstream 05 — Software & Numerical Engineering ([05_SOFTWARE_NUMERICAL_AUDIT.md](05_SOFTWARE_NUMERICAL_AUDIT.md))
- **Verified (`E3`):** `rtol=1e-6` converged to `1e-10 rad` / `5e-7%` energy; `dt` converges cleanly (`p_obs ≈ 1.3–1.5`); bitwise deterministic (`0.0` diff); flat `603.4 MB` RSS over 54 s multi-cycle runs.
- **Broken:** Missing parameter/input validation (`v_eps=0` hangs Radau `>120 s`, negative mass/bulk modulus silently accepted, off-grid `payload_step` silently dropped); `stiffness_gradient` crashes inside valid `strict_geometry` bounds; `62.72 s` (`0.29×` RT) per clay cycle due to `419k` `kvec` and `1.06M` `cyl_tab` calls (`≥ 3×` speedup straightforward); zero GitHub Actions CI; non-installable `pyproject.toml`; `dx300_params.py` missing from `j1_verify_local.sh` hashes.

### Workstream 06 — Advanced Control Engineering ([06_CONTROLLER_AUDIT.md](06_CONTROLLER_AUDIT.md))
- **Verified (`E3`):** PD (`GM 12.7–22.5 dB`, `PM 61–72°`) and LQR (`GM 8.6–18.4 dB`, `PM 65–72°`) maintain robust flexible-plant margins; CTL-001 relief anti-windup cuts ADRC aggressive overshoot from `39.3° → 8.34°`.
- **Broken:** Stale `27_j1_protocol.yaml` breaks `ok_mass` and inverts L26 rankings; ADRC empty-dig delay margin collapses to `43.6 ms < 1` sample (`M_s = 3.43`, `PM = 21.5°`, `wc=10` unstable `|z|=1.06–1.23`); ADRC anti-windup omits `c_flow` pump throttle (`8.34°` overshoot, `+33.4%` energy); L27 SAC uses `gamma = 1.0` on a clock-free POMDP (`rank 13/16`, `cond = 2.5e13`) with `1.88×` action kink and zero reset jitter; payload estimator multiplies sensor noise `4.3–6.0×` into torque chatter; P1 confounds Economical PD vs Balanced-PD Residual SAC vs payload-blind BC.

### Workstream 07 — Hybrid Powertrain & EMS ([07_HYBRID_ARCHITECTURE_AUDIT.md](07_HYBRID_ARCHITECTURE_AUDIT.md))
- **Verified (`E3`):** On 18 s clay, boom (`225.95 kJ`, `84.0%`) + swing (`39.01 kJ`, `14.5%`) provide `264.96 kJ` (`98.5%` of total negative work); `>75%` occurs in `swing_back` when net power is `-48` to `-72 kW` → energy storage is physically mandatory.
- **Key Architectural Insights:** `400,000 micro-cycles/year` kills standard EV NMC (`92.5 kWh / 694 kg` required for 10,000 hr) — **EDLC ultracapacitors (`3.5–5.4 F`, `40–82 kg`) or LTO (`10 kWh`, `193 kg`)** are required; Series Hybrid with a throttling MCV risks **negative fuel savings (`-0.7%`)**; Parallel ISG + Electric Swing + Boom Recovery (`14.4–24.3%`) or Hydraulic-Hybrid Boom Accumulator (`17.7–29.5%`) are the top DX300LCA candidates. Zero hybrid code exists today; active `E_regen_kJ` CSV exports must be retired.

### Workstream 08 — Fault Detection & Diagnostics ([08_FAULT_DETECTION_AUDIT.md](08_FAULT_DETECTION_AUDIT.md))
- **Broken:** `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py` do not import `dx300sim`, use inverted leak physics and invalid `350 bar` spikes, suffer in-sample train=test leakage (`ml/01`), and collapse to **47.0%–97.5% false-positive rates** under healthy payload shifts.
- **Verified (`E3`):** On live `dx300sim`, `8×` boom seal friction mimics a healthy `+165 kg` payload on unidirectional pressure/ESO monitors (requiring bidirectional hysteresis `m_hat_up - m_hat_down = +396.6 kg` vs `-2.1 kg`), `67%` oil aeration is invisible to pressure (`< 0.12 bar`) but triples `|theta - q|`, and `F.forces()` masks boom seal friction because pressure is computed downstream of `boom_losses`.

### Workstream 09 — Publication & Reproducibility ([09_PUBLICATION_READINESS.md](09_PUBLICATION_READINESS.md))
- **Verdict:** **HOLD / NOT READY.** Requires closing P0/P1 engineering blockers, executing `DEC-1..7`, running `n ≥ 5` seed paired statistics + global LHS UQ, purging `paper/refs.bib`, rebuilding J1 from one clean tagged SHA, and framing claims strictly within the Six-Tier V&V hierarchy (`VALIDATION_MATRIX.csv`).

---

## 3. Seven Executive Decisions Required From Ahmed Ayyad & Dr. Can Gökçe

| Decision | Question Requiring Resolution | Impact |
|---|---|---|
| **`DEC-1`** | Select target venue and choose **Track A** (honest verified simulation benchmark paper, publishable after code/UQ/training fixes) vs **Track B** (physically validated DX300LCA digital twin, gated on `EXT-1` + quarry telemetry). | Controls J1 title, scope, timeline, and acceptance criteria. |
| **`DEC-2`** | Confirm actual DX300LCA (serial 5001+) attachment/coupler/bucket identity and whether dealer drawings / field pin metrology (`EXT-1`) will be acquired before J1. | Resolves `W01-01`/`L23` `+312%` connected-stroke gap vs declaring surrogate limitation. |
| **`DEC-3`** | Resolve `552–652 L/min > 494 L/min` digging flow shortfall via (a) dynamic P-Q destroking regulator, or (b) slower flow-feasible digging waypoints (`≤ 494 L/min`). | Unblocks `W02-01`, `L25`, `L26`, `L27`, `L28`. |
| **`DEC-4`** | Approve L27 RL protocol revisions (`gamma = 0.99/0.995`, observable pressures/frame-stacking, symmetric residual authority, non-zero initial jitter, `n ≥ 5` seeds, re-normalized baseline). | Unblocks researcher-launched L27 full training (`W06-01`, `W06-04`, `W06-05`). |
| **`DEC-5`** | Decide P1 single-move (`RT-1`) disposition: re-run clean fair P1 cohort or confine P1 to M.Sc. thesis background and center J1 on the full working cycle (`L24–L28`). | Resolves 4 missing checkpoints and Economical/Balanced PD & blind-BC confounding (`W06-07`, `W09-04`). |
| **`DEC-6`** | Confirm Hybrid EMS (`WS07`), FDD (`WS08`), and HIL (`R09`) stay strictly in later thesis chapters / J2–J3, and approve quarantining `ml/01–02` into an archived toy folder. | Protects J1 credibility during peer review (`W08-01..03`, `W09-09`). |
| **`DEC-7`** | Confirm `269.683 bar` (`275 kgf/cm²` SP000031 p.12 cracking) as the canonical DX300LCA swing relief default, keeping `275` / `279.49 bar` as sensitivity bounds (`FIX-2`). | Eliminates unit drift across Python and Simscape (`W02-08`). |

---

## 4. Complete Deliverables Directory (`audits/comprehensive_verification/`)

All 17 campaign deliverables have been written cleanly under `audits/comprehensive_verification/`:
- **Master Dashboard:** [00_MASTER_STATUS.md](00_MASTER_STATUS.md)
- **Workstream Reports (01–09):** [01_MECHANICAL_AUDIT.md](01_MECHANICAL_AUDIT.md), [02_HYDRAULIC_AUDIT.md](02_HYDRAULIC_AUDIT.md), [03_ENERGY_DIESEL_AUDIT.md](03_ENERGY_DIESEL_AUDIT.md), [04_SCIENTIFIC_AUDIT.md](04_SCIENTIFIC_AUDIT.md), [05_SOFTWARE_NUMERICAL_AUDIT.md](05_SOFTWARE_NUMERICAL_AUDIT.md), [06_CONTROLLER_AUDIT.md](06_CONTROLLER_AUDIT.md), [07_HYBRID_ARCHITECTURE_AUDIT.md](07_HYBRID_ARCHITECTURE_AUDIT.md), [08_FAULT_DETECTION_AUDIT.md](08_FAULT_DETECTION_AUDIT.md), [09_PUBLICATION_READINESS.md](09_PUBLICATION_READINESS.md)
- **Machine-Readable Registers:** [FINDINGS_REGISTER.csv](FINDINGS_REGISTER.csv) (`100` rows), [EVIDENCE_REGISTER.csv](EVIDENCE_REGISTER.csv) (`21` rows), [PARAMETER_VERIFICATION.csv](PARAMETER_VERIFICATION.csv) (`28` rows), [VALIDATION_MATRIX.csv](VALIDATION_MATRIX.csv) (`13` rows)
- **Action Plans & Synthesis:** [CODEX_ACTION_PLAN.md](CODEX_ACTION_PLAN.md), [RESEARCH_GAP_REGISTER.md](RESEARCH_GAP_REGISTER.md), [FINAL_EXECUTIVE_REPORT.md](FINAL_EXECUTIVE_REPORT.md)

---

## 5. Exact Repository State Audited & Concurrent Codex Advancement Notice

- **Original Audited Commit SHA (Baseline for all 100 findings and E3 runs):** `70163d6b0795e60c3447e6c9f85862e2fd86018e` (`codex/j1-corrections`)
- **Newer Commit SHA Detected at Campaign Close:** `209976ebb579f5351856fff71a0a01ac6d9e936b` (`4621642` engine/leak modules, `d70c5a0` synthetic ML split, `209976e` parameter/verification docs) plus 8 live unstaged Codex edits (`dx300sim/{bucket_soil,flex8dof,flex8dof_ctrl,flex8dof_env,j1_hydraulics}.py`, `tests/test_j1_screen.py`, `tools/{j1_energy,j1_screen}.py`).
- **Audit Isolation Confirmed:** Zero tracked repository files were modified by this verification campaign. Findings touching the newly modified files (`W01-03`/`W04-01`, `W01-04`/`W04-02`, `W02-01..02`, `W03-01,03,05`, `W05-02..03,14`, `W06-03,06`, `W08-01..03,05..07,09`) are flagged in [00_MASTER_STATUS.md](00_MASTER_STATUS.md) Section 6 for targeted re-verification once Codex commits its active working set. All untouched findings — including `W01-01..02`, `W01-11` (`animate_cycle_2d.py`), `W02-05` (Simscape defaults), `W04-04`/`W09-01` (`paper/refs.bib`), `W05-01`/`W06-01`/`W06-04..05` (`27_j1_protocol.yaml` & `j1_cycle_env.py`), `W05-08` (CI/`pyproject.toml`), `W07-01` (`E_regen_kJ`), and all physical validation gaps (`GAP-01..09`) — remain unaffected and open.
