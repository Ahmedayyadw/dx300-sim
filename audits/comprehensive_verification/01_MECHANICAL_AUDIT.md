# Workstream 01 — Mechanical and Multibody Engineering Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Audited Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Prior Audit Baseline:** `199421d` (Codex remediation window: `38d7373..70163d6`, 7 commits)  
**Audit Role:** Workstream 01 — Mechanical and Multibody Engineering  
**Report Path:** `/home/ahmed/ahmed/dx300-sim/audits/comprehensive_verification/01_MECHANICAL_AUDIT.md`

---

## Evidence Classification & Severity Legend

| Code | Definition |
|---|---|
| **E1** | Primary OEM documentation traced in repository parameter/source registers (`SP002026`, `SP000031`, `SP002028`, `DX300LCA`/`DX300LC`/`DX300LC-5`/`DX300LC-7` brochures in `docs/j1_parameters.csv` & `docs/j1_sources.csv`). |
| **E2** | Secondary academic/engineering literature or third-party CAD references (`McKyes 1985`, `Reece 1964`, `Hemami 1994`, `Luengo et al. 1998`, `Shahna et al. 2026`, MathWorks Simscape Excavator). |
| **E3** | Independent numerical/symbolic computation or adversarial test executed directly on commit `70163d6` via `.venv/bin/python` (exact commands and observed values recorded below). |
| **E4** | Direct static inspection of tracked repository source, configuration, and MATLAB/Simscape files at SHA `70163d6`. |
| **E5** | Unverified estimate, placeholder (`PH` / `[CHECK]`), missing hardware measurement, or external evidence outside the audit sandbox. |

**Severity:** `P0` = Critical (physical invalidity, silent solver/kinematic violation, or core physics error), `P1` = High (major quantitative/structural error or parity failure), `P2` = Medium (discretization, edge-case, or tooling regression), `P3` = Low, `P4` = Informational/Scope boundary.

**Inaccessible External Evidence (Explicit Note):** External Thesis Hub / Google Drive documents (`R01–R09`), local quarry CAD/measurements, and `/home/ahmed/ahmed/SETUPO/` are outside the audit sandbox and could not be independently inspected (**E5**). All OEM numbers below are traced through `docs/j1_parameters.csv`, `docs/j1_sources.csv`, and `docs/j1_evidence.md`.

---

## 1. Executive Summary & Verification Scope

An independent mechanical and multibody audit was performed at commit `70163d6b0795e60c3447e6c9f85862e2fd86018e` across: (1) DX300LCA vs LC / LC-5 / LC-7 / Design A / Simscape v3 attachment and cylinder geometry, (2) forward/inverse kinematics, planar Jacobians, cylinder moment arms, singularities, and guard defaults, (3) L23 workspace envelope and rank-deficient calibration, (4) mass, CoM, inertia, payload, and tipping stability, (5) 8-DOF Lagrangian dynamics (`M, h, G`), elastic stiffness gradient (`stiffness_gradient`), and full 3-DOF link Newton-Euler pin balance (`flex8dof_pins.py`), (6) FEE soil cutting (`soil.py`) and bucket contact (`bucket_soil.py`), and (7) Python vs MATLAB (`matlab/flex8dof/` and `matlab/excavator3d/`) parity.

### Bottom-Line Assessment
1. **Rigid-body Lagrangian core (`flex8dof_dyn.py`) is mathematically verified (E3):** Over 100 random 3D states, `M(q)`, `G(q)`, and `h(q, qd)` match an independent Lagrangian implementation to `5.8e-11` (`M, G`) and `6.7e-4 N·m` (`h`), `M` is exact-symmetric (`0.0`) and strictly positive definite (`min eig = 259.32 kg·m²`), and the passivity identity `q̇ᵀh = ½q̇ᵀṀq̇` holds to `7.1e-4 W`. Forward kinematics and planar Jacobians (`flex8dof_pins.tip_jacobian`, `bucket_soil.kin`) agree with finite differences to `1.7e-8 m/rad`.
2. **Three P0 mechanical/physical defects remain unresolved:**
   - **W01-01 (P0):** Front geometry remains a mixed-generation research surrogate (LCA boom/arm/cylinders + LC-5 foot/angle limits + MathWorks Design A arm/bucket pins + mid-stroke closed-length guesses). Connected stroke-branch envelope fails L23: `L = 2.576256 m` (**+312.2%** vs SP002026 `0.625 m`) and `A/B/C` miss by `+2.24% / +2.62% / +3.38%`.
   - **W01-02 (P0):** Bucket four-bar hits toggle singularity at `q4 = +29.2859°` (`a4 = 0`) and a discontinuous branch flip between `+51.10°` and `+51.20°` (`L` jumps `53 mm`, `a4` jumps `+20.37 → +62.50 m/rad`), while `q3 = -160°` and `q4 = -145°` exceed cylinder stroke by `+254.0 mm` and `+238.0 mm`. Yet `strict_geometry` defaults to **`False`** everywhere (`F.params()`, `C.setup()`, `run_cycle()`, `FlexBoomEnv`, `CycleEnv.step()`), and no mechanical end-stop law exists.
   - **W01-03 (P0):** Root cause of **MECH-08 / CHK-1** proven symbolically and numerically: `dx300sim/soil.py:82` and `dx300sim/bucket_soil.py:156` use McKyes's normal-plus-friction reaction factor `Na = (1 - cot α cot(β+φ))/D` but **omit the tangential blade adhesion force** `A_f = c_a w d / sin α` when forming `H` and `V`. As a result, at shallow rake `α = 10°`, increasing clay adhesion `c_a` from `0` to `15 kPa` artificially **reduces** cutting force by **−47.0%** (`11.75 → 6.23 kN`), and physical sticky clay (`c_a = c = 30 kPa`) **crashes** `fee_force()` with `ValueError`. Adding `A_f cos α` yields the exact McKyes total horizontal adhesion coefficient `Na sin(α+δ) + cot α = cos δ / (D sin α) = +4.6537 > 0`.
3. **Critical defects found in Codex's remediation commits (`38d7373..70163d6`):**
   - **W01-04 (P1):** Enabling `elastic_gradient=True` breaks Newton-Euler pitching moment equilibrium in `F.forces()` / `P.pin_forces()` by the exact omitted gradient `(grad[1]-grad[2], grad[2]-grad[3], grad[3])`: **−2,039.74 N·m (boom), −27.24 N·m (arm), +355.35 N·m (bucket)** at 75% relief, and **530.68 / 250.07 / 91.83 N·m** in Lab 24 clay digging.
   - **W01-05 (P1):** Holding `tau_ext = J(q(t0))ᵀ F_tip(t0)` and `F_tip_ext = F_tip(t0)` constant across 50 ms steps in `flex8dof_cycle.py:167-169` leaks up to **750.10 N·m (bucket), 544.15 N·m (arm), 350.54 N·m (boom)** moment residual at step end even with `elastic_gradient=False`.
   - **W01-06 (P1):** `elastic_gradient` remains **OFF by default** in `F.params()`, `C.setup()`, `run_cycle()`, `FlexBoomEnv`, and MATLAB `dyn_flex.m`. Moreover, Python `stiffness_gradient(step=1e-6)` differentiates piecewise-linear `0.05°` lookup tables and nested `e=1e-6` FD (unlike MATLAB's `e=1e-5`), causing `0.24%` knot noise, `4.655%` (`−36.87 N·m`) stroke-clamp error, and `−200.4 kN·m` divergence near toggle.
   - **W01-09 (P1):** Python vs MATLAB/Simscape parity remains broken (`Excavator_Init_Params.m` still has `1450/1500/1000 mm` strokes and `ig=270, Dm=180 cc`; `dx300_set_pins.m` sets isotropic `[Ic; Ic; Ic]` adding **+5,628.4 kg·m² (+2.65%)** fictitious swing inertia at `lift_swing`; `matlab/flex8dof/` never received `aligned_pins`, `soil_tip_force`, `strict_geometry`, or `relief` defaults).
   - **W01-11 (P2):** Commit `374c703` deleted `import math` from `tools/animate_cycle_2d.py` while leaving `math.degrees(q[i, 0])` on line 57 (`NameError` crash in `main()`), contradicting `docs/j1_resolution.md` MECH-06 "Verified".

---

## 2. Parameter Verification Table

| Parameter | Model Value | OEM / Reference Value | Units | Discrepancy | Evid. | Source & Page | Status |
|---|---|---|---|---|---|---|---|
| Boom length `L1` (`A→B3`) | `6.245` (`flex8dof.py:30`) / `6.245349` (`dx300_params.py:19`) / `6.245389` (Design A `_P`) | `6.245` (DX300LCA / LC / -5 / -7) | m | `0.000` (dyn) / `+0.389 mm` (Design A) | E1, E3 | LCA p.15; SP002026 p.13 | Verified (dyn); minor pin-sheet rounding |
| Arm length `L2` (`B3→C4`) | `3.100` (`flex8dof.py:30`, V3 `3.100043`) vs **Design A `2.970452`** (`flex8dof_pins.py:29-30`) | `3.100` (DX300LCA standard arm) | m | **`-129.55 mm` (-4.18%)** in Design A pins | E1, E3 | LCA p.15; SP002026 p.13 | **Conflict (P0)** — pins vs links mismatched |
| Bucket pivot→tooth `L3` | `1.600` (default `F.params()`) / `1.802` (`24_flex8dof_cycle_fast.yaml`, J1) / `1.972433` (Design A `C4→D2`) | Unverified for LCA; `1.910` (LC-5 preprint) | m | Fitted to BOF (`1.802`); `+170.4 mm` vs Design A | E2, E3, E5 | `flex8dof.py:29-30`; `j1_parameters.csv:46` | **Unverified / Fitted** |
| Boom foot `(r0, z0)` | `(0.120, 1.850)` (`flex8dof.py:18`) | Unverified for LCA (`(0.120, 1.850)` = LC-5 Shahna 2026; L23 fit `(0.101, 1.761)`) | m | Unknown vs LCA | E2, E5 | `j1_parameters.csv:43`; `flex8dof.py:21-23` | **Mixed-gen proxy (E5)** |
| Boom mass `m1` | `2330.0` | `2330` (LCA 5001+); `2335` (LC-5) | kg | `0 kg` (LCA) | E1 | SP002026 p.14 (`j1_parameters.csv:52`) | Verified (bare boom; excl. cyls) |
| Arm mass `m2` | `1050.0` | `1050` (LCA 5001+ 3.1m); `1070` (LC-5) | kg | `0 kg` (LCA) | E1 | SP002026 p.14 (`j1_parameters.csv:52`) | Verified (bare arm; excl. cyls) |
| Bucket mass `m3` (empty) | `1120.0` | `1101` (DX300LC); `1120` (LC-5 GP); `1104` (LC-7); LCA unverified | kg | `+19 kg` vs LC; LCA unverified | E1, E5 | `j1_parameters.csv:31,41-42` | **Mixed-gen proxy (E5)** |
| Cylinder assembly masses | **Omitted (`0 kg`)** in dynamics (`1e-3` scale in `dx300_set_masses.m`) | `2×260` (boom) + `340` (arm) + `220` (bucket) = **`1080 kg`** | kg | **`-1080 kg` (-19.3% of 5,580 kg front)** | E1, E4 | SP002026 p.14 (`j1_parameters.csv:53`) | **Omitted (P1)** |
| Link CoM offsets `lc` | `[2.90, 1.30, 0.70]` (on-axis; `lc3` fixed with payload) | Unavailable | m | Unverified; ignores boom curvature & payload CoM shift | E5 | `flex8dof.py:30`; `engineering_review.md:46` | **Estimated (E5)** |
| Link inertias `Ic` | `m L² / 12` = `[7572.5, 840.88, 303.07]` (empty, `L3=1.802`); `Ic3 = 921.66` (full) | Unavailable | kg·m² | Lumped 1D rod; Simscape sets isotropic `[Ic,Ic,Ic]` | E3, E4, E5 | `flex8dof.py:31`; `dx300_set_pins.m:51` | **Estimated / Parity error** |
| Upper swing inertia `I1` | `60,000` | Unavailable (CW `5300`, turntable `7700` kg in SP002026 p.14) | kg·m² | Unverified placeholder | E1, E5 | `flex8dof.py:24`; `j1_parameters.csv:54` | **Estimated (E5)** |
| Boom cyls (2×) bore/rod/stroke | `140 / 95 / 1440` (`flex8dof.py:32`, `LCA_STROKE_M`); `1450` in `STROKE_M` & `Excavator_Init_Params.m:51` | `140 / 95 / 1440` (LCA & LC); `140 / 95 / 1450` (LC-5/-7) | mm | `0` (flex8dof); **`+10 mm`** in Simscape & legacy `STROKE_M` | E1, E4 | LCA p.13; LC p.7; D5/D7 p.16 | Verified in `flex8dof`; **Simscape mismatch** |
| Arm cyl bore/rod/stroke | `150 / 105 / 1755` (`flex8dof.py:33`); **`1500`** in `Excavator_Init_Params.m:74` | `150 / 105 / 1755` (LCA & LC); `1670` (LC-5/-7) | mm | `0` (flex8dof); **`-255 mm`** in Simscape | E1, E4 | LCA p.13; LC p.7; D5/D7 p.16 | Verified in `flex8dof`; **Simscape mismatch** |
| Bucket cyl bore/rod/stroke | `140 / 90 / 1150` (`flex8dof.py:34`); **`1000`** in `Excavator_Init_Params.m:97` | `140 / 90 / 1150` (LCA & LC); `135/90/1150` (LC-5/-7) | mm | `0` (flex8dof); **`-150 mm`** in Simscape | E1, E4 | LCA p.13; LC p.7; D5/D7 p.16 | Verified in `flex8dof`; **Simscape mismatch** |
| Closed lengths (boom / arm / bkt) | `2.010` / `2.984135` / `1.664794` (`flex8dof.py:45,67-68`); `2.000` in `rl/23_working_range.py:21` | Unconfirmed for LCA (`2.010` = LC-5; arm/bkt assumed mid-stroke at Design A) | m | Inconsistent with envelope (`L = 2.576 m`) | E3, E5 | `j1_parameters.csv:45`; `rl/23_working_range.py:21` | **Unverified / Invalid (P0)** |
| Arm & bucket angular limits | `[-160, -30]` / `[-145, +47]` (`flex8dof.py:27`) | LC-5 preprint; connected stroke branch gives `[-129.92, -30]` / `[-76.87, +29.29]` | deg | Exceeds stroke by `254/238 mm`; crosses toggle `+29.29°` | E2, E3 | `flex8dof.py:27`; `ws01_kinematics_geometry.py` | **Inconsistent (P0)** |
| Swing motor & gear ratio | `Dm = 194.5 cc/rev`, `ig = 1280/9.9 = 129.29` (`flex8dof.py:39`); Simscape `180 cc/rev`, `ig = 270` | `194.5 cc/rev` (SP000031 p.12); gearbox `21.968` (SP002028) × ring/pinion ~5.9 | cc/rev, — | Simscape **`ig` +108.8%**, **`Dm` −7.5%** | E1, E4 | SP000031 p.12; `Excavator_Init_Params.m:117-118` | Verified in `flex8dof`; **Simscape mismatch** |
| Bucket capacity & cutting width | `1.27 m³`, `1.334 m` (`bucket_soil.py:28`, `soil.py:48`) | `1.27 m³` (LCA p.15); `1.334 m` (SP002026 p.13) | m³, m | `0` (verify tooth side-cutter width) | E1, E4 | LCA p.15; `soil.py:48` | Verified (verify installed bucket) |
| Envelope `A/B/C/F/G/L` (J1 connected, `L3=1.802`, `Lcl=2.010`) | `10.985 / 10.827 / 7.629 / 10.278 / 8.739 / 2.576` | SP002026 p.13: `10.745 / 10.550 / 7.380 / 10.310 / 8.855 / 0.625` (LCA p.15: `.../7.360/10.330/8.845/0.595`) | m | **`+2.24 / +2.62 / +3.38 / -0.31 / -1.31 / +312.2%`** | E1, E3 | SP002026 p.13; LCA p.15; `rl/j1_inverse.csv` | **FAILS L23 (P0)** |
| Soil params (`sand`/`clay`/`gravel`) | `rho 1600/1800/1900`, `c 0/30/0 kPa`, `ca 0/15/0 kPa`, `phi 32/20/40°`, `A_teeth 0.0075 m²`, `sigma_pen 1/1.5/3 MPa` | Textbook estimates (no field triaxial/cone-index tests) | SI | Unvalidated surrogate | E2, E5 | `soil.py:43-47`; `bucket_soil.py:29-30` | **Estimated (E5)** |

---

## 3. Geometry Uncertainty Register

| Subsystem / Group | Status | What Is Known (E1) | What Is Mixed / Assumed (E2/E5) | What Is Missing (Blocks Physical Validation) |
|---|---|---|---|---|
| **Boom structure & base** | Mixed | `L1 = 6.245 m`, bare mass `2330 kg`, 2× `140×95×1440 mm` LCA cylinders, 2× `260 kg` cyl assemblies. | Foot `(r0, z0) = (0.120, 1.850) m` from LC-5 preprint; drawing-digitized pins `A2=(0.571,-0.695)`, `Cref=(2.629,0.850)` at `4.4 mm/px`; `Lclosed = 2.010 m` (LC-5) vs `2.000 m` (L23). | Measured DX300LCA foot `(r0, z0)`, pin coordinates `A1, A2, B1, B2, B3`, exact boom closed length, mechanical end-stop angles, bent-boom 2D CoM & full inertia tensor. |
| **Arm (stick) & arm cylinder** | Mixed / Incompatible | `L2 = 3.100 m`, bare mass `1050 kg`, `150×105×1755 mm` cylinder, `340 kg` cyl assembly. | Pins `B2, B3, C1` copied from MathWorks Design A (`|B3-C4| = 2.970 m`); `L3_closed = 2.984135 m` guessed by placing Design A at mid-stroke; `q3_lim = [-160, -30]°` from LC-5 (exceeds stroke by `+254 mm` at `-160°`). | Measured DX300LCA pins `B2, B3, C1, C2, C3, C4` on the actual 3.100 m arm, actual `L3_closed`, mechanical stop angles, CoM & inertia tensor. |
| **Bucket & four-bar linkage** | Mixed / Singular | `1.27 m³` heaped capacity, `1.334 m` width, `140×90×1150 mm` cylinder, `220 kg` cyl assembly. | Pins `C2, C3, C4, E1, D1` from MathWorks Design A; `L4_closed = 1.664794 m` guessed via mid-stroke; `L3 = 1.802 m` back-fitted to ISO BOF (vs `1.60 m` default, `1.972 m` Design A); `m3 = 1120 kg` (LC-5); `q4_lim = [-145, +47]°` crosses toggle `+29.29°` and over-strokes by `+238 mm`. | Measured DX300LCA four-bar lengths (`C3-E1`, `E1-D1`, `C4-D1`, `C3-C4`, `C2-C4`), actual `L4_closed`, tooth-tip vector `C4→D2` (and quick-coupler if fitted), physical bucket curl/dump stops, empty & filled CoM/inertia. |
| **Simscape v3 vs `aligned_pins`** | Synthetic / Divergent | `DX300 v3` stretches `|B3-C4|` to `3.100043 m`; `aligned_pins` reproduces `6.245 / 3.100 / 1.802 m` and preserves Design A `|B2-C1|`, `|C2-E1|`. | `DX300 v3` shifted `C3, C4, E1, D1` by `129.6 mm` without moving `C2` (stretching `|C2-E1|` by **`+129.165 mm`**); `aligned_pins` anchors `C1` to `B3` and `C2, C3, E1` to `C4` (stretching `|C1-C2|` by **`+126.901 mm`**). | One unified, physically measured 12-pin ledger replacing Design A, DX300 v3, and `aligned_pins` simultaneously. |
| **Undercarriage / Swing / Base** | Placeholder / Omitted | Counterweight `5300 kg`, turntable `7700 kg`, lower `10660 kg`, operating mass `29,300` (LCA p.12) vs `29,600` (cover) vs `29,200` shipping. | `I1 = 60,000 kg·m²` placeholder; rigid fixed base (no track/ground compliance, no tipping model TIP-1); ring/pinion ratio ~5.9 derived from `1280/9.9`. | Turntable/CW CoMs and swing inertia, track gauge/tumbler dimensions for tipping checks, exact swing ring tooth count. |

---

## 4. Independent Calculation & Adversarial Test Results (E3)

All scripts were executed unmodified against commit `70163d6b0795e60c3447e6c9f85862e2fd86018e` from `/home/ahmed/ahmed/dx300-sim` using `.venv/bin/python`. Scratch verification scripts are archived at `/home/ahmed/.gemini/antigravity/brain/768b36db-ce1c-43ac-9cde-8c32016ee488/scratch/ws01_*.py`.

### 4.1 Kinematics, Pin Variants, Singularities, and Workspace Envelope
**Command:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_kinematics_geometry.py`
- **Forward kinematics & Jacobian (50 random poses):**
  - `max |F.tip - FK_indep| = 1.986e-15 m`
  - `max |P.tip_jacobian - J_FD| = 1.710e-08 m/rad`; `max |B.kin_J - J_FD| = 1.710e-08 m/rad`
  - `boom_cyl` vs `boom_geometry.py` (`[-60°, +80°]`): `max |dL| = 8.882e-16 m`, `max |da| = 3.331e-16 m/rad`.
  - `arm_cyl` (`e=1e-6` FD) vs exact analytical `dL/dq3`: `max err = 1.036e-09 m/rad`.
- **Pin geometry divergence:**
  - Design A (`flex8dof_pins._P`): `|A1-B3| = 6.245389 m`, **`|B3-C4| = 2.970452 m` (−129.55 mm vs official 3.100 m)**, `|C4-D2| = 1.972433 m`, `|B2-C1| = 3.861635 m`, `|C2-E1| = 2.239794 m`.
  - DX300 v3 (`export_cycle_to_simscape.py`): `|B3-C4| = 3.100043 m`, but `C2` did not move with `C3, C4, E1, D1`, stretching `|C2-E1|` by **`+129.165 mm`** (`2.368959 m`) and `|C2-C4|` by **`+124.511 mm`**.
  - `aligned_pins()` (`flex8dof_pins.py:102`): forces `|A-B3|=6.245`, `|B3-C4|=3.100`, `|C4-D2|=1.802 m`, stretching `|C1-C2|` by **`+126.901 mm`** (`1.1315 m` vs `1.0046 m`) and `|B3-C2|` by **`+32.519 mm`**.
- **Cylinder bounds, singularities & four-bar branch flip:**
  - Boom (LCA `2.010..3.450 m`): `q2 ∈ [-47.1358°, +59.3237°]`; singularities (`a2=0`) at `-74.7802°` and `+105.2198°`. (LC-5 `1.450 m` stroke gives `q2_max = +60.4436°`.)
  - Arm (`L3_closed = 2.984135 m`, stroke `1.755 m`): full extension reached at **`q3 = -129.9247°`**; at `q3_lim_deg[0] = -160°`, `x = 2.0090 m` (**+254.0 mm over-stroke**). Singularities at `-179.9827°` and `+0.0173°`.
  - Bucket (`L4_closed = 1.664794 m`, stroke `1.150 m`): full extension reached at **`q4 = -76.8732°`**; at `q4_lim_deg[0] = -145°`, `x = 1.3880 m` (**+238.0 mm over-stroke**). **Toggle singularity (`a4 = 0`) at `q4 = +29.2859°`** (`L = 1.869930 m`, `x = 0.2051 m`). **Four-bar branch flip discontinuity between `+51.10°` and `+51.20°`** (`L` jumps `2.5814 → 2.6343 m`, `a4` jumps `+20.3697 → +62.5034 m/rad`); closure lost above `+51.20°`.
  - **Default vs strict guard (`F.cyl_tab`):** With default `strict_geometry=False`, `cyl_tab(2, +35°)` silently returns `a = +0.3605 m/rad` (**wrong sign, past toggle**), `cyl_tab(2, +47°)` returns `a = +3.0809 m/rad`, and `cyl_tab(2, -145°)` silently returns `x = +1.3880 m` (clamped in `kvec`). With `strict_geometry=True`, all three correctly raise `ValueError`.
- **Workspace envelope (`j1_inverse.py`, J1 connected stroke branch, `L3=1.802 m`, `Lclosed=2.010 m`):**
  - Exact match (`0.000e+00 m` diff) with `rl/j1_inverse.csv`: `A = 10.9852 m (+2.24%)`, `B = 10.8265 m (+2.62%)`, `C = 7.6294 m (+3.38% vs SP002026 / +3.66% vs LCA)`, `F = 10.2776 m (-0.31%)`, `G = 8.7393 m (-1.31%)`, **`L = 2.5763 m (+312.20% vs 0.625 m / +332.98% vs 0.595 m)`**.

### 4.2 Multibody Dynamics, Passivity, Stiffness Gradient & Tipping
**Command:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_dynamics_energy_gradient.py`
- **Lagrangian core (100 random 3D states `(q, q̇)`):**
  - `max |M_code - M_indep| = 5.821e-11 kg·m²`, `max |G_code - G_indep| = 5.821e-11 N·m`, `max |h_code - h_indep| = 6.674e-04 N·m` (FD step `1e-7`), `max |M - Mᵀ| = 0.0`, `min eig(M) = 259.3181 kg·m²` (strictly PD), `max |q̇ᵀh - ½q̇ᵀṀq̇| = 7.114e-04 W`.
- **Stiffness gradient (`F.stiffness_gradient`, 90% relief deflection) vs fine direct reference (`e_cyl=1e-7, h=1e-5`):**
  - Interior nominal `[10°, -90°, -60°]`: exact `[-3037.72, +471.33, +575.97] N·m`, Python `[-3037.72, +472.46, +576.31] N·m` (`+1.13 N·m / 0.239%` arm table-linearization error).
  - Across `±0.001 rad` around a `tab4` knot near `-60°`: piecewise-constant slope jumps cause `max err = 1.1753 N·m (0.242%)`.
  - Direct `bucket_cyl` (`q4 = 25°`, past `q4_ref + 40°` table bypass): `step=1e-6` gives `-11298.81 N·m` vs exact `-11301.50 N·m` (`+2.68 N·m` nested-FD error); widening to `step=1e-5` (as in MATLAB `dyn_flex.m`) drops error to `0.003 N·m`.
  - Near bucket toggle (`q4 = 29.0°`): gradient blows up to **`-200,414.07 N·m`** (`K4 ∝ a4² → 0`, `(θ-q) ∝ 1/a4²`, so `½ dK/dq (θ-q)² ∝ 1/a4³`).
  - At arm stroke-clamp boundary (`q3 = -129.9247°`): clamp kink causes **`-36.87 N·m (4.655%)`** gradient error.
- **Inertia parity & tipping:**
  - At `lift_swing` (`[50°, -100°, -70°]`, full `2286 kg` payload): `M[0,0] = 212,478.1 kg·m²`. Simscape's `dx300_set_pins.m:51` isotropic `[Ic; Ic; Ic]` adds `Σ Ic sin²(φ) = +5,628.4 kg·m²` (**+2.65%** of `M[0,0]`).
  - At max ground reach `B` with `2286 kg` payload (modeled attachment `6786 kg` excluding `1080 kg` cylinders): overturning moment is `471.7 kN·m` about swing axis and **`385.1 kN·m`** about a `1.30 m` side track edge, vs estimated restoring moment `485.6 kN·m` (estimated over-side static **SF ≈ 1.26**, unmonitored by the rigid-base plant).

### 4.3 Full 3-DOF Newton-Euler Pin Balance (`flex8dof_pins.py`)
**Command:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_pin_newton_euler.py`
Checking radial force `ΣF_r = m a_r`, vertical force `ΣF_z = m(a_z + g)`, and pitching moment about link COM `ΣM_y = I_c φ̈ + I_c cos(φ) sin(φ) q̇₁²` on boom, arm, and bucket:

| Test Case | Max `|ΔF|` [N] | Boom `ΔM` [N·m] | Arm `ΔM` [N·m] | Bucket `ΔM` [N·m] | Root Cause |
|---|---:|---:|---:|---:|---|
| **1a.** Static, `aligned=True`, `grad=False` | `3.3e-11` | `-0.001` | `+0.001` | `-0.000` | Closed (table/FD tol) |
| **1b.** Static, `aligned=False` (legacy Design A) | `4.6e-12` | `-6.788` | **`+605.033`** | **`-597.539`** | `2.970 m` vs `3.100 m` arm |
| **2a.** Dynamic 3D (`q̇₁=0.6`), `aligned=True`, `grad=False` | `4.9e-11` | `-0.011` | `+0.004` | `+0.007` | Closed (even with 3D swing!) |
| **2b.** Dynamic 3D (`q̇₁=0.6`), `aligned=False`, `grad=False` | `7.5e-11` | `-1.725` | **`+6,214.607`** | **`-6,210.752`** | Legacy Design A mismatch |
| **3.** Dynamic 3D, `aligned=True`, **`grad=True`** | `2.3e-11` | **`-2,039.740`** | **`-27.241`** | **`+355.349`** | **Exact match to `(g1-g2, g2-g3, g3)` = `(-2039.729, -27.245, +355.342)`!** |
| **4a.** Dynamic 3D + 95 kN Soil (same pose), `grad=False` | `8.0e-11` | `-0.011` | `+0.004` | `+0.007` | Closed at instantaneous pose |
| **4b.** Dynamic 3D + 95 kN Soil (same pose), **`grad=True`** | `9.2e-11` | **`-2,039.740`** | **`-27.241`** | **`+355.349`** | Same `stiffness_gradient` leak |
| **5a.** `run_cycle` clay dig, `grad=False`, step START | `~1e-11` | `0.02` | `0.02` | `0.01` | Closed at step start `t0` |
| **5b.** `run_cycle` clay dig, `grad=False`, **step END (+50 ms)** | `~1e-11` | **`350.54`** | **`544.15`** | **`750.10`** | **Frozen `tau_ext(t0)` vs moved tip `J(q(t))ᵀ F_tip(t0)`!** |
| **5c.** `run_cycle` clay dig, **`grad=True`**, step START / END | `~1e-11` | **`530.68 / 530.68`** | **`250.07 / 681.42`** | **`91.83 / 663.72`** | Combined `stiffness_gradient` + frozen `tau_ext` leaks |

### 4.4 Soil Cutting Law & Bucket Contact Adversarial Tests
**Commands:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_soil_adversarial.py` + SymPy verification
- **FEE negative `Na` adhesion paradox (`dx300sim/soil.py:54,82`):**
  - Built-in `clay` (`c=30 kPa, ca=15 kPa, φ=20°, δ=13°`, `d=0.20 m`) at `α=10°`: `Na = -2.6041`, `P(ca=0) = 11.75 kN` vs `P(ca=15 kPa) = 6.23 kN` (**−47.0% drop from adding stickiness!**).
  - Sticky clay (`c=30 kPa, ca=30 kPa`, `d=0.20 m`, `α=10°`): **`fee_force()` raises `ValueError: No admissible nonnegative cutting force`**! Soft sticky clay (`c=5 kPa, ca=15 kPa`) crashes for all `α ∈ [10°, 20°]`.
  - **Symbolic proof (SymPy):** In `soil.py:82`, `H` omits tangential blade adhesion `A_f cos α = c_a w d cot α`, giving horizontal adhesion coefficient `Na sin(α+δ) = -1.0176` at `α=10°`. Including `A_f` yields `Na sin(α+δ) + cot α = cos δ / (D sin α) = +4.6537 > 0` (always positive for all `α ∈ (0°, 90°]`) and `V_coeff = Na cos(α+δ) - 1 = -3.3973`.
- **`fee_table` discretization error (`bucket_soil.py:130`):** Nearest-integer-degree rounding (`int(round(alpha - 10))`) causes **`14.10%` max error in clay** (`7.93%` sand, `8.05%` gravel) vs direct `fee_force()`.
- **`cutting_vector` normal flip (`bucket_soil.py:44-46`):** Fixed CCW normal `[-u[1], u[0]]` works on Lab 24 inward dig (`n_ccw · blade ∈ [-1.000, -0.896]`), but reverses to point **UP (+5,000 N into the blade)** on outward travel `u = (+1, 0)`.
- **Cycle contact anomalies:** Lab 24 dig rake `α` reaches **`115.0°`** (silently clipped to `90°`); ZOH-held `tau_ext` injects **`+99.92 kW` active power** if tip velocity reverses mid-hold; repeated passes at a fixed submerged pose fill to `1.117 t` (`1.27 m³` cap, no terrain depletion); `dig_forces()` L69 still uses unprojected `V += w d |v| dt` (diverging from `SoilContact.step()` L150).

### 4.5 Defaults Audit, Full Clay Cycle Comparison, Viewer Regression & Pytest
**Command:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_defaults_and_cycle_audit.py`
- **Defaults audit:** `strict_geometry`, `elastic_gradient`, and `relief_cap` are all **OFF (`False`/unset)** by default in `F.params()`, `C.setup()`, `flex8dof_cycle.run_cycle()`, and `FlexBoomEnv`. `j1_cycle_env.CycleEnv` enables `elastic_gradient=True` (L30) but leaves `strict_geometry` OFF during `step()`. `aligned_pins` is ON by default (`p.get("aligned_pins", True)` in `flex8dof_pins.py:139`).
- **Full Lab 24 clay cycle (`strict_geometry=True` passes on all samples):**
  - `elastic_gradient=False`: `E_drive = 508.75 kJ`, `E_neg = 269.39 kJ`, `E_loss = 3.72 kJ`, `soil = 1381.5 kg`, peak `|p| = [154.20, 140.25, 102.75, 237.69] bar`, peak `A = 416.9 kN`.
  - `elastic_gradient=True`: `E_drive = 508.44 kJ` (`-0.316 kJ`), `E_neg = 269.12 kJ`, `E_loss = 3.72 kJ`, `soil = 1381.4 kg`, peak `|p| = [154.10, 140.08, 102.67, 237.69] bar`, peak `A = 416.6 kN`.
- **Viewer regression (AST verification):** `tools/animate_cycle_2d.py` does **not** import `math` (`imports 'math': False`), yet references `math.degrees(q[i, 0])` at **line 57** — guaranteed `NameError` at runtime!
- **Mechanical pytest subset:** `.venv/bin/python -m pytest -q tests/test_flex8dof_dyn.py tests/test_flex8dof_forces.py tests/test_flex8dof_pins.py tests/test_j1_mechanics.py tests/test_j1_balance.py tests/test_j1_energy_audit.py tests/test_j1_mounts.py tests/test_l25_pins_soil.py` → **`31 passed in 172.18s`** (note: existing tests miss `elastic_gradient` pin moments, `run_cycle` step-end moments, `animate_cycle_2d.main()`, and sticky-clay `ca = c`).

---

## 5. Verification of Codex Commits (`38d7373..70163d6`) vs `docs/j1_resolution.md` (MECH-01..12)

| ID | `j1_resolution.md` Claim | Independent Audit Verdict | Detailed Discrepancy / Evidence (SHA `70163d6`) |
|---|---|---|---|
| **MECH-01** | Open | **Confirmed Open (P0)** | Design A (`2.970 m` arm) & mid-stroke `L3/L4_closed` remain incompatible with SP002026 (`L = 2.576 m`, `+312.2%`). |
| **MECH-02** | Open | **Confirmed Open (P0)** | Toggle `+29.29°`, branch flip `+51.1°..+51.2°`, over-stroke `-145°`; permissive default still allows crossing toggle silently. |
| **MECH-03** | Open | **Confirmed Open (P1)** | `rl/j1_rank.csv` rank 4/6 verified; regularized fit misses held-out `F` by `-591 mm`. |
| **MECH-04** | **Verified** | **Overclaimed → Partial (P1)** | Energy drift `< 0.001 J` holds ONLY on opt-in release fixtures. `elastic_gradient` is OFF by default in core/cycles/MATLAB; `step=1e-6` has table-knot (`0.24%`), nested-FD (`2.68 N·m`), stroke-clamp (`4.66%`) errors; breaks `pin_forces()` moments (**W01-04, W01-06**). |
| **MECH-05** | Partial | **Confirmed Partial (P1)** | `aligned_pins` closes `grad=False` same-pose 3D moments (`≤0.011 N·m`), but `grad=True` leaks up to `2,040 N·m` and `run_cycle` ZOH `tau_ext` leaks up to `750 N·m`; MATLAB `pin_forces.m` not updated (**W01-04, W01-05, W01-09**). |
| **MECH-06** | **Verified** | **Refuted — Regression (P2)** | `pose()` agrees with `j1_movie.aligned()`, BUT commit `374c703` deleted `import math` in `tools/animate_cycle_2d.py` while leaving `math.degrees()` on L57 (`NameError` crash in `main()`) (**W01-11**). |
| **MECH-07** | Partial | **Confirmed Partial (P1)** | `j1_mounts.m` only checks static 12-node CSV. `Excavator_Init_Params.m` still wrong on strokes & swing; `dx300_set_pins.m` isotropic `[Ic;Ic;Ic]` adds `+5,628 kg·m²` swing inertia; `matlab/flex8dof/` drifted (**W01-09**). |
| **MECH-08** | Partial | **Confirmed Partial → Root Cause Found (P0)** | `cutting_vector` orthogonal basis fails on outward motion; `fee_table` has `14.1%` rounding error; **P0 root cause proven:** `soil.py:82` omits tangential adhesion `A_f`, causing negative `Na` paradox and crash at `ca = c` (**W01-03, W01-10**). |
| **MECH-09** | Partial | **Confirmed Partial (P1)** | Only `LCA_STROKE_M` separated; `1,080 kg` cylinders omitted, CoMs/inertias/foot/bucket mass remain mixed/estimated, TIP-1 omitted (**W01-08**). |
| **MECH-10** | **Verified** | **Overclaimed → Partial (P1)** | Linear resultant `R_A + F_B1 = R[0]` closes (`1e-11 N`), but moment balance leaks under `grad=True` and `run_cycle` ZOH holds; `soil_tip_force` silently drops couples; MATLAB `forces.m` not updated (**W01-04, W01-05, W01-12**). |
| **MECH-11** | Partial | **Confirmed Partial (P0)** | `strict_geometry` is OFF by default in all runtime loops (`run_move`, `run_cycle`, `CycleEnv.step()`); no dynamic mechanical end-stop law (**W01-02**). |
| **MECH-12** | Open | **Confirmed Open (P1)** | LC-5 academic case isolated (`C = 4.042 m` vs `7.305 m`, `-44.7%`), confirming unverified datum/transcription (**W01-07**). |

---

## 6. Findings Register

### W01-01 — Mixed-Generation Geometry & Incompatible Pin/Stroke Envelope (MECH-01)
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:18-68`, `dx300sim/flex8dof_pins.py:28-33`, `dx300sim/dx300_params.py:10-32`, `rl/23_working_range.py:21`
- **Description:** The model combines DX300LCA link lengths (`6.245 / 3.100 m`) and cylinder bores/strokes with LC-5 foot `(0.120, 1.850) m` and boom closed length (`2.010 m` vs `2.000 m` in L23), MathWorks Design A arm/bucket pins (`|B3-C4| = 2.970452 m`), and arbitrary mid-stroke assumptions for `L3_closed = 2.984135 m` and `L4_closed = 1.664794 m`.
- **Evidence:** **E1** (`docs/j1_parameters.csv:6-11,43-46`), **E3** (`ws01_kinematics_geometry.py`: `A=10.985 m [+2.24%]`, `B=10.827 m [+2.62%]`, `C=7.629 m [+3.38%]`, `L=2.576 m [+312.2%]`), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_kinematics_geometry.py`
- **Consequences:** All moment arms, cylinder pressures, pin loads, and digging envelopes carry unquantified systematic bias; folded poses (`L < 2.58 m`) are unreachable on the connected stroke branch.
- **Recommended Fix:** Acquire measured DX300LCA (serial 5001+) pin coordinates (`A1..D2, E1`), exact cylinder closed lengths, and foot `(r0, z0)` from quarry survey/CAD; unify `Lclosed` across L23 and `flex8dof.py`.
- **Acceptance Criteria:** Measured 12-pin ledger reproduces all 6 SP002026 p.13 envelope dimensions (`A, B, C, F, G, L`) within `≤2%` (and `|ΔL| ≤ 0.10 m`) on the connected monotone stroke branch without fitting.
- **Dependencies:** Field/CAD survey (external) | **Responsible Agent:** Researcher / Mechanical Lead.

### W01-02 — Bucket Four-Bar Toggle, Branch Flip, Over-Stroke & Permissive Defaults (MECH-02, MECH-11)
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:27,73-80,120-160,170-183`, `dx300sim/j1_cycle_env.py:30,68`
- **Description:** On Design A pins, the bucket four-bar hits toggle (`a4 = 0`) at `q4 = +29.2859°`, flips branches discontinuously between `+51.10°` and `+51.20°` (`ΔL = 53 mm`, `a4: +20.37 → +62.50 m/rad`), and exceeds stroke at `q4 = -76.87°` (`+238 mm` over at `-145°`), while the arm exceeds stroke at `q3 = -129.92°` (`+254 mm` over at `-160°`). Yet `strict_geometry` defaults to `False` across `F.params()`, `C.setup()`, `run_cycle()`, `FlexBoomEnv`, and `CycleEnv.step()`, silently returning reversed-sign lever arms (`a4 = +0.361 m/rad` at `+35°`) and clamped oil volumes with no mechanical end-stop law.
- **Evidence:** **E3** (`ws01_kinematics_geometry.py`, `ws01_defaults_and_cycle_audit.py`), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python -c "import math; from dx300sim import flex8dof as F; p=F.params(); print(F.cyl_tab(2, math.radians(35), p))"` → returns `(1.8862, +0.3605)` without error.
- **Consequences:** RL policies or disturbed trajectories can cross bucket toggle or travel past cylinder stops with inverted actuator sign and silently clamped stiffness, producing non-physical policies and invalid loads.
- **Recommended Fix:** Enable `strict_geometry=True` by default for all new J1 runs (`j1_cycle_env.py`, `flex8dof_cycle.py`); implement a smooth, passive unilateral end-stop contact torque (spring-damper cushion) at physical stroke limits `x = 0, S` and guard the four-bar branch via signed cross-product orientation rather than nearest-to-`E1` Euclidean distance.
- **Acceptance Criteria:** Any trajectory approaching toggle or stroke stop encounters a dissipative cushion or raises `ValueError` in strict mode; zero sign-flips or branch jumps across `[-180°, +90°]` tests.
- **Dependencies:** W01-01 (true stop angles) | **Responsible Agent:** Multibody / Simulation Engineer.

### W01-03 — Omitted Tangential Blade Adhesion Force `A_f` in FEE Soil Cutting Law (MECH-08 / CHK-1)
- **Severity:** `P0` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/soil.py:51-82` (esp. L54, L76, L82), `dx300sim/bucket_soil.py:89-99,154-156`
- **Description:** `n_factors()` implements McKyes's normal-plus-friction reaction factor `Na = (1 - cot α cot(β+φ))/D`, which excludes the tangential blade adhesion force `A_f = c_a w d / sin α`. However, `fee_force()` L82 and `SoilContact.step()` L156 compute `H = P sin(α+δ)` and `V = P cos(α+δ)` **without adding `+A_f cos α = +c_a w d cot α` to `H` and `-A_f sin α = -c_a w d` to `V`**. At shallow rake `α = 10°`, increasing clay adhesion `c_a` from `0` to `15 kPa` drops `P` by **−47.0%** (`11.75 → 6.23 kN`), and physical sticky clay (`c_a = c = 30 kPa`) makes `P < 0`, crashing `fee_force()` with `ValueError`.
- **Evidence:** **E2** (`McKyes 1985` Ch. 4 wedge equilibrium), **E3** (SymPy proof: `Na sin(α+δ) + cot α = cos δ / (D sin α) = +4.6537 > 0`; `ws01_soil_adversarial.py`), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python -c "from dx300sim import soil as S; s=S.Soil('sticky',1800,30e3,20,13,30e3); print(S.fee_force(0.2,10,s))"` → raises `ValueError: No admissible nonnegative cutting force`.
- **Consequences:** Underestimates cohesive soil cutting drag (by `c_a w d cot α`, e.g., `2.3–4.0 kN` at moderate rakes and >`10 kN` at shallow rakes), inverts adhesion sensitivity at shallow rakes, and crashes on realistic sticky clays (`c_a → c`).
- **Recommended Fix:** In `soil.py:fee_force()`, retain `P_n` (normal+friction force, requiring `P_n ≥ 0` on admissible wedges) and compute total blade forces `H = P_n sin(α+δ) + c_a w d cot α`, `V = P_n cos(α+δ) - c_a w d`, `P_total = hypot(H, V)` (minimizing `H` or `P_n` per McKyes 1985 primary text), and propagate both `H` and `V` (not scalar `P`) through `bucket_soil.py`.
- **Acceptance Criteria:** `∂H/∂c_a > 0` strictly for all `α ∈ (0°, 90°]`, `d > 0`, `c_a ∈ [0, c]`; no `ValueError` for `c_a = c`; verified against McKyes (1985) worked numerical examples.
- **Dependencies:** Primary McKyes (1985) equation verification | **Responsible Agent:** Terramechanics / Soil Engineer.

### W01-04 — Newton-Euler Pitching Moment Leak in `F.forces()` / `P.pin_forces()` with `elastic_gradient=True` (MECH-05, MECH-10)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:259-266,296-306`, `dx300sim/flex8dof_pins.py:137-155`
- **Description:** When `p['elastic_gradient'] = True`, `F.dyn()` drives the links with generalized torque `tau_link = s - stiffness_gradient(q, th, p)`, whereas `F.forces()` L301 computes cylinder forces `F = s[1:] / arms` using unadjusted `s`. Consequently, `pin_forces()` satisfies linear force balance (`≤ 9e-11 N`) while violating pitching moment equilibrium on boom, arm, and bucket by exactly `(grad[1]-grad[2], grad[2]-grad[3], grad[3])`.
- **Evidence:** **E3** (`ws01_pin_newton_euler.py` Cases 3, 4b, 5c: `[-2039.74, -27.24, +355.35] N·m` at 75% relief vs predicted `[-2039.73, -27.25, +355.34] N·m`; `[530.68, 250.07, 91.83] N·m` at step start in clay dig), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_pin_newton_euler.py`
- **Consequences:** Cylinder forces, pressures, and pin reactions reported during `elastic_gradient=True` simulations (including L27 `CycleEnv`) are dynamically inconsistent with link accelerations by up to multi-kN·m moments.
- **Recommended Fix:** Either (a) reformulate oil compliance in **cylinder-displacement coordinates** `U_cyl = ½ k_oil(x)(x_act - L(q))²` so `-∂U/∂q = F_cyl a(q)` guarantees exact energy conservation AND exact pin moment closure simultaneously, or (b) subtract `stiffness_gradient` from link-side joint torque when computing `F` in `F.forces()` (explicitly documenting the joint-space surrogate gap between link-side and actuator-side force).
- **Acceptance Criteria:** Independent 3-DOF Newton-Euler test checks `|ΣF - m(a-g)| < 1e-6 N` AND `|ΣM_com - (Ic φ̈ + Ic cos φ sin φ q̇₁²)| < 1 N·m` on all 3 links with `elastic_gradient=True`.
- **Dependencies:** W01-06 | **Responsible Agent:** Multibody Dynamics Engineer.

### W01-05 — Frozen `tau_ext` vs `F_tip_ext` Over 50 ms Holds Leaks Pin Moments and Violates Passivity (MECH-05, MECH-08)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof_cycle.py:164-177`, `dx300sim/j1_cycle_env.py:86-88`, `dx300sim/flex8dof.py:264-265`
- **Description:** During digging, `run_cycle` computes `p['tau_ext'] = J(q(t0))ᵀ F_tip(t0)` and `p['F_tip_ext'] = F_tip(t0)` once per `50 ms` control step and holds both fixed while `q(t)` evolves inside `solve_ivp`. At `t > t0`, `J(q(t0))ᵀ F_tip(t0) ≠ J(q(t))ᵀ F_tip(t0)`, creating step-end moment balance residuals up to **`750.10 N·m` (bucket), `544.15 N·m` (arm), `350.54 N·m` (boom)**. Furthermore, holding `tau_ext` constant can inject active energy (`+99.92 kW` in adversarial reversal) if velocity reverses mid-hold.
- **Evidence:** **E3** (`ws01_pin_newton_euler.py` Case 5b; `ws01_soil_adversarial.py` Section 5), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_pin_newton_euler.py`
- **Consequences:** Post-processed pin loads at fine output samples (`0.01 s`) do not satisfy link moment equilibrium during dig, and ZOH soil force can non-physically push the bucket during transient rebounds.
- **Recommended Fix:** In `F.dyn()`, when `p['F_tip_ext']` is present, compute `tau_ext(q) = [0, tip_jacobian(q, p)ᵀ F_tip_ext]` continuously inside the ODE RHS (or evaluate a continuous smooth contact law `F_tip(q, q̇)` inside `dyn` to enforce passivity `F_tip · v ≤ 0` at every solver substep).
- **Acceptance Criteria:** Step-end Newton-Euler moment residuals during `run_cycle` clay dig drop from `750 N·m` to `< 1 N·m`; soil power `F_tip · v ≤ 0` at every substep.
- **Dependencies:** W01-04 | **Responsible Agent:** Multibody / Simulation Engineer.

### W01-06 — `elastic_gradient` Opt-In Default & Numerical Artifacts in `stiffness_gradient()` (MECH-04)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:246-263`, `dx300sim/flex8dof_ctrl.py:54-60`, `dx300sim/flex8dof_cycle.py:130-185`, `matlab/flex8dof/dyn_flex.m:16-25`
- **Description:** (1) `elastic_gradient` defaults to `False` in `F.params()`, `C.setup()`, `run_cycle()`, `FlexBoomEnv`, and `dyn_flex.m` (only enabled in `CycleEnv`), leaving the standard plant non-conservative (`>1 J` energy drift in `0.2–0.5 s` free release). (2) Python `stiffness_gradient()` uses `step=1e-6` on piecewise-linear `0.05°` (`8.73e-4 rad`) lookup tables and nested `e=1e-6` FD (whereas MATLAB `dyn_flex.m:20` widened to `e=1e-5`), producing `0.24%` knot-crossing jitter, `+2.68 N·m` nested-FD error at `q4=25°`, `4.655%` (`-36.87 N·m`) error at stroke-clamp kinks, and `-200,414 N·m` blowup near bucket toggle (`q4=29°`).
- **Evidence:** **E3** (`ws01_dynamics_energy_gradient.py` Section 2; `ws01_defaults_and_cycle_audit.py`), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_dynamics_energy_gradient.py`
- **Consequences:** Non-conservative dynamics remain the default for B1/L24/L25/MATLAB workflows; stiff Radau Jacobian evaluations see piecewise-constant discontinuous `dK/dq` across every `0.05°` knot.
- **Recommended Fix:** Compute `dK/dq` analytically (exact chain rule on `L(q)`, `a(q)`, `da/dq` via smooth cubic-spline or closed-form four-bar derivatives), align Python and MATLAB, and promote `elastic_gradient=True` (or cylinder-space compliance per W01-04) as the default for new J1/L27+ baselines while versioning legacy benchmarks explicitly.
- **Acceptance Criteria:** Smooth `C¹` `dK/dq` agrees with exact complex-step/fine FD to `< 1e-4` relative across interior domain with zero knot jumps; Python and MATLAB match to `< 1e-6` relative.
- **Dependencies:** W01-04 | **Responsible Agent:** Multibody Dynamics Engineer.

### W01-07 — Rank-Deficient L23 Calibration & Unverified LC-5 Academic Datum (MECH-03, MECH-12)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `tools/j1_calibrate.py:49-65`, `tools/j1_inverse.py:59-78`, `configs/j1_inverse.json:1-11`, `rl/j1_rank.csv`, `rl/j1_inverse.csv`
- **Description:** Fitting 6 geometric parameters (`boom/arm/bucket_closed, lip, r0, z0`) to 4 envelope dimensions (`A, C, G, L`) yields a data Jacobian of rank **4 of 6** (`s4 = s5 = 0.0` in `rl/j1_rank.csv`), so the optimum is non-unique and relies on Tikhonov regularization; even the regularized fit misses held-out digging height `F` by **`-591 mm` (`9.719 m` vs `10.310 m`, `-5.73%`)**. Separately, the isolated LC-5 academic case (`Shahna et al. 2026` in `configs/j1_inverse.json`) yields `C = 4.042 m` vs `7.305 m` LC-5 brochure (`-44.7%`), proving its boom lower limit `-8°` / datum transcription is unverified.
- **Evidence:** **E1** (`j1_parameters.csv:39`), **E3** (`rl/j1_rank.csv`, `rl/j1_inverse.csv`), **E4**.
- **Repro:** Inspect `rl/j1_rank.csv` and `rl/j1_inverse.csv` lines 14–25.
- **Consequences:** Envelope fitting cannot identify missing DX300LCA pins or closed lengths; LC-5 academic data cannot be transferred without source verification.
- **Recommended Fix:** Do not use envelope optimization to infer plant parameters; keep `j1_calibrate.py` strictly as a negative-identifiability diagnostic until hardware measurements (W01-01) arrive.
- **Acceptance Criteria:** Calibration script remains locked out of plant updates; physical parameters traced solely to measured hardware/CAD ledger.
- **Dependencies:** W01-01 | **Responsible Agent:** Researcher / Systems Verification.

### W01-08 — Unverified Mass/Inertia Distribution, Omitted 1,080 kg Cylinders, Fixed Payload CoM & Omitted Tipping (MECH-09, TIP-1)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof.py:24,30-31`, `dx300sim/flex8dof_ctrl.py:54-60,187-192`, `dx300sim/dx300_params.py:23,33`
- **Description:** (1) `1,080 kg` of hydraulic cylinder assemblies (`2×260 + 340 + 220 kg`, SP002026 p.14) are completely omitted from `M(q)` and `G(q)` (**−19.3%** of the `5,580 kg` bare front+cylinders). (2) Link inertias use 1D slender-rod `m L² / 12` about unverified on-axis `lc = [2.90, 1.30, 0.70] m`, ignoring boom curvature and box-section depth. (3) `with_payload()` adds up to `2,286 kg` at fixed `lc3 = 0.70 m` and scales `Ic3` by `3.04×` (`303.1 → 921.7 kg·m²`) using the same `L3²/12` rod formula regardless of fill geometry. (4) `I1 = 60,000 kg·m²` is an unverified placeholder. (5) Base is rigidly fixed (TIP-1 omitted): at max ground reach `B` with `2,286 kg` payload, overturning moment about a `1.30 m` side track edge is `385.1 kN·m` vs estimated restoring moment `485.6 kN·m` (**SF ≈ 1.26**), and dynamic deceleration/digging loads are never checked against tipping limits.
- **Evidence:** **E1** (`j1_parameters.csv:52-54`), **E3** (`ws01_dynamics_energy_gradient.py` Section 3), **E4**, **E5**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_dynamics_energy_gradient.py`
- **Consequences:** Static gravity torques, boom/swing natural frequencies, dynamic inertial forces, and safety margins (especially near reach limits or high-deceleration stops) carry unverified systematic errors.
- **Recommended Fix:** Build a reconciled mass/CoM/inertia ledger accounting for cylinders (barrel on parent link, rod on child link), realistic curved-boom/bucket CoMs, fill-dependent payload CoM/inertia, and add a static/dynamic ground-reaction / tipping-margin monitor (`M_overturn / M_restore` over front and side tipping lines) to `flex8dof_pins` / cycle reports.
- **Acceptance Criteria:** Total front mass matches SP002026 p.14 (`5,580 kg` + verified bucket/coupler); tipping stability factor reported for every simulated cycle and compared against ISO 10567 lift-capacity chart.
- **Dependencies:** W01-01 | **Responsible Agent:** Mechanical / Structural Engineer.

### W01-09 — Python vs MATLAB/Simscape Parity Drift in Geometry, Inertia, Strokes & Pin Loads (MECH-07)
- **Severity:** `P1` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m:51,74,97,117-118`, `dx300_set_pins.m:11,51`, `matlab/flex8dof/dx300_params.m`, `kvec.m`, `forces.m`, `pin_forces.m`, `static_pins_ext.m`, `dyn_flex.m:20`
- **Description:** Multiple unpatched divergences break Python↔MATLAB/Simscape parity:
  1. `Excavator_Init_Params.m`: `boomStroke=1450` (vs LCA `1440`), `stickStroke=1500` (vs `1755`, `-255 mm`), `bucketStroke=1000` (vs `1150`, `-150 mm`), `swingGearRatio=270` (vs `129.29`, `+108.8%`), `swingDisplacement=180` (vs `194.5 cc/rev`, `-7.5%`).
  2. `dx300_set_pins.m:51` sets isotropic inertia `momentsOfInertia = [Ic; Ic; Ic]` instead of slender-rod `[0; Ic; Ic]` (adding **`+5,628.4 kg·m²` = `+2.65%` of `M[0,0]`** fictitious swing inertia at `lift_swing`) and defaults to `DX300 v3` pins (`|C2-E1|` stretched `+129.2 mm` vs Design A).
  3. `matlab/flex8dof/` missed Codex's Python fixes: `dx300_params.m` lacks `relief`/`relief_swing`/`sat`; `kvec.m` lacks `strict_geometry`; `forces.m` lacks `soil_tip_force` and zero-leverage guard; `pin_forces.m` still uses legacy Design A `pin_positions` (not `aligned_pins`) with no soil or singularity guard; `static_pins_ext.m` mixes Design-A `point_jac` (`2.970 m` arm) with `Gvec` (`3.100 m` arm); `dyn_flex.m` uses `e=1e-5` vs Python `step=1e-6`.
- **Evidence:** **E3** (`ws01_kinematics_geometry.py`, `ws01_dynamics_energy_gradient.py`), **E4**.
- **Repro:** Direct inspection of cited MATLAB lines and `ws01_dynamics_energy_gradient.py`.
- **Consequences:** Loaded Simscape cross-checks (3D-4) and MATLAB `flex8dof` force/pin scripts cannot serve as an independent verification oracle for Python while parameters, inertia tensors, and pin kinematics differ.
- **Recommended Fix:** Synchronize `Excavator_Init_Params.m` strokes/swing drive with LCA specs; set axial inertia to ~0 (or match full 3D inertia tensor in both Python and Simscape) in `dx300_set_pins.m`; port `aligned_pins`, `soil_tip_force`, `strict_geometry`, `relief` defaults, and matching gradient stencil to `matlab/flex8dof/`.
- **Acceptance Criteria:** Automated Python↔MATLAB parity test verifies `M, G, h, kvec, dyn_flex, forces, pin_forces` and loaded 3D Simscape swing+dig trajectories agree within `< 1e-4` relative (pure mechanics) and `< 1%` (Simscape replay).
- **Dependencies:** W01-01, W01-04, W01-06 | **Responsible Agent:** Simscape / MATLAB Parity Engineer.

### W01-10 — Bucket-Soil Contact Discretization, Outward Normal Flip & Model Gaps (MECH-08)
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/bucket_soil.py:44-46,68-72,125-134,148-156`
- **Description:** (1) `SoilContact.fee()` rounds `alpha` to the nearest integer degree (`int(round(alpha - 10))`), causing up to **`14.10%` error in clay** (`7.93%` sand, `8.05%` gravel) vs direct `fee_force()`. (2) `cutting_vector(u, drag, normal)` rotates `u` by fixed `+90°` CCW (`[-u[1], u[0]]`), ignoring blade vector `bl`, so outward travel (`u = [+1, 0]`) flips the normal cutting force UP into the blade interior. (3) `dig_forces()` L69 still integrates `V += w d |v| dt` (unprojected, inconsistent with `SoilContact.step()` L150). (4) Lab 24 dig rake `alpha` reaches **`115.0°`** (silently clipped to `90°`), and no terrain surface depletion exists (repeated passes fill to `1.27 m³` at a stationary submerged pose).
- **Evidence:** **E3** (`ws01_soil_adversarial.py` Sections 3–5), **E4**.
- **Repro:** `PYTHONPATH=. .venv/bin/python .../scratch/ws01_soil_adversarial.py`
- **Consequences:** Up to `14%` step-discontinuous force errors in closed-loop dig, wrong normal force sign during outward/backdrag motions, and unbounded soil pickup on repeated passes.
- **Recommended Fix:** Replace nearest-degree lookup with 2D bilinear interpolation (or direct vectorized evaluation) in `(alpha, d)` (`< 0.1%` error); orient cutting normal from blade geometry `n = -(bl - (bl·u)u) / ||...||`; align `dig_forces()` fill projection with `SoilContact.step()`; track a 1D terrain height profile `z_terrain(r)` to prevent double-sweeping removed soil; log rake clipping events (`alpha > 90°`).
- **Acceptance Criteria:** `fee_table` vs `fee_force` max relative error `< 0.1%` across `[10°, 90°] × [0.01, 1.0] m`; normal vector points away from blade floor for both inward and outward travel; repeated pass over excavated trench yields `ΔV = 0`.
- **Dependencies:** W01-03 | **Responsible Agent:** Terramechanics / Simulation Engineer.

### W01-11 — Regression Crash (`NameError: math`) in `tools/animate_cycle_2d.py` (MECH-06)
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `tools/animate_cycle_2d.py:7,57`
- **Description:** Commit `374c703` removed `import math` from line 7 of `tools/animate_cycle_2d.py` while keeping `math.degrees(q[i, 0])` on line 57. `tests/test_j1_mechanics.py` only tested `pose(q)`, so `main()` crashes with `NameError: name 'math' is not defined` despite `docs/j1_resolution.md` marking MECH-06 "Verified".
- **Evidence:** **E3** (`ws01_defaults_and_cycle_audit.py` AST check: `imports 'math': False; references at [57]`), **E4** (`git show 374c703 -- tools/animate_cycle_2d.py`).
- **Repro:** `PYTHONPATH=. .venv/bin/python -c "import ast; from pathlib import Path; ..."` or running `python3 tools/animate_cycle_2d.py sand_stiffdig`.
- **Consequences:** 2D animation viewer fails immediately on frame 1 when invoked.
- **Recommended Fix:** Restore `import math` (or use `np.degrees`) and add a 1-frame smoke test of `animate_cycle_2d` rendering in `tests/test_j1_mechanics.py`.
- **Acceptance Criteria:** `tools/animate_cycle_2d.py` executes cleanly without `NameError` and passes `ruff check`.
- **Dependencies:** None | **Responsible Agent:** Software / Tooling Engineer.

### W01-12 — Synthetic `aligned_pins` Distortion & Silent Couple Discard in `soil_tip_force()` (MECH-05, MECH-10)
- **Severity:** `P2` | **SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Location:** `dx300sim/flex8dof_pins.py:92-128`
- **Description:** (1) `aligned_pins()` reconciles `L2 = 3.100 m` with Design A cylinder lengths by anchoring `C1` to `B3` and `C2, C3, E1` to `C4`, which artificially stretches arm pin spacing `|C1-C2|` by `+126.901 mm` (`1.1315 m` vs `1.0046 m`) and `|B3-C2|` by `+32.519 mm`; this guarantees internal moment closure on the surrogate, NOT physical DX300LCA pin accuracy. (2) `soil_tip_force()` L99 recovers `F_tip` via `lstsq(J.T, tau_ext[1:4])` when `F_tip_ext` is absent, silently discarding any out-of-column-space residual (e.g., an applied external couple or force not acting at the tip).
- **Evidence:** **E3** (`ws01_kinematics_geometry.py` Section 2), **E4**.
- **Repro:** Pass `tau_ext = [0, 0, 0, 1000.0]` (pure bucket couple) without `F_tip_ext` to `P.soil_tip_force()` → silently returns a least-squares tip force whose `Jᵀ F ≠ tau_ext`.
- **Consequences:** External couples or non-tip loads silently corrupt main-pin reactions; `aligned_pins` could be mistaken for a physically validated pin set.
- **Recommended Fix:** Validate `||Jᵀ F - tau_ext[1:4]|| < tol` inside `soil_tip_force()` (raising `ValueError` if non-tip couples are present without explicit handling), and label `aligned_pins` outputs explicitly as `ESTIMATED_SYNTHETIC` until replaced by W01-01 hardware pins.
- **Acceptance Criteria:** `soil_tip_force()` raises `ValueError` on pure external couple `tau_ext = [0, 0, 0, 1000]`; residual check tested in `tests/test_flex8dof_pins.py`.
- **Dependencies:** W01-01 | **Responsible Agent:** Multibody Dynamics Engineer.

---

## 7. Prioritized Correction Recommendations

1. **Immediate Software/Physics Fixes (Zero External Hardware Blockers — Do Before Freezing L27/L28):**
   - **Fix W01-03 (P0):** Restore tangential blade adhesion `A_f = c_a w d / sin α` in `dx300sim/soil.py:82` (`H = P_n sin(α+δ) + c_a w d cot α`, `V = P_n cos(α+δ) - c_a w d`) and propagate `(H, V)` into `dx300sim/bucket_soil.py` with bilinear interpolation and blade-oriented normal (**W01-10**).
   - **Fix W01-04 & W01-06 (P1):** Unify oil compliance in cylinder-displacement coordinates `U_cyl = ½ k_oil(x)(x_act - L(q))²` (or analytical `C¹` `dK/dq` consistently reflected in `F.forces()`), eliminating both the `2,040 N·m` Newton-Euler moment leak and the `step=1e-6` piecewise-linear table/nested-FD gradient artifacts.
   - **Fix W01-05 (P1):** Evaluate `tau_ext = [0, J(q)ᵀ F_tip]` continuously inside `F.dyn()` (instead of freezing `J(q(t0))ᵀ F_tip(t0)` for 50 ms), closing the `750 N·m` step-end pin moment leak and preventing ZOH energy injection on velocity reversal.
   - **Fix W01-02 (P0):** Make `strict_geometry=True` the default in J1/L27 environments, add passive unilateral mechanical end-stops at `x = 0, S`, and replace nearest-to-`E1` four-bar branch selection with a signed cross-product orientation invariant.
   - **Fix W01-11 (P2) & W01-12 (P2):** Restore `import math` in `tools/animate_cycle_2d.py` and add a column-space residual guard in `flex8dof_pins.soil_tip_force()`.
2. **Parity & Structural Completeness (Short-Term Engineering):**
   - **Fix W01-09 (P1):** Synchronize `Excavator_Init_Params.m` (strokes `1440/1755/1150 mm`, swing `ig=1280/9.9`, `Dm=194.5 cc`), fix `dx300_set_pins.m` axial inertia (`[0; Ic; Ic]` or matched 3D tensors), and port `aligned_pins`, `soil_tip_force`, `strict_geometry`, and `relief` defaults into `matlab/flex8dof/`.
   - **Mitigate W01-08 (P1):** Add a reconciled mass/CoM ledger incorporating the `1,080 kg` cylinder assemblies from SP002026 p.14, fill-dependent bucket payload CoM/inertia, and an ISO 10567 tipping-margin monitor (TIP-1).
3. **Hardware Measurement Gate (Required for Physical Validation):**
   - **Close W01-01 (P0) & W01-07 (P1):** Acquire field/CAD measurements of the target DX300LCA (serial 5001+) machine: machine plate/attachment IDs, boom foot `(r0, z0)`, all 12 pin coordinates (`A1..D2, E1`), exact cylinder closed lengths and physical end-stops, plus weighing/CoM verification and synchronized bilateral pressure/pose/soil validation trials. Until this gate is passed, freeze and label all J1/L27 results explicitly as **estimated-geometry digital-twin benchmarks**, not physically validated DX300LCA predictions.
