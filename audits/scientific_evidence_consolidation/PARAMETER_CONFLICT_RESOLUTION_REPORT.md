# Parameter Conflict Resolution Report (`C01–C22`) — WP01

**Chief Scientific Evidence & Research Integrity Audit · Target Machine:** Doosan DX300LCA (S/N 5001+)  
**Reconciled Against:** All 34 Google Drive `R01–R22` documents, `verify/round-03` (`88c6291`), `codex/j1-corrections` (`92a2186`), and Round 4 `feat/round-04-closure` (`d1a8b22`).  
**Companion Databases:** [MASTER_PARAMETER_EVIDENCE_DATABASE.csv](MASTER_PARAMETER_EVIDENCE_DATABASE.csv) · [OEM_SPECIFICATION_VERIFICATION_MATRIX.csv](OEM_SPECIFICATION_VERIFICATION_MATRIX.csv)

---

## 1. Classification Summary Across All 22 Conflicts

- **OEM verified (`4`):** `C01`, `C10`, `C12`, `C17` (verified in primary Doosan DX300LCA documentation; physical machine confirmation still required where noted).
- **Mathematically derived (`1`):** `C09` (ISO digging force → fitted `L3 = 1.802 m`).
- **Provisional (`5`):** `C05`, `C07`, `C11`, `C14`, `C18`.
- **Contradicted (`9`):** `C02`, `C03`, `C06`, `C13`, `C15`, `C16`, `C20`, `C21`, `C22`.
- **Unresolved (`3`):** `C04`, `C08`, `C19` (evidence strictly insufficient; **no forced resolution**).
- **Experimentally verified (`0`):** Zero conflicts have physical DX300LCA field confirmation (`T5/T6 = NONE`).

---

## 2. Individual Resolution Dossiers (`C01` – `C22`)

### C01 — Engine Rated Power (`146` vs `147` vs `151 kW` / `200 PS`)
- **Competing Values & Units:** `147.0 kW` net (SAE J1349 @ `1900 rpm`); `200 PS = 147.09975 kW` (`200 × 0.73549875`); `146 kW` net & `151 kW` gross (`Comreivic` PDF lead).
- **Primary Sources & Pages:** `DX300LCA_low.pdf` pp. 1, 12 (`SHA256: 8c6a999f`); `SP002026` p. 17 (`SHA256: affdc8d0`) vs inaccessible Comreivic `DX300LCA_EN.pdf` (`R03 Supp.`).
- **Machine Variant & Date:** DX300LCA 5001+ (`DE08TIS`), OEM brochure/manual.
- **Mathematical Consistency:** `200 PS × 0.73549875 = 147.10 kW` matches `147 kW` net within `0.07%`; `146–151 kW` (`3.4%` spread) reflects SAE J1349 net vs SAE J1995/ISO 14396 gross rating standards.
- **Classification & Evidence Quality:** **OEM verified (`E1`)** for `147.0 kW` net / `200 PS`; Comreivic lead is `E5`.
- **Recommended Baseline / Alternatives / Bounds:** Baseline **`147.0 kW` net** (`optimistic net ceiling`); sensitivity `[146.0, 151.0] kW` (gross minus cooling fan/alternator).
- **Experimental Confirmation:** Engine serial plate + J1939 CAN torque/speed curve (`EXT-4`).
- **Impact (Sim & Pub):** Governs engine lugging onset (`0.000 s` limiting on `dig_1.35` across all brackets). Never mix net and gross ratings in publication tables.

### C02 — Engine Peak Torque (`86` vs `90 kgf·m` @ `1300 rpm`)
- **Competing Values & Units:** `86 kgf·m = 843.3719 N·m` vs `90 kgf·m = 882.5985 N·m` (`+4.65%`).
- **Primary Sources & Pages:** `DX300LCA_low.pdf` p. 12 (`E1`) vs inaccessible Comreivic PDF (`R03 Supp.`, `E5`). WP09 search confirms `DE08TIS` industrial application suffixes span `85–92 kgf·m` (`833–902 N·m`).
- **Machine Variant:** DX300LCA 5001+ (`DE08TIS`).
- **Mathematical Consistency:** At `1300 rpm` (`136.136 rad/s`), `843.37 N·m` gives `114.81 kW` (`14.15%` torque reserve over `738.81 N·m` rated @ `1900 rpm`); `882.60 N·m` gives `120.15 kW` (`19.46%` reserve).
- **Classification:** **Contradicted (`E1` vs `E5`)**.
- **Recommended Baseline / Bounds:** Baseline **`843.37 N·m`**, alternative `882.60 N·m` (`[843.4, 882.6] N·m`).
- **Experimental Confirmation:** Engine nameplate suffix & full-load lug curve (`EXT-4`).
- **Impact:** Affects low-speed lugging/droop threshold during overload (`dig_1.35` stays well below both).

### C03 — Main Pump Displacement (`140` vs `131 cm³/rev`) & Rated Flow (`494 L/min`)
- **Competing Values & Units:** `140 cm³/rev` per section (`532.0 L/min` geometric @ `1900 rpm`) vs `131 cm³/rev` (`497.8 L/min` @ `1900 rpm`) vs `2 × 247 = 494.0 L/min` rated delivery.
- **Primary Sources & Pages:** Kawasaki 2025 Catalogue p. 12 (`SHA256: 8184fb25`, `E1`), `DX300LCA_low.pdf` p. 12 (`E1`) vs unhashed Scribd `07-DX300LCA-Specsheet` p. 7 (`E5`).
- **Mathematical Consistency:** `494 / 532.0 = 0.9286` (plausible combined swashplate stop + volumetric slip); `494 / 497.8 = 0.9924` (**unphysical** full-load volumetric efficiency for an axial-piston pump, proving `131 cc/rev` is an effective/stroke-limited catalog rating, NOT physical geometric displacement).
- **Classification:** **Contradicted (`E1` vs `E5`)**.
- **Recommended Baseline / Bounds:** Hard flow ceiling **`494 L/min` (`2 × 247`)**; displacement sensitivity range **`[131, 140] cm³/rev`** per section (never infer $\eta_v$ from `494/497.8` or `494/532`).
- **Experimental Confirmation:** Pump nameplate suffix + simultaneous rpm/flow/pressure/case-drain test (`EXT-2`).
- **Impact:** Direct impact on `j1_retime` displacement check (`dig_1.35` needs `125.45 cc/rev`, safely inside BOTH `131` and `140 cc/rev`!). See [HYDRAULIC_PUMP_EVIDENCE_REPORT.md](HYDRAULIC_PUMP_EVIDENCE_REPORT.md).

### C04 — Swing Relief Pressure (`269.68` vs `275.0` vs `279.49 bar` / `270–280 bar` Locked)
- **Competing Values & Units:** `275 kgf/cm² = 269.682875 bar` (at `250 L/min` full-flow / cracking in `SP000031 p.12` & Scribd p.10); `275.0 bar` (unconverted legacy `flex8dof.py:48`); `285 kgf/cm² = 279.489525 bar` (`SP001751 p.12` surge discussion); `270–280 bar` (`SP001751 p.26` locked service test); `260 bar` (Simscape default).
- **Mathematical Consistency:** Exact conversion `1 kgf/cm² = 0.980665 bar`; `3.6%` torque spread across `[269.68, 279.49] bar`. Separate valve stages are **unproven**.
- **Classification:** **Unresolved (`E1/E5`)** — do NOT force a single cracking value.
- **Recommended Baseline / Bounds:** Provisional default **`269.683 bar`** (`SWING_FULL_FLOW_TEST_PA`) with mandatory paired sensitivity **`[269.68, 279.49] bar`** (`FIX-2`). Replace Simscape's `260 bar`.
- **Experimental Confirmation:** Locked-swing port pressure-flow & cracking bench test (`EXT-3`).
- **Impact:** High-speed swing (`DC4`) exceeds both `269.68` and `275.0 bar`; Lab 24 nominal swing (`256.5 bar`) stays below both.

### C05 — Swing Overall Gear Ratio (`129.293` vs `133.377` vs Simscape `270.0`)
- **Competing Values & Units:** `1280 / 9.9 = 129.2929` (Python `flex8dof.py:40`); `21.968 × (85/14) = 133.3771` (`R10` L93 tooth hypothesis); `270.0` (Simscape `Excavator_Init_Params.m:117`).
- **Mathematical Consistency:** With `Dm = 194.5 cc/rev` (`SP000031 p.12`) and `Δp = 269.683 bar`, ideal torque is `107.94 kN·m` (`ig = 129.29`), `111.35 kN·m` (`ig = 133.38`), and `208.60 kN·m` (`ig = 270`, `Dm = 180`). Against brochure `10,363 kgf·m = 101.63 kN·m` (`R20` L1), implied mechanical efficiencies are **`94.15%`** (`129.29`), **`91.27%`** (`133.38`), and **`45.09%`** (Simscape `270` — clearly a generic MathWorks default!).
- **Classification:** **Provisional (`E4/E5`)** for `[129.29, 133.38]`; Simscape `270` is **Contradicted**.
- **Recommended Baseline / Bounds:** Keep Python `129.293` until tooth count verified; sensitivity `[129.29, 133.38]` (`+3.16%` torque, `+6.42%` reflected inertia $J_0$); **fix Simscape `270` immediately**. See [SWING_DRIVETRAIN_EVIDENCE_REPORT.md](SWING_DRIVETRAIN_EVIDENCE_REPORT.md).

### C06 — Boom Assembly Mass (`2330` vs `2250 kg`)
- **Competing Values:** `2,330 kg` (`SP002026 p.14`, `E1`) vs `2,250 kg` (`R04`/Scribd lead, `-3.4%`, `E5`) vs `2,335 kg` (`DX300LC-5`).
- **Classification:** **Contradicted (`E1` vs `E5`)**.
- **Recommended Baseline / Bounds:** **`2,330 kg`** (shop manual authority), sensitivity `[2,250, 2,335] kg`. Reject `R04` L15's premature "OEM-confirmed" label for `2,250 kg`.
- **Experimental Confirmation:** Weigh boom with defined hose/piping inclusion (`EXT-5`).

### C07 — Bucket Empty Mass (`1120` vs `1090` vs `1101` vs `1104 kg`)
- **Competing Values:** `1,120 kg` (`DX300LC-5` p. 17 GP `1.27 m³`, currently in `flex8dof.py`); `1,101 kg` (`DX300LC` p. 7); `1,104 kg` (`DX300LC-7` p. 17); `1,090 kg` (inaccessible Comreivic lead).
- **Classification:** **Provisional (`E4`)** — `1,120 kg` is a sibling LC-5 numerical match, NOT verified for LCA (and was falsely tagged `OFFICIAL` in `paper/sec4_system_model.tex`).
- **Recommended Baseline / Bounds:** **`1,120 kg` provisional** with `[1,090, 1,120] kg` (`±2.7%`) sensitivity; scrub `OFFICIAL` label in manuscript.
- **Experimental Confirmation:** Weigh installed bucket + teeth + coupler (`EXT-5`).

### C08 — Cylinder Closed Lengths & Front Pin Geometry (`Design A` vs `Scribd` vs `LC-5`)
- **Competing Values:** Model (`2.010 / 2.984 / 1.665 m`, Design A arm pin chain `2.9705 m`) vs Scribd p. 14 (`2.000 / 2.345 / 1.710 m`) vs LC-5 p. 19 (`2.010 / 2.270 / 1.710 m`).
- **Mathematical Consistency:** Design A arm pivot geometry cannot shrink below `~2.971 m`, making Scribd's `2.345 m` geometrically impossible on Design A pins; conversely, Design A yields `L = 2.576 m` vs OEM `0.625 m` (`+312.2%`) and fails `A/B/C` (`+2.24/+2.62/+3.38%`), while 6-parameter envelope calibration has data rank `4/6`.
- **Classification:** **Unresolved (`E4/E5`)** — CANNOT be resolved without physical metrology.
- **Recommended Baseline / Bounds:** Keep Design A strictly labeled as an **uncalibrated surrogate**; never mix Scribd closed lengths with Design A mounts (`L` worsens to `5.494 m`).
- **Experimental Confirmation:** Total-station/tape pin survey at retracted & extended stops (`EXT-1`). See [MECHANICAL_GEOMETRY_EVIDENCE_REPORT.md](MECHANICAL_GEOMETRY_EVIDENCE_REPORT.md).

### C09 — Bucket Tip Radius `L3` (`1.802` vs `1.600` vs `1.910 m`) & Digging Forces (`177/131` vs `188.3/200.1 kN`)
- **Competing Values:** `1.802 m` (cycle configs, fitted from LCA p. 13 ISO `19,200 kgf = 188.29 kN` force); `1.600 m` (legacy P1/B1); `1.910 m` (LC-5 preprint); `177 / 131 kN` (`SP002026 p.14` without mode definition).
- **Classification:** **Mathematically derived (`E4`)** — calibration fit, NOT independent validation.
- **Recommended Baseline / Bounds:** Keep `1.802 m` for J1 cycle continuity, sensitivity `[1.60, 1.91] m`; never cite ISO breakout force agreement as validation.
- **Experimental Confirmation:** Direct pin-to-tooth measurement on actual bucket (`EXT-1`).

### C10 — Engine Model Family (`DE08TIS` vs `DL08` vs `DL08P/V` / `Scania DC09`)
- **Competing Values:** `DE08TIS` (`8,071 cc`, DX300LCA) vs `DL08` (`7,640 cc`, DX300LC) vs `DL08P/V` (`7,640 cc`, `202 kW`, LC-5/-7) vs early `Scania DC09` (`9,300 cc`).
- **Classification:** **OEM verified (`E1`)** — **`DE08TIS`** is strictly established for DX300LCA 5001+ (`SP002026 p.17`, `LCA p.12`). Exclude `DL08`/`DL08P/V`/`DC09` completely.

### C11 — Link & Upper-Structure Inertia Tensors (`Slender Rod` vs `Isotropic CAD` vs `I1`)
- **Competing Values:** Python slender-rod `diag(0, Ic, Ic)` (`Ic = mL²/12`) vs Simscape `dx300_set_pins.m` isotropic `[Ic, Ic, Ic]` (`+5,628.4 kg·m²` / `+2.65%` swing inertia bias at `lift_swing`); omits `505.1 kg·m²` full-bucket axial roll inertia; estimated `I1 = 60,000 kg·m²` (`±30%`).
- **Classification:** **Provisional (`E4`)**.
- **Recommended Baseline / Bounds:** Retain Python slender-rod for planar dynamics; fix Simscape isotropic tensor; propagate `±25%` link inertia & `[45k, 80k] kg·m²` `I1` in UQ. Do not claim loaded yaw parity (`EXT-5`).

### C12 — Hydraulic Cylinder Strokes (Python LCA vs Simscape vs Legacy `paper/`)
- **Competing Values:** OEM DX300LCA (`1440 / 1755 / 1150 mm`, `LCA p.13`, `E1`) vs LC-5 (`1450 / 1670 / 1150 mm`) vs Simscape `Excavator_Init_Params.m:51,74,97` (`1450 / 1500 / 1000 mm`, `-255 mm` arm / `-150 mm` bucket!) vs `paper/` (`1450 mm`).
- **Classification:** **OEM verified (`E1`)** — **`1440 / 1755 / 1150 mm`** is unambiguously established for DX300LCA. Fix Simscape and active docs; preserve `1450 mm` only in frozen `rl/01–14`.

### C13 — Simscape Main Pump Displacement (`525 cc/rev` vs `K5V140DT 2×140 cc/rev`)
- **Competing Values:** Simscape `Excavator_Init_Params.m:152` *(corrected from earlier line 28 citation per Round 3!)* uses `maxPumpDisp = 525 cc/rev` lossless @ `2000 rpm` (pulling `288–544 kW` = `1.96–3.70×` diesel rating!) vs OEM `2×140 cc/rev` (`494 L/min`, `147 kW` net).
- **Classification:** **Contradicted (`E1` vs `E4`)**.
- **Recommended Baseline:** Replace Simscape pump with regulated `2×140 cc/rev` limited to `147 kW` net once `EXT-7` Fluids license is available; never cite existing Fluids runs as DX300 energy.

### C14 — Dual-Boom Cylinder Dead Volume `Vh` (`0.003` Combined vs `0.006 m³`)
- **Competing Values:** `0.003 m³` applied to combined dual-boom area (`1.5 L/cyl`) vs `0.006 m³` (`3.0 L/cyl`).
- **Mathematical Consistency:** Halving per-cylinder dead volume inflates dual-boom oil stiffness `1.145×` (mid-stroke) to `1.951×` (`x = 0`) (`test_d8_dual_boom_dead_volume_stiffness_inflation`). Round 4 commit `522e6a2` added explicit `Vh_boom` / `Vh_swing` parameters!
- **Classification:** **Provisional (`E3/E4`)**.
- **Recommended Baseline / Bounds:** Use explicit `Vh_boom = 0.006 m³` (`3 L/cyl`) for physically consistent dual-cylinder parity, with sensitivity `[0.003, 0.012] m³` (`EXT-3`).

### C15 — Bucket Cutting Width `w` (`1.334` vs `1.376` vs `1.442 m`)
- **Competing Values:** `1.334 m` (`Dx300.pdf` shipping line, `soil.py:48`) vs `1.376 m` (Shahna LC-5 preprint) vs `1.442 m` (`230104-00580C` attachment book, `+8.1%`).
- **Classification:** **Contradicted (`E1/E4`)**.
- **Recommended Baseline / Bounds:** Baseline `1.334 m`, sensitivity `[1.334, 1.442] m` (`+8.1%` cutting force & fill rate prior to capacity cap). Confirm physically across side-cutters (`EXT-1`).

### C16 — Machine Operating Mass (`29,300` vs `29,600` vs `29,200 kg`)
- **Competing Values:** `29,300 kg` (`LCA p.12`, 600 mm shoes) vs `29,600 kg` (`LCA p.1` cover) vs `29,200 kg` (`SP002026 p.14` shipping mass, 10% fuel).
- **Classification:** **Contradicted (`E1` internal OEM document conflict)**.
- **Recommended Baseline / Bounds:** `29,300 kg` operating (`[29,200, 29,600] kg`, `±1.4%`) for future `TIP-1` stability calculations (`EXT-5`).

### C17 — Omitted Front Cylinder Assembly Masses (`1,080 kg` vs `0 kg` Modeled)
- **Competing Values:** `2×260 + 340 + 220 = 1,080 kg` (`SP002026 p.14`, `E1`) vs `0 kg` in `flex8dof.py` (`4,500 kg` modeled empty front).
- **Mathematical Consistency:** Omitting `1,080 kg` understates real front mass by **`-19.35%`** (`-24.0%` relative to `4,500 kg`), reducing boom gravity holding torque and biasing boom regeneration potential low by `~12–18%` (`WS07`).
- **Classification:** **OEM verified (`E1`)** for total assembly masses; barrel/rod CoG splits remain `E4`.
- **Recommended Action:** Implement as an opt-in alternative mass-ledger configuration (preserving legacy parity) once barrel/rod splits are bounded (`EXT-5`).

### C18 — Bucket Submerged Fill Criterion (`v_z <= 0` vs `mouth_sweep`)
- **Competing Values:** `17bdd87` `v_z <= 0` cutoff (`629.5 kg` clay, `27.5%` fill) vs `70163d6` projected forward sweep (`1,467.8 kg`, `64.2%` fill) vs Round 4 `d0b320f` `mouth_sweep` opt-in mode.
- **Mathematical Consistency:** `45.8%` of submerged reference dig time (`0.93/2.03 s`) moves upward (`v_z > 0`) during curl scooping; raw `v_z <= 0` unphysically truncates scoop filling by `-57.1%`.
- **Classification:** **Provisional (`E3/E4`)**.
- **Recommended Action:** Verify Round 4 `mouth_sweep` against realistic `70–100%` backhoe fill factors and calibrate with quarry weigh-scale data (`EXT-6`).

### C19 — Main Pump Regulator Suffix (`K5V140DT-1C9R-9N01` vs `K5V140DTP1N9R-9N07-V`)
- **Competing Values:** `SP000068 p.6` identification diagram (`-1C9R-9N01`) vs `R10` L76 supplier catalog `K1012341` (`-1N9R-9N07-V`).
- **Classification:** **Unresolved (`E1/E5`)** — suffix encodes torque-control / negative-control / EPPR spring calibration; **cannot be guessed**.
- **Experimental Confirmation:** Photograph physical pump data plate on target machine (`EXT-2`).

### C20 — `R17` Engine & Flow Misattribution (`DL08` / `248 L/min` vs `DE08TIS` / `247 L/min`)
- **Competing Values:** `R17` L4 attributes DX300LCA BSFC bottleneck to `DL08` and cites `248 L/min` (`146/151 kW`) vs `E1` `DE08TIS` / `247 L/min`.
- **Classification:** **Contradicted (`E5` error inside Gemini `R17`)**.
- **Recommended Action:** Reject `R17`'s `DL08` / `248 L/min` labels completely; keep `R17`'s ASME VVUQ 1 methodology only.

### C21 — Contradictory Hybrid Architecture & Self-Contradicting `R18` LFP Sizing
- **Competing Values:** `R07` (old) Parallel Diesel-Electric vs `R07` (12-17) Boom Hydraulic Accumulator #1 (`8.08/10`) vs `R18` `192S1P 50 Ah LFP` (`30.72 kWh, 614.4 V, 75 kW = 2.44 C` — contradicting `R18` L150's own `> 2.0 C` lithium-plating warning and `WS07`'s `400k micro-cycles/yr` `4,516 FCE` life wall!).
- **Classification:** **Contradicted (`E3` vs `E4`)**.
- **Recommended Action:** Hold hybrid selection until conventional baseline closes (`EXT-4`); compare all 6 architectures A–F on identical duty (`HYBRID_ARCHITECTURE_COMPARISON.md`).

### C22 — `R22` Core Sensor BOM (`3P/1IMU`) vs `R12`/`WS08` FDD Observability
- **Competing Values:** `R22` DOCX L89–98 `$542` Core Kit (`3` pressures + `1` IMU) vs `R12` / `WS08` E3 requirement of `6–8` bilateral pressures + `4` IMUs (`≥ 100–200 Hz`) for physics-based fault isolation.
- **Classification:** **Contradicted (`E3` vs `E4`)**.
- **Recommended Action:** Separate low-cost telematics monitoring (`R22` Core) from physics-based FDD (`Tier-1 6–8P / 4IMU` kit); recost BOM before any commercialization claim (`INSTRUMENTATION_REQUIREMENTS.md`).
