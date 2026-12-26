# DX300LCA Real-Machine Experimental Validation Master Plan — WP10

**Target Machine:** Doosan DX300LCA (S/N 5001+, `6.245 m` boom, `3.100 m` arm, `1.27 m³` bucket)  
**Reconciles:** `R12`, `R16`, `R17` (ASME VVUQ 1 / V&V 10), `R19` (Safety Isolation `SSR-01`), `docs/verification/EXPERIMENTAL_VALIDATION_PLAN.md`, and `EXTERNAL_EVIDENCE_BLOCKERS.md` (`EXT-1..EXT-6`).  
**Hard Governance Boundary:** No physical machine access, sensor installation, or quarry test authorization is assumed or triggered by this plan. All instrumentation is strictly passive and read-only (`SSR-01`).

---

## 1. Strict Separation: Phase A (Non-Operating Metrology) vs. Phase B (Authorized Quarry Testing)

### Phase A — Zero-Operation / Parked Machine Metrology (Engine OFF, Hydraulics Depressurized & Locked Out)
*Achievable during a single 4–6 hour dealer yard or quarry parking inspection with zero operational hazard — directly closes `EXT-1` and partial `EXT-2/4/5`!*

| Step | Physical Measurement | Required Equipment | Target Uncertainty | Conflicts / Blockers Closed |
|---|---|---|---|---|
| **A1. Machine & Component Plates** | High-res photos of chassis S/N plate, `DE08TIS` engine plate & suffix, Kawasaki pump plate (`-9N01` vs `-9N07-V`), swing motor tag, bucket/coupler tag, shoe width (`600 mm`). | Camera, flashlight, caliper | Exact ID | `C01`, `C02`, `C10`, `C19`, `EXT-1/2/4` |
| **A2. 3D Pin & Linkage Survey** | Measure ground plane to slew ring, boom foot `(r0, z0)`, all 12 front pin centers (`A, B1..B3, C1..C4, D1, E1`), H-link/rocker lengths, bucket radius `L3`, cutting width `w`, tooth geometry (`At`). | Total station or laser distometer + steel tape + digital inclinometer | `±2 mm` linear, `±0.1°` angular | **`C08`, `C09`, `C15`, `L23`, `EXT-1`** |
| **A3. Cylinder Geometry & Hoses** | Measure bore/rod OD, hose lengths & IDs (for dead volume `Vh`), and verify cylinder strokes/closed lengths at neutral/retracted poses. | Vernier caliper, tape | `±1 mm` OD, `±5%` hose vol | `C08`, `C12`, `C14`, `EXT-3` |
| **A4. Swing Pinion/Ring & CAN Check** | Count swing pinion & ring gear teeth (or mark revolutions during Phase B), inspect `e-EPOS` / J1939 connector to confirm available digital signals vs analog sensors needed. | Inspection mirror, OBD/J1939 passive sniffer | Exact tooth integer | `C05`, `EXT-5` |
| **A5. Static Tare & Weighbridge** | Weigh whole machine (`29.3 vs 29.6 t`) and detached empty bucket + coupler (`1090 vs 1120 kg`) if crane/scale available. | Quarry weighbridge / crane load cell | `±50 kg` machine, `±5 kg` bucket | `C07`, `C16`, `EXT-5` |

---

### Phase B — Authorized Controlled Quarry Testing (Engine ON, Qualified Operator, Exclusion Zone Enforced)

#### Safety & Pre-Test Calibration Prerequisites
- **Safety (`R19`):** Establish `≥ 15 m` physical exclusion zone beyond max reach (`10.75 m`); verify OEM `ISO 13850` E-stop; enforce passive read-only DAQ (`SSR-01`, fused isolated power, unpopulated CAN TX); leak-check all pressure test-port tees (`ISO 4413`, rated `≥ 600 bar`) before pressurizing.
- **Sensor Calibration (Pre- & Post-Test):** 2-point deadweight/reference-gauge calibration on all `0–400 bar` transducers (`±0.25% FS`); zero-offset check with hydraulics depressurized; static 6-pose IMU gravity-norm check (`|g| = 9.81 ± 0.02 m/s²`); common GPS-PPS / hardware trigger pulse for `< 1 ms` cross-channel synchronization (verify unshifted clock offset & drift).

#### Structured Dynamic Test Matrix (Separating Calibration Blocks from Blind Validation Holdouts!)

| Test Block | Maneuver & Operating Condition | Primary Sensors Logged | Model Quantities Identified / Validated | Repeatability |
|---|---|---|---|---|
| **B1. Static Multi-Pose Gravity & CoG** | 8 static poses across workspace (empty bucket + known certified `1,000` & `2,000 kg` test mass); hold `15 s` each. | `6` bilateral pressures, `4` IMUs, oil temp | Link CoGs (`lc1..3`), empty bucket mass, `1,080 kg` cylinder gravity share, pressure-sensor parity. | `3` repeats per pose |
| **B2. Persistent-Excitation Free-Air Moves** | Single-axis slow/medium/fast boom, arm, bucket up/down sweeps (`PE-1`) + crisp stop impulses (`PE-3`) + timed 3-rev swing & coast-down (`PE-4`). | `10` pressures (`200 Hz`), `4` IMUs (`200 Hz`), swing encoder, pump flows | Seal friction (`Fc, cv`), aerated bulk modulus (`beta_eff`), dead volume (`Vh`), swing gear ratio `ig` & inertia `I1`, ADRC/LQR flexible modes. | `3` repeats × `2` oil temps (`35°C`, `60°C`) |
| **B3. Hydraulic Relief, Leakage & Engine Grid** | Controlled end-stop stall checks (`SP001751` main, boost, swing locked), `60 s` loaded static hold (`PE-2`), Power vs Standard mode high/low idle + steady load steps. | Pump P1/P2 P-Q, case drain, EPPR, relief ports, tach, inline differential fuel flowmeter | Main/boost/swing cracking & full-flow curves (`C04`), `K5V140DT` P-Q & $\eta_v/\eta_p$ (`C03`), `DE08TIS` idle & partial-load BSFC + auxiliary load (`EXT-4`). | `2` repeats per mode |
| **B4. Production Digging Cycles (Train + Blind Holdout)** | Full `90°` dig–lift–swing–dump–return cycles in **2 distinct quarry materials** (e.g., loose blasted aggregate + compacted clay/overburden), plus truck weighbridge payload & site soil lab samples (density, moisture, direct shear `c, phi`, pocket penetrometer). | Full Tier-2 suite + weighbridge mass + soil lab report | **Calibration Block (`10` cycles):** calibrate soil & bank routing. **Untouched Blind Validation Block (`≥ 5` cycles / separate operator-day):** out-of-sample pressure, force, cycle time, payload & fuel validation! | `≥ 15` cycles total (`≥ 5` strict holdout) |

---

## 2. Measurement Uncertainty Propagation & Pre-Declared Acceptance Criteria (Locked *A Priori* per `R17` / ASME VVUQ 1)

- **Uncertainty Propagation (`GUM` / Monte Carlo):** Propagate instrument bias + noise ($\sigma_p \approx 1.0\text{ bar}$, $\sigma_q \approx 0.2^\circ$, $\sigma_Q \approx 2\%$, $\sigma_m \approx 2\%$) and timestamp jitter ($\le 1\text{ ms}$) into derived cylinder force $F = p_A A_A - p_B A_B$, hydraulic power $P = \Delta p Q$, and integrated cycle energy (including pressure–flow covariance).
- **Pre-Declared Blind Holdout Validation Criteria (Unshifted Time Base; Retain All Failed/Saturated Cycles):**
  1. **Kinematics & Envelope (`L23`):** All 6 measured brochure dimensions predicted within **`≤ 1.5%`** (independent of calibration); dynamic joint angle NRMSE **`≤ 2.0%`** of travel.
  2. **Hydraulic Cylinder Forces & Pressures:** Bilateral cylinder force NRMSE **`≤ 8.0%`** (free-air) and **`≤ 12.0%`** (blind digging); peak chamber pressure error **`≤ max(15 bar, 5% FS)`**; zero unflagged cavitation or relief-onset timing error **`> 50 ms`**.
  3. **Energy & Powertrain Closure:** Integrated positive hydraulic port work error **`≤ 8.0%`**; integrated blind-cycle diesel fuel mass error **`≤ 10.0%`** (only after `B3` BSFC calibration — NOT with synthetic surrogates!).
  4. **Statistical Reporting:** Bootstrap whole independent cycles/operator-day blocks (never adjacent samples); report 95% CIs alongside propagated experimental uncertainty $U_\text{val} = \sqrt{U_\text{num}^2 + U_\text{input}^2 + U_\text{exp}^2}$.
