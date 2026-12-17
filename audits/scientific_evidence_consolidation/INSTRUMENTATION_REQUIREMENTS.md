# Fault Detection and Instrumentation Requirements — WP07

**Reconciles:** `R08` (*Fault Diagnostics*), `R12` (*Experimental Validation & Instrumentation*), `R16` (*System Identification & FIM*), `R19` DOCX (*Safety & Cybersecurity*), `R22` DOCX (*Core/Pro Hardware BOM*), and `WS08` (`08_FAULT_DETECTION_AUDIT.md`).  
**Companion Matrix:** [FAULT_OBSERVABILITY_MATRIX.csv](FAULT_OBSERVABILITY_MATRIX.csv) · **Conflict Resolved:** `C22`

---

## 1. Resolution of the `R22` Core BOM vs. `R12`/`WS08` Observability Contradiction (`C22`)

Direct primary-body audit of `R22` DOCX (lines 89–100) exposed a fundamental contradiction:
- **`R22` Core Kit (`$542` @ 100 units):** Budgets only **3 hydraulic pressure transducers** (`0–400/600 bar`), **2 oil temperature sensors**, **1 single 3-axis MEMS IMU**, and a CAN/LTE gateway.
- **`WS08` E3 Proof on Live `dx300sim`:**
  1. An **`8×` boom seal-friction fault** produces `Hold Δp = +4.267 bar` and `Δm̂ = +168.4 kg` — virtually indistinguishable from a **healthy `+165 kg` payload** (`+4.290 bar`, `+165.1 kg`) on any unidirectional pressure or ESO monitor! Separating them requires **bidirectional velocity-parity hysteresis** ($\hat{m}_\text{up} - \hat{m}_\text{down} = +396.6\text{ kg}$ vs `-2.1 kg`, `>180×` SNR), which requires accurate multi-link pose/velocity AND bilateral chamber pressures.
  2. A **`67%` oil aeration fault** ($\beta: 1.5 \to 0.5\text{ GPa}$) alters steady chamber pressure by **`< 0.12 bar`** (completely invisible to pressure-level detectors), while tripling actuator-link deflection $|\theta_2 - q_2|$ (`0.445° → 1.327°`) and dropping resonant frequency (`1.41 → 0.96 Hz`), requiring high-rate (`≥ 100–200 Hz`) IMU/pressure FFT!
  3. On full working cycles, healthy payload/soil variation spans `81.9–120.4 bar` mean (`106.8–190.4 bar` max), swallowing a `20%` pressure-droop fault completely unless joint pose, velocity, and both cylinder chambers are measured.
- **Resolution (`C22`):** The `R22` Core Kit (`3P/1IMU`) is strictly a **low-cost operational telematics / threshold-alarm kit** (capable of detecting extreme overpressure, oil overheating, and gross pump collapse only — **NOT physics-based fault isolation**). Scientifically defensible hydraulic FDD requires **Tier-1 (MVP Physics Kit)** or **Tier-2 (Research-Grade Kit)** below.

---

## 2. Phased Sensor Architecture (Strictly Isolated From Machine Safety Controls)

| Channel / Sensor | Tier-0: `R22` Telematics (`$542` BOM — Insufficient for FDD) | Tier-1: **Minimum Viable Physics FDD Kit** | Tier-2: **Research-Grade Validation & Full-Isolation Kit** | Sampling Rate (`fs`) & Anti-Aliasing |
|---|---|---|---|---|
| **Cylinder Chamber Pressures** | `3` sensors (single-sided only) | **`6` bilateral sensors** (boom cap/rod, arm cap/rod, bucket cap/rod; `0–400 bar`, `±0.5% FS`) | **`10` sensors** (6 cylinder chambers + 2 swing A/B ports + 2 pump P1/P2 outlets; `0–400 bar`, `±0.25% FS`) | `≥ 200 Hz` (hardware AA LPF `≤ 80 Hz`; `Figshare 28928213` proved `10 ms` aliasing causes `20.8–94.3 bar` peak errors!) |
| **Pilot / EPPR Pressures** | `0` | Optional (`1` pilot supply) | **`4–5` sensors** (pilot supply `0–60 bar`, EPPR secondary, boom/arm/swing pilot commands) | `≥ 100 Hz` |
| **Link Pose / Kinematics** | `1` MEMS IMU | **`4` ruggedized IP67 IMUs** (chassis/house reference + boom + arm + bucket) + swing rotary encoder | **`4` IMUs + 3 cylinder string/magnetostrictive stroke sensors + swing encoder** (enables direct `|θ-q|` aeration & sensor parity!) | `≥ 100–200 Hz` (AA LPF `≤ 40 Hz`) |
| **Hydraulic Flows** | `0` | `0` (inferred only from $A\dot{x}$ during non-leaking regimes — **cannot isolate pump wear**) | **2 main pump outlet flowmeters** (`0–300 L/min`) + **1 pump case-drain flowmeter** (`0–30 L/min`, key for `FLT-05`!) | `≥ 50–100 Hz` |
| **Temperatures** | `2` (tank + return) | `2` (tank bulk + pump case drain) | **`4`** (tank, pump case drain, boom return, ambient) | `1–5 Hz` |
| **Engine / CAN Bus** | Standard CAN tap | **Hardware listen-only J1939 CAN** (verify `DE08TIS` mechanical vs e-EPOS CAN availability; if mechanical injection, add optical/magnetic **engine rpm tach**!) | Hardware listen-only J1939 CAN + optical flywheel tach + **inline diesel fuel flowmeter** (supply & return differential) | `20–50 Hz` (CAN/tach), `10 Hz` (fuel) |
| **Payload Reference** | None | Independent truck/bucket weigh-scale per cycle (`EXT-6`) | Certified calibrated test blocks (`500, 1000, 2000 kg`) + quarry weighbridge | Per-cycle event |
| **Safety Isolation (`R19 SSR-01`)** | Must be listen-only | **Mandatory hardware-enforced listen-only CAN transceiver (unpopulated TX path) + isolated fused 24 V supply + zero electrical connection to pilot/solenoid/safety circuits!** | Same strict read-only boundary (`ISO 13849-1` / `ISO 19014` non-interference). | Galvanic isolation `≥ 1.5 kV` |

> **Critical DX300LCA Mechanical-Engine Caveat (`DE08TIS`):** Unlike newer Stage IV/V `DL08P/V` common-rail engines with full J1939 broadcast fuel rates, older Tier-2/3 `DE08TIS` machines use a mechanical inline injection pump governed by `e-EPOS` stepper/linkage control. **Never assume J1939 fuel-rate PGNs exist on a DX300LCA** — inspect the diagnostic connector during Stage A parked commissioning and plan for a direct flywheel tach + differential fuel flowmeter!

---

## 3. Detectable vs. Uniquely Identifiable Faults & Persistent Excitation (FIM)

Full 12-fault matrix in [FAULT_OBSERVABILITY_MATRIX.csv](FAULT_OBSERVABILITY_MATRIX.csv). Key identifiability rules:
1. **Fisher Information Matrix (FIM) Conditioning (`R16 L10` & `WS08`):** Standard quasi-static excavation cycles yield a near-singular FIM (`cond ~ 2.62e10`), confounding seal friction, payload mass, gravity CoG, and internal leakage.
2. **Mandatory Persistent-Excitation (PE) Diagnostic Maneuvers (Parked / Safe Free-Air Zone):**
   - **PE-1 (Friction vs. Payload Separation — `FLT-03`):** Empty-bucket, constant-speed bidirectional lift & lower (`v = ±0.05, ±0.15 m/s`) over identical boom angle range → $\hat{m}_\text{up} - \hat{m}_\text{down}$ isolates Coulomb/viscous friction with `>180×` SNR over gravity!
   - **PE-2 (Internal Leakage Isolation — `FLT-01`):** Loaded static mid-stroke hold (`60 s`, neutral valves) monitoring rod drift $\dot{x} = -Q_\text{lk}/A_A$ and bilateral chamber pressure decay.
   - **PE-3 (Oil Aeration / Bulk Modulus — `FLT-04`):** Empty-bucket crisp start/stop step impulse at `200 Hz` IMU + pressure sampling → FFT spectral peak identifies $\omega_n = \sqrt{K(\beta)/M}$.
   - **PE-4 (Relief & Pump Volumetric Wear — `FLT-05`, `FLT-07`):** Controlled end-stop stall pressure check (per `SP001751`) + multi-pressure flow/case-drain check.
3. **Strict Anti-Leakage FDD Evaluation Rule:** Never split time-series windows randomly across the same cycle; enforce **leave-one-cycle / leave-one-soil / leave-one-machine-out** splits, fit scalers strictly on healthy training data, and report **Precision, Recall, PR-AUC, FAR/healthy hour, Detection Delay (s), and Isolation Confusion Matrix**.
