# Research Gap Register, Experimental Validation Roadmap & Future Labs (`RESEARCH_GAP_REGISTER.md`)

**Audited Repository State:** `codex/j1-corrections` · SHA `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Audit Date:** 17 December 2026  

---

## 1. Missing Manufacturer Specifications & External Evidence Register

| Gap ID | Priority | Missing Specification / Document | Affected Workstreams | Why Needed (Engineering Impact) | Current Workaround & Limitation |
|---|---|---|---|---|---|
| **GAP-01** | **P0** | **DX300LCA (serial 5001+) Exact Pin Coordinates, Closed Lengths, End Stops & Bucket Drawing (`EXT-1`)** | WS01, WS04, WS09 | Connected stroke branch fails SP002026 envelope (`A/B/C +2.24–3.38%`, `L = 2.576 m / +312%`); 6-param fit has rank `4/6` and misses held-out `F` by `-591 mm`. | Mixed Design A (`2.970 m` arm) + LC-5 foot `(0.120, 1.85)` + unverified Scribd closed lengths (`E4/E5`). Cannot validate workspace or mechanical advantage. |
| **GAP-02** | **P0** | **Kawasaki `K5V140DT-1C9R-9N01` Measured Front/Rear P-Q Curves, Cross-Sensing, EPPR Map & Efficiency Maps** | WS02, WS03, WS07 | `SP001751 p.24` flow table is blank; hydraulic corner power (`266.45 kW`) is `1.81×` engine rating (`147.1 kW`); dig cycles hit `552–652 L/min` > `494 L/min`. | Pooled ideal upper bound (`j1_hydraulics.py`) or lossless unregulated Simscape pump (`288–544 kW`). Cannot predict true destroking or pump energy. |
| **GAP-03** | **P0** | **Doosan `DE08TIS` Engine BSFC Map, Full-Load Torque Curve, Governor Droop & Auxiliary Load Duty** | WS03, WS07 | Zero diesel engine model exists; actuator work (`486 kJ`) omits `>50%` of engine shaft demand (`~1,037 kJ` nominal); fuel rate uncertainty is `±25–35%`. | Bounded Tier-2/3 8L Willans-line surrogate (`13.5–24.0 L/h` clay, `E2/E4`). Cannot defend fuel-saving claims. |
| **GAP-04** | **P1** | **DX300LCA Main Control Valve Schematic (`SP001752`), Spool Flow Curves, Boom/Arm Regen Logic & Swing Overload Relief Curve** | WS02, WS03, WS07 | Determines 2-bank parallel metering loss (`+6–8%` to `+32–37%`), anti-cavitation make-up during lowering, and whether `269.7` vs `275` vs `279.5 bar` swing values are distinct stages. | Single-chamber `p_equiv` + paired `269.7 / 275 bar` sensitivity (`FIX-2`). Masks backpressure, relief heat, and cavitation. |
| **GAP-05** | **P1** | **Weighed Front Mass, CoG, Cylinder Rod/Barrel Splits (`1,080 kg`) & Upper-Structure Swing Inertia (`I1`)** | WS01, WS04, WS07 | Omitting `1,080 kg` cylinders drops empty front mass by `19.3%` (`24%` relative to modeled front) and understates boom regen by `~12–18%`; `TIP-1` tipping stability unverified. | Lumped `mL²/12` rods, fixed `lc3=0.70 m` under `2,286 kg` payload, estimated `I1=60,000 kg·m²` (`E4`). |
| **GAP-06** | **P1** | **Primary Equation-Number Concordance for McKyes (1985) Ch. 4 & Blouin et al. (2001) (`CHK-1`) + Site Soil Shear Tests** | WS01, WS04, WS09 | Audit proved `soil.py` omitted tangential blade adhesion $C_a$ (`-89.3%` shallow error); still need primary textbook equation numbers and site `c, c_a, phi, delta, sigma_pen`. | Independent SymPy wedge derivation (`E3`) + textbook soil estimates (`E4`). |
| **GAP-07** | **P1** | **Synchronized DX300LCA Field Telemetry (Angles, Bilateral Pressures, Pump Flows, Engine CAN, Payload, Fuel)** | WS01–09 | **Zero Tier 5 / Tier 6 physical validation exists anywhere in the project.** External loader (`Figshare 28928213`) & rig (`UCI 447`) data cannot validate DX300. | Simulation-only verification (`Tiers 1–3`) + static brochure/ISO checks (`Tier 4` partial). |
| **GAP-08** | **P2** | **Inaccessible External Thesis Hub Reports (`R01–R09`, esp. missing `R05`) & Local `/home/ahmed/ahmed/SETUPO/`** | WS01–09 | Outside sandbox during this audit (`E5`); `R05` was also missing from the shared Drive folder per `MASTER_CONTINUATION.md`. | Audited from committed `docs/j1_evidence.md`, `docs/j1_resolution.md`, and live code at `70163d6`. Reconcile manually against `R01–R09` once accessible. |
| **GAP-09** | **P2** | **Effective Aerated Oil Bulk Modulus ($\beta$), Hose Compliance ($V_h$), & Seal/Motor Friction (`Fc, cv`) on All 4 Axes** | WS02, WS06, WS08 | `beta = 1.5 → 0.7 GPa` shifts loaded hydraulic modes from `1.41–18.35 Hz` down to `0.96–9.80 Hz`, directly affecting ADRC stability and oil-aeration FDD. | Unverified `1.5 GPa`, `3 L` total boom `Vh`, boom-only friction scaled from 4 t machine (`Li 2020`, `E4`). |

---

## 2. Recommended Additional Deep Research Rounds (`R10` – `R13`)

*(To complement existing `R01–R04, R06–R09`; also resolve missing `R05` link first.)*

- **R10 — DX300LCA `SP001752` Hydraulic Schematic & Kawasaki `K5V140DT` Cross-Sensing P-Q / EPPR Forensics:** Locate the official `SP001752` hydraulic schematic and Kawasaki `K5V140DT` regulator manual (KR3H/KR3G torque-control + negative-control curves) to obtain exact P1/P2 bank routing, boom/arm regeneration check-valve thresholds, and EPPR current-to-secondary-pressure law.
- **R11 — Primary Soil-Tool Mechanics & Discrete/Analytical Bucket-Fill Validation (`CHK-1` Closure):** Verify exact equation numbers in McKyes (1985) Ch. 4, Reece (1964), Hemami (1994), Luengo et al. (1998), and Blouin et al. (2001) for the tangential blade adhesion term $C_a$, curl-phase resistance beyond $\alpha > 90^\circ$, and tooth penetration stress $\sigma_\text{pen}$, plus cross-check against Zelenin empirical digging forces.
- **R12 — Heavy-Duty 8L Diesel (DE08TIS / Tier-2/3) Fuel Map & Open Excavator Telemetry Datasets:** Search for published Doosan DE08TIS / Daewoo D1146 / Tier-2/3 8L heavy-duty diesel BSFC contour maps and check rights/channels of `Zenodo 10639199` (wheel loader) and `eetmie/excavator-hydraulic-actuator` (actuator rig) to establish legitimate external subsystem benchmarks (`Tier 5` component validation while DX300 quarry data are pending).
- **R13 — Real-Time Stiff-ODE / Surrogate Solver Architectures for Excavator HIL:** Survey Rosenbrock/BDF-2 fixed-step integrators, C/Cython/CasADi code-generation, and smooth analytic hydraulic stiffness formulations capable of running the 8-DOF + two-chamber hydraulic plant at `≥ 1 kHz` real-time (`> 1×` RT vs current `0.29×` RT).

---

## 3. Experimental Validation Roadmap (Tiers 4 → 6)

### Stage A — Static & Kinematic Commissioning (Machine Parked; 1–2 Days Field Access)
1. **Machine Identity & Photogrammetry/Laser Metrology (`EXT-1`):** Photograph serial plate, pump plate (`K5V140DT-...`), engine plate (`DE08TIS`), and bucket/coupler tag. Measure ground-to-slew height, boom foot `(r0, z0)`, all pin-to-pin triangles (`A, B1, B2, B3, C1, C2, C3, C4, D1, E1`), cylinder closed & full-stroke lengths, and mechanical end-stop angles (`±2 mm` / `±0.2°`).
2. **Tare & Weigh-Scale Mass Check:** Weigh empty bucket and known test payloads (e.g., `500`, `1,000`, `2,000 kg` certified blocks); measure static boom/arm holding pressures at 6+ poses to identify static gravity torque, CoG offsets, and Coulomb seal friction (`up` vs `down` hysteresis).

### Stage B — Minimal Viable Dynamic Instrumentation (Tier 1 Sensor Suite, `≥ 100 Hz` Synchronized DAQ)
- **Kinematics:** 4 ruggedized IMUs/inclinometers or rotary/string encoders on swing, boom, arm, bucket (`≥ 100 Hz`, anti-aliased).
- **Hydraulics:** 6–8 bilateral cylinder chamber pressure transducers (boom cap/rod, arm cap/rod, bucket cap/rod, swing A/B ports; `≥ 200 Hz`, `0–400 bar`, `±0.5% FS`), 2 pump outlet pressures + pump flow sensors (or swashplate angle + engine rpm), pilot/EPPR pressure, tank oil temperature (`1 Hz`).
- **Powertrain:** Engine J1939 CAN (rpm, percent load, fuel rate) or inline fuel flowmeter, plus truck/bucket weigh-scale payload per cycle.
- **Soil Characterization:** In-situ vane shear / pocket penetrometer + lab moisture/density/triaxial samples at the quarry dig face.

### Stage C — Blind Model Calibration & Out-of-Sample Validation Protocol
1. **Free-Air Dynamic Identification (No Soil):** Execute slow/medium/fast boom, arm, bucket, and swing moves (empty & known test mass) to calibrate `beta_eff`, `Vh`, seal friction `Fc/cv`, swing inertia `I1`, and pump P-Q curves.
2. **Held-Out Digging Cycles:** Record `≥ 15` full digging-loading cycles across at least 2 distinct soils/operators. Hold out `≥ 5` cycles completely untouched for blind validation.
3. **Pre-Declared Acceptance Criteria:** Report synchronized unshifted NRMSE, peak pressure error (`bar`), cycle time error (`s`), integrated hydraulic/fuel energy error (`%`), and 95% confidence bounds relative to propagated instrument uncertainty — retaining all failed/saturated trials.

---

## 4. Updated Laboratory Recommendations (J1 Remediation + M.Sc. Thesis Roadmap)

### Immediate J1 Laboratory Updates (Must Complete Before J1 Submission)
- **L22 / CHK-1 (Rev 2):** Re-run prescribed-path cutting & Zelenin cross-check with corrected McKyes tangential adhesion $C_a$ (`W01-03`/`W04-01`) and primary equation numbers.
- **L23 / TIP-1 (Rev 2):** Retain honest connected-stroke discrepancy table (`+2.24–3.38%`, `L=2.576 m`) until `EXT-1` measurements arrive; add explicit front/over-side tipping calculation (`TIP-1`) with mass uncertainty bounds.
- **L24 / L25 (Rev 2):** Re-run flow-feasible (`≤ 494 L/min`, `≤ 147.1 kW`) 3-soil cycles with `elastic_gradient=True`, corrected `F.forces()`/`pin_forces()` (`< 1 N·m` moment closure), `E_gross`/`E_negative` naming, and `50/25/10 ms` soil-hold convergence.
- **L26 / CT-1 / L27 / L28 (Rev 2 — Frozen Fair Benchmark):** Freeze updated flow-feasible environment + fixed `configs/27_j1_protocol.yaml` + observable discounted MDP (`gamma < 1`, smooth residual, jittered resets) + anti-windup ADRC (`W06-03`); researcher runs `n ≥ 5` L27 seeds; execute L28 paired statistical benchmark + global LHS UQ (`Lab 29`).
- **3D-2 / 3D-4 (Rev 2):** Re-run Simscape Fluids after replacing MathWorks defaults (`525 cc`, `ig=270`, `1450/1500/1000 mm`) with verified DX300LCA specs + regulated pump power (`≤ 147.1 kW`).

### Post-J1 Thesis Laboratories — Hybrid Powertrain & EMS Track (WS07)
- **Lab L29 — Baseline Engine & Two-Chamber Hydraulic Plant:** Integrate speed-governed `DE08TIS` Willans/BSFC surrogate + two-chamber cylinder pressures + 2-bank MCV metering losses + `1,080 kg` cylinder masses.
- **Lab L30 — Hybrid Architecture Comparison (Charge-Sustaining):** Compare Conventional vs Parallel ISG + Electric Swing vs Parallel + Boom Electric Recovery vs Hydraulic-Hybrid Boom Accumulator vs Series Hybrid across slow (`0.40 rad/s`) and quarry-speed (`0.70 rad/s`) 3-soil cycles at identical productivity.
- **Lab L31 — Energy Storage Sizing & Degradation Analysis:** Model EDLC ultracapacitor (`3.5–5.4 F`) vs LTO (`10 kWh`) vs LFP (`35 kWh`) under `400,000 micro-cycles/year` with electro-thermal & cycle-life SOH constraints.
- **Lab L32 — Optimal EMS Benchmark (DP → ECMS → MPC → Rule-Based):** Establish global offline Dynamic Programming lower bound, then benchmark causal ECMS and predictive MPC under charge-sustaining (`ΔSOC = 0`) equivalence.
- **Lab L33 — Engine Downsizing & Multi-Duty Feasibility:** Evaluate `147 → 100–110 kW` downsizing across digging, high-load quarry grading, travel gradeability, and breaker duty.

### Post-J1 Thesis Laboratories — Fault Detection & Diagnostics Track (WS08)
- **Lab F1 — Sensor Fault Injection & Parity QA (Startable Immediately):** Inject bias, drift, freeze, dropout, and noise on angle/pressure channels; replace `tools/j1_channels.py` basic NaN checks with residual parity monitors.
- **Lab F2 — Bidirectional Friction-vs-Payload & Oil-Aeration Observers (Startable Immediately):** Implement velocity-parity hysteresis (`m_hat_up - m_hat_down`) and actuator-link deflection (`|theta - q|`) observers to break the `W08-04` confounding proved on `dx300sim`.
- **Lab F3 — Two-Chamber Hydraulic Fault Simulation (Depends on L29):** Inject graded (`5/20/50%`) pump volumetric wear, internal/external cylinder leakage, spool sticking, and relief drift across randomized soils & payloads with strict anti-leakage group splits (`Precision, Recall, F1, FAR/hr, Detection Delay, Isolation Confusion Matrix`).
- **Lab F4 — External Rig Benchmark (`[EXTERNAL-RIG-UCI447]`):** Strictly segregated evaluation of physics-informed & ML detectors on ZeMA UCI #447 stationary rig data (zero DX300 generalization claims).
- **Lab F5 — Hybrid Powertrain Fault Diagnostics (Depends on L30–L31):** Battery SOH/resistance growth, thermal runaway early warning, and inverter/motor phase-fault detection.
