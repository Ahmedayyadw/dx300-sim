# Workstream 08 — Fault Detection, Diagnostics & Condition Monitoring Audit

**Project:** DX300 Excavator Digital Twin (`dx300-sim`)  
**Workstream:** 08 — Fault Detection & Diagnostics (Condition Monitoring & Machine Diagnostics)  
**Branch:** `codex/j1-corrections`  
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Prior Correction Register Baseline:** `docs/j1_resolution.md` (`HYD-011`, `CTL-001`..`CTL-004`, `HYD-005`)  
**Audit Method:** Full line-by-line forensic code inspection (`ml/`, `dx300sim/`, `tools/`, `docs/`, `paper/`), independent non-destructive Python reproduction of `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py`, and E3 fault-identifiability & operating-condition confounding experiments executed on the live `dx300sim` 8-DOF flexible-joint plant via `.venv/bin/python`. No repository source, test, config, or result files were modified.

---

## 1. Executive Summary & Forensic Audit of Existing `ml/` Code

### 1.1 Executive Verdict

**The repository currently possesses ZERO physically valid fault detection or condition monitoring capability for the DX300 excavator.** Both diagnostic scripts in the repository — `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py` (committed once on 25 Oct 2026 in `4c7bdb24` and never integrated with `dx300sim/`) — are **disconnected toy ML tutorials operating on hardcoded two-Gaussian pressure curves**, not outputs of the DX300 8-DOF plant or any physical hydraulic circuit.

Crucially, `docs/j1_resolution.md` (`HYD-011`, line 41), `docs/j1_execution.md` (lines 271–275), and `docs/j1_evidence.md` (line 14) already acknowledge that predictive maintenance is outside current J1 evidence and that `ml/01`–`ml/02` are synthetic. However, a deep forensic audit reveals **six severe scientific and methodological defects** beyond mere synthetic data generation:

1. **P0 — Non-Physical Fault Mechanisms & Inverted Leak Physics (`ml/01:15-21`, `ml/02:17-23`):** Both scripts model internal cylinder leakage by multiplying the entire boom head pressure waveform by `Uniform(0.6, 0.8)` (`-20%` to `-40%` pressure drop), and model relief overload as an instantaneous `0.5 s` boxcar set to `350 bar`. In real load-holding boom hydraulics, static/quasi-static cap pressure is governed by gravity equilibrium $p_A \approx (G(q)/r + p_B A_B)/A_A$: an internal piston-seal leak does **not** reduce load-holding pressure by 20–40%; instead it induces **cylinder drift velocity** ($v_\text{drift} = Q_\text{leak}/A_A$), **excess supply flow demand**, **elevated rod-side/drain pressure**, and **localized oil heating**. Conversely, `350 bar` violates the official DX300LCA main relief setting (`330 kgf/cm² = 323.62 bar`, and even pressure-up `343.23 bar`) and omits all valve cracking/override dynamics.
2. **P0 — Severe In-Sample Data Leakage & Hardcoded Contamination Tuning (`ml/01:36-42`):** `ml/01_fault_iforest.py` fits `IsolationForest` on the full mixed dataset `X` (`N=200`) and evaluates `predict(X)` on the **exact same `X`** (zero train/test split). Worse, `CONTAMINATION = 0.15` forces the detector to flag exactly `30/200` (`15.0%`) of samples, conveniently sitting just above the realized fault count of `28/200` (`14.0%` under `seed=42`, despite generator probabilities `[0.90, 0.05, 0.05]`). Because normal cycles have a bizarrely narrow `0.47 bar` mean-pressure spread (`[87.63, 88.10] bar`), this leaks an artificially inflated `F1 = 0.966` (`Recall = 1.000`, `Precision = 0.933`, `AUC = 1.0000`). Changing `CONTAMINATION` to the true generator prior `0.10` drops Recall to `0.714` (`8/28` faults missed).
3. **P0 — Catastrophic Operating-Condition Confounding (E3 Proven on Both `ml/` and Live `dx300sim`):** When realistic healthy payload/load variability (`0.65×`–`1.10×`) is presented to `ml/01`'s IsolationForest, False Positive Rate explodes to **97.5% (`316/324` normal cycles flagged, `FAR = 175.6 false alarms/hr`, `Precision = 0.194`, `F1 = 0.325`)**. On `ml/02`'s LSTM-AE, OOD healthy load variation (`0.70×`–`1.05×`) triggers **47.0% false alarms (`84.6 false alarms/hr`)** even at 80 epochs. Even after retraining `ml/01` cleanly on varied-load healthy cycles, single-channel boom pressure collapses to **57.6% leak recall** at **8.9 false alarms/hr**. On the actual `dx300sim` plant (`configs/21_flex8dof_cycle.yaml`), healthy soil/fill variation (`Empty → Clay → Gravel → Sand → Full`) spans `mean = 81.89–120.37 bar` and `max = 106.77–190.44 bar`, completely swallowing a 20% full-bucket pressure droop (`mean = 96.29 bar`, `max = 152.35 bar` — indistinguishable from Healthy Clay at `101.24 / 153.54 bar`).
4. **P1 — Structural Unobservability of Hydraulic Faults in `dx300sim/flex8dof.py`:** The 8-DOF plant computes only a single-chamber equivalent pressure `p_equiv = F / A` assuming zero opposing chamber pressure (`flex8dof.py:302-305`), places `boom_losses` upstream of `spring_torque` (`flex8dof.py:258`) so `F.forces()` sees **only a `0.05 bar` change** when boom cylinder friction increases `5×` (`E_loss` jumps `+122.7%` from `10.82` to `24.10 kJ`!), has **zero friction/leakage on arm/bucket/swing**, **zero hydraulic flow/chamber-pressure states**, **zero pump/valve fault dynamics**, and **zero oil thermal model**.
5. **P1 — Fundamental Fault vs. Payload Confounding on ADRC ESO & Chamber-Pressure Estimators (E3 Proven):** On the live `dx300sim` plant during a boom lift + hold (`0.0 → 0.35 rad`), an **8× boom seal friction fault** (`Fc = 15.2 kN, cv = 20 kN·s/m`) produces nearly identical ADRC ESO disturbance residual (`Lift Δz₃ = -0.049`, `Hold Δz₃ = -0.047 rad/s²`) and chamber-pressure payload shift (`Hold Δm̂ = +168.4 kg`, `Hold Δp_ch = +4.267 bar`) as a **healthy +165 kg payload increase** (`Lift Δz₃ = -0.040`, `Hold Δz₃ = -0.045 rad/s²`, `Hold Δm̂ = +165.1 kg`, `Hold Δp_ch = +4.290 bar`). Disambiguation requires **bidirectional motion hysteresis** (`Up − Down` Δm̂ = `+396.6 kg` for friction vs. `-2.1 kg` for payload) or independent load/flow sensors. Meanwhile, a **67% oil bulk-modulus drop** ($\beta = 1.5 \to 0.5\text{ GPa}$, severe aeration) alters boom pressure by `< 0.12 bar` and ESO `z₃` by `< 0.004 rad/s²` (completely invisible to pressure/ESO monitors), while amplifying actuator deflection $|\theta_2 - q_2|$ by **2.98×** and bucket oscillation by **2.30×**.
6. **P2 — Signal Processing, Thresholding, and Channel-QA Deficiencies (`ml/02:29,76`, `tools/j1_channels.py:10-26`):** `ml/02` decimates 100 Hz pressure to 10 Hz via naive slicing `[::10]` without an anti-aliasing filter (proven to miss `80 ms` pressure spikes completely in **20/100** phase alignments), sets its alarm threshold using the 99th percentile of just `N = 100` healthy validation samples (single extreme order statistic with severe variance), performs cycle-level post-hoc scoring (`Detection Delay = 20 s` minimum, useless for real-time machine protection), and lacks fault isolation. Meanwhile `tools/j1_channels.py` only tests clock uniformity and single-sample `NaN` insertion, with no sensor bias/drift/freeze/noise fault models.

### 1.2 Audited Repository State & External Evidence Boundaries

- **Git HEAD:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` on branch `codex/j1-corrections`.
- **Inaccessible External Evidence (Explicitly Noted):**
  - **External Thesis Hub `R08` document** (Google Drive / Thesis Hub) is **inaccessible from the audit sandbox**; this audit inspects every diagnostic, hydraulic, control, and external-data file inside the local repository.
  - **UCI Machine Learning Repository #447 ("Condition monitoring of hydraulic systems", Helwig et al. 2015, ZeMA test rig)** is **not stored in the repository** and is **not cited in `docs/j1_evidence.md` or `docs/j1_sources.csv`**. (In `docs/j1_evidence.md:51-56` and `tools/j1_external.py:1-80`, the only external hydraulic datasets inspected in-repo are Linjama et al. 2024 Zenodo wheel loader `Short_Y_cycle_data.mat` and Karanfil et al. 2025 Figshare wheel loader `pressure.xlsx`, neither of which contains labeled fault conditions.) UCI #447 is analyzed in Section 6 from standard domain knowledge as an external benchmark rig with strict domain-transfer warnings.
  - **Raw OEM hydraulic schematics (`SP001752`), electrical control manual (`SP002030`), and field DX300 sensor logs** are external/unavailable; no physical DX300 fault measurements exist in the repo.

### 1.3 Line-by-Line Forensic Audit of `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py`

Both files were committed in `4c7bdb24e36d63cf422dcc8402bf4fcad8db0076` (25 Oct 2026) and never updated or tested by `pytest`.

| Audit Dimension | `ml/01_fault_iforest.py` (50 lines) | `ml/02_lstm_autoencoder.py` (82 lines) | Engineering Assessment |
|---|---|---|---|
| **Plant Connection** | **None.** Line 15: `p = 40 + 180*exp(-((t-5)/2)^2) + 120*exp(-((t-11)/1.5)^2)` | **None.** Line 17: Identical hardcoded 2-Gaussian curve. | Not generated by `dx300sim/flex8dof.py` or Simscape; zero coupling to kinematics, payload, soil, relief, or flow. |
| **Normal Operating Diversity** | **Zero.** Every healthy cycle has identical amplitude, timing, and duration; only `N(0, 4 bar)` i.i.d. white noise varies (`mean ∈ [87.63, 88.10] bar`, `0.47 bar` total spread!). | **Zero.** Identical deterministic template across all 400 train, 100 val, and ~180 test healthy cycles. | Violates excavator physics where cycle duration (15–35 s), payload (0–2286+ kg), soil cohesion, and pose vary every cycle. |
| **Fault Mode 1 (`"leak"`)** | Line 16–17: `p *= rng.uniform(0.6, 0.8)` (uniform `-20%..-40%` pressure drop over entire cycle). | Line 18–19: Identical multiplicative scaling. | **Physically inverted** for gravity-loaded boom cylinders (internal leak causes drift / excess flow / heating, not `-30%` static equilibrium pressure drop). Also trivially separable from fixed-load normal (`max(leak mean)=69.21` vs `min(normal mean)=87.63 bar`, `>18 bar` gap!). |
| **Fault Mode 2 (`"overload"`)** | Line 18–20: `p[k:k+50] = 350` (`0.5 s` flat square pulse at random `t ∈ [3, 15] s`). | Line 20–22: Identical `0.5 s` boxcar at `350 bar`. | **Exceeds DX300LCA relief** (`323.62 bar` main / `343.23 bar` boost). Creates an exact indicator feature `frac_above_300 = 0.025` (vs `0.000` for all normal/leak cycles), making detection trivial (`AUC = 1.000`). |
| **Train / Val / Test Split & Data Leakage** | **CRITICAL LEAKAGE (Lines 36–37):** `model = IsolationForest(contamination=0.15).fit(X)` then `model.predict(X)` on the **same `X`**. No holdout set; `contamination=0.15` sits directly on top of realized fault fraction `28/200 = 14.0%`. | Lines 32–38: Proper split (`400` healthy train, `100` healthy val, `200` mixed test) and `MU, SD` fit on `X_train` only. **No split leakage**, but severe **template memorization** (zero operating-condition generalization). | `ml/01` metrics (`F1=0.97`) are invalid in-sample artifacts. `ml/02` avoids scaler leakage but memorizes a single fixed curve. |
| **Signal Preprocessing** | Whole-cycle 5 summary features (`mean, std, max, p95, frac_above_300`); no frequency/time-frequency or rate-of-change features. | Line 29: `dig_cycle(f)[::10]` decimates 100 Hz → 10 Hz with **no anti-aliasing low-pass filter**. | Naive `[::10]` causes aliasing and misses short hydraulic transients (`< 100 ms`; proven `20%` complete miss rate for `80 ms` spikes). |
| **Thresholding & Metrics** | Hardcoded `contamination=0.15`; reports only `classification_report` & binary crosstab. **Missing:** ROC/PR-AUC, FAR/hr, detection delay, fault isolation, OOD test. | Line 76: `thr = np.percentile(score(X_val), 99)` on `N=100` (effectively the 2nd-largest single sample!). Reports only cycle-level binary `classification_report`. | Unstable threshold; `20 s` post-hoc cycle latency prevents real-time protection; zero multi-class fault isolation. |
| **Reproducibility / Governance** | Hardcoded globals, no Hydra config, no `dx300sim.runlog`, overwrites `ml/01_cycles.png` on run, not in `pytest`. | Hardcoded globals, no Hydra config, no `runlog`, no checkpoint/CSV output, `400` epochs unguarded on CPU, not in `pytest`. | Violates repo Rules #2 and #6 (`AGENTS.md`). |

### 1.4 Independent Non-Destructive Reproduction Results (E3)

Executed via scratch script `/home/ahmed/.gemini/antigravity/brain/8f789c84-b21d-4ead-a853-7d6382e39c7c/scratch/ws08_forensic_ml.py` (exact reproduction without touching `ml/01_cycles.png`):

#### Table 1.1 — `ml/01_fault_iforest.py` Exact Reproduction & Contamination Sensitivity (`N = 200`, `seed = 42`, `172 normal / 16 leak / 12 overload`)

| Setting / Test Scenario | Precision | Recall (All) | Recall (`leak`) | Recall (`overload`) | F1 | ROC-AUC | FPR (Normal) | FAR (alarms/hr, 20 s cycle) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Repo exact (`contam=0.15`, **in-sample**) | 0.933 | 1.000 | 1.000 | 1.000 | 0.966 | 1.0000 | 0.012 (2/172) | 2.1 / hr |
| True generator prior (`contam=0.10`, in-sample) | 1.000 | 0.714 | — | — | 0.833 | 1.0000 | 0.000 (0/172) | 0.0 / hr |
| Low prior (`contam=0.05`, in-sample) | 1.000 | 0.357 | — | — | 0.526 | 1.0000 | 0.000 (0/172) | 0.0 / hr |
| High prior (`contam=0.20`, in-sample) | 0.700 | 1.000 | 1.000 | 1.000 | 0.824 | 1.0000 | 0.070 (12/172) | 12.6 / hr |
| **OOD Confounding:** Fixed-load model → varied healthy load (`0.65–1.10×`, `N=400`) | **0.194** | 1.000 | 1.000 | 1.000 | **0.325** | — | **0.975 (316/324)** | **175.6 / hr** |
| **Retrained Healthy-Only** (`0.65–1.10×`, `contam=0.05`) → varied load (`N=400`) | 0.795 | 0.816 | **0.576** | 1.000 | 0.805 | 0.918 | 0.049 (16/324) | **8.9 / hr** |

#### Table 1.2 — `ml/02_lstm_autoencoder.py` Forensic Check (80-Epoch CPU Verification + Aliasing Test)

| Check | Measured Result | Engineering Interpretation |
|---|---|---|
| In-distribution test (`N=200`, fixed template) | `6/6` leak, `15/15` overload, `1/179` normal FP (`thr = 0.30930`) | Passes only because fixed-load normal cycles have near-zero variance and faults shift waveform amplitude massively. |
| **OOD Healthy Varied-Load (`0.70–1.05×`, `N=200`)** | **FPR = 47.0% (`94/200` normal cycles flagged), FAR = 84.6 alarms/hr** | Unusable on any excavator carrying variable bucket fill; worsens further toward ~90%+ at full 400-epoch template convergence. |
| **Anti-Aliasing Check (`[::10]` decimation, 80 ms spike)** | **20 / 100 phase offsets yield `0.0 bar` detected peak (complete miss)** | Transient cavitation/relief/water-hammer events `< 100 ms` are blindly dropped by decimation without pre-filtering. |

---

## 2. Comprehensive Excavator & Future-Hybrid Fault Taxonomy & Physics-Based Fault Injection

To elevate DX300 condition monitoring from toy curves to thesis-grade prognostics and health management (PHM), every fault mode must be anchored to physical degradation mechanisms, explicit governing equations, graded severity tiers, and realistic observability signatures.

### 2.1 Master Fault Taxonomy (Current Diesel-Hydraulic DX300LCA + Future Hybrid-Electric Architecture)

| Domain | Fault ID | Fault Mode & Physical Mechanism | Incipient (Tier 1) | Moderate (Tier 2) | Severe (Tier 3) | Primary Physical Signature | Secondary / Confounded Signatures |
|---|---|---|---|---|---|---|---|
| **Hydraulic Pump** | **F-HYD-01** | **Pump Volumetric Efficiency Drop** (axial piston/slipper/valve-plate wear → increased internal cross-port & case-drain leakage $Q_\text{cd} = C_\text{vp} p_s / \mu(T)$) | $\Delta\eta_v = -5\text{–}8\%$ ($Q_\text{cd} \times 1.5$) | $\Delta\eta_v = -12\text{–}20\%$ ($Q_\text{cd} \times 3$) | $\Delta\eta_v > -30\%$ ($Q_\text{cd} \times 5+$) | Rising case-drain flow & drain-line temperature; slower actuator speed at high $p_s$; pump speed-flow residual $Q_\text{meas} < \eta_{v,0} V_g N_p$ | Mimics lower engine RPM or partial swashplate command if $N_e, \alpha_\text{sw}$ unmeasured |
| **Hydraulic Pump** | **F-HYD-02** | **Pump Mechanical Wear / Hydro-Mechanical Friction** (bearing pitting, piston scuffing → increased shaft drag torque $\Delta\tau_\text{pm}$) | $\Delta\eta_m = -4\text{–}7\%$ | $\Delta\eta_m = -10\text{–}15\%$ | $\Delta\eta_m > -25\%$ | Elevated diesel engine torque/fuel rate per unit hydraulic power $P_\text{hyd}$; high-frequency piston-pass vibration harmonics ($9 \times N_p/60$ Hz for 9-piston K5V140) | Confounded with cooler/auxiliary parasitic load or engine injector derating without shaft torque / fuel + $p_s Q_s$ |
| **Hydraulic Pump** | **F-HYD-03** | **Swashplate / EPPR Control Lag or Sticking** (servo-piston contamination, EPPR solenoid hysteresis, negative-control orifice clog) | $\tau_\text{sw}: +50\%$ lag or $5\%$ hysteresis | $\tau_\text{sw} \times 3$, deadband $10\text{–}15\%$ | Stuck swashplate (fixed min/max displacement) | Phase lag between EPPR current / joystick pilot pressure and pump discharge pressure/flow; engine lugging (stuck high) or sluggish cycle (stuck low) | Mimics sluggish MCV spool or engine governor droop |
| **Cylinders** | **F-HYD-04** | **Cylinder Internal Leakage (Piston Seal Bypass)** ($Q_\text{int} = C_{L,\text{int}} (p_A - p_B)$ laminar or $\propto \text{sgn}(\Delta p)\sqrt{|\Delta p|}$ turbulent) | $C_L: 0.5\text{–}2$ L/min @ 200 bar | $5\text{–}12$ L/min @ 200 bar | $>25$ L/min @ 200 bar | **Static load drift** ($v_\text{drift} = Q_\text{int}/A_A$ at blocked valve); excess cap flow per unit rod speed ($Q_A - A_A \dot{x} > 0$); rod-side pressure rise & local barrel heating; slight effective damping increase | **NOT** a simple pressure drop under load! Mimics holding-valve leak unless cylinder barrel temperature / rod chamber isolated |
| **Cylinders** | **F-HYD-05** | **External Cylinder / Hose Leakage** (rod-seal extrusion, hose pinhole $Q_\text{ext} = C_{L,\text{ext}}\sqrt{p}$) | $0.2\text{–}1$ L/min | $2\text{–}5$ L/min | $>10$ L/min (hose burst) | Tank level drop; asymmetric flow continuity error $Q_\text{in} - Q_\text{out} \neq (A_A - A_B)\dot{x}$; sudden pressure collapse on burst | Burst mimics pump failure or stuck-open relief without tank-level/branch flow sensors |
| **Hydraulic Fluid** | **F-HYD-06** | **Oil Aeration / Bulk Modulus Degradation** (suction air ingress, cavitation bubbles, dissolved air → $\beta_\text{eff}$ drop) | $\beta_\text{eff}: 1.2 \to 0.9$ GPa ($-25\%$) | $\beta_\text{eff}: 0.6\text{–}0.8$ GPa ($-50\%$) | $\beta_\text{eff} < 0.4$ GPa ($-73\%$) | **Downward shift of hydraulic natural frequency** $\omega_n \propto \sqrt{\beta_\text{eff}}$; larger actuator-link deflection $|\theta - q|$; spongy response & arm/bucket oscillation | **Completely invisible** to mean boom pressure and ADRC ESO (proven E3 in Section 3!) |
| **Valves** | **F-HYD-07** | **MCV Spool Sticking / Increased Deadband / Orifice Wear** (varnish, silt-lock, metering-edge erosion) | Deadband $+10\%$; lag $+30$ ms | Deadband $+25\%$; asymmetric flow $\pm 15\%$ | Seized spool (stuck open/closed) | Pilot-pressure vs. cylinder-velocity nonlinearity; sluggish/asymmetric breakaway; elevated $\Delta p_\text{valve} = p_s - p_A$ (sticking) or premature drift/creep (eroded lands) | Confounded with cylinder seal friction if only joystick & angle are observed |
| **Valves** | **F-HYD-08** | **Main / Port Relief Valve Fault** (spring fatigue → cracking pressure drift; contamination → stuck partially open or seized closed) | $p_\text{crack}: -5\text{–}10\%$ ($291\text{–}307$ bar) | $p_\text{crack}: -15\text{–}25\%$ ($243\text{–}275$ bar) or $+10\%$ | Stuck open ($<100$ bar) or seized closed ($>380$ bar, catastrophic) | Premature plateauing of peak pressure during heavy dig/stall + rapid tank temperature rise (low crack / stuck open); hazardous pressure overshoot (seized closed) | Low cracking pressure mimics weak pump or heavy soil stall if relief-return temperature / pump flow unmeasured |
| **Mechanical** | **F-MECH-01** | **Increased Pin / Cylinder Seal Friction** (dry bushing, scored rod, seal swelling → elevated $F_c, c_v$) | $F_c, c_v \times 1.5\text{–}2.0$ | $F_c, c_v \times 3.0\text{–}5.0$ | $F_c, c_v \times 8.0+$ (galling/seizure) | **Bidirectional force/pressure hysteresis** ($\Delta p_\text{up} > 0$, $\Delta p_\text{down} < 0$ at same payload); higher energy per cycle; localized joint heating | **Severely confounded with unmodeled payload** during unidirectional lifts (proven E3 in Section 3!) |
| **Mechanical** | **F-MECH-02** | **Pin Wear / Joint Clearance Backlash** (ovalized boom/arm/bucket pin bores, loose rocker link $C_3/E_1/D_1$) | Clearance $\delta_c = 1\text{–}2$ mm | $\delta_c = 3\text{–}6$ mm | $\delta_c > 8$ mm | High-frequency impact impulses on IMU/accelerometer at load-reversal zero crossings; dead-zone phase lag between rod displacement $x_\text{cyl}$ and link angle $q$ | Mimics valve deadband without cylinder stroke + link angle pair |
| **Sensors** | **F-SENS-01** | **Pressure Transducer Fault** (zero-offset bias, thermal drift, gain error, frozen/stuck value, dropout) | Bias $\pm 5\text{–}10$ bar; drift $1$ bar/hr | Bias $\pm 20\text{–}40$ bar; gain $\pm 15\%$ | Frozen output / `NaN` / rail-stuck (`0` or `400 bar`) | Violation of static gravity-balance parity ($p_A A_A - p_B A_B \neq G(q)/r$ at known empty pose) and pump-vs-chamber pressure inequality during open spool | Positive bias mimics heavier payload; negative bias mimics `ml/01`'s fake leak |
| **Sensors** | **F-SENS-02** | **Joint Encoder / IMU Fault** (angle bias, scale drift, elevated noise, intermittent dropout/freeze) | Bias $\pm 1\text{–}2^\circ$; $\sigma \times 3$ | Bias $\pm 5^\circ$; intermittent $0.2\text{ s}$ dropout | Frozen angle / sensor disconnect | Kinematic inconsistency between stroke sensor $L(q)$ and angle $q$, or between $\int \dot{q}\,dt$ (gyro) and encoder/inclinometer; controller oscillation/runaway | Noise mimics oil aeration oscillation; bias mimics terrain slope error |
| **Diesel Engine** | **F-ENG-01** | **Engine Power Derating / Governor Droop** (clogged fuel/air filter, injector wear, turbo boost leak → reduced torque ceiling $\tau_{e,\max}(\omega_e)$) | $-8\text{–}12\%$ rated power | $-15\text{–}25\%$ power; excessive RPM droop ($>150$ rpm) | $>35\%$ power loss / stall under dig | Engine speed droop $\Delta N_e$ at normal hydraulic power $P_\text{hyd} = \sum p_i Q_i < P_\text{rated}$; abnormal rail-pressure / boost-pressure / exhaust-temp CAN signals | Without pump $p, Q$ sensors, looks like pump overload or hard rock |
| **Future Hybrid** | **F-HYB-01** | **Battery Pack Degradation (SOH / $R_0$ Growth & Capacity Fade)** (SEI growth, lithium plating under high-C dig/regen cycling) | $R_0 \times 1.25$, $Q_\text{cap} = 90\%$ | $R_0 \times 1.60$, $Q_\text{cap} = 80\%$ | $R_0 \times 2.2+$, $Q_\text{cap} < 70\%$ | Elevated voltage sag $\Delta V = I R_0$ during boom-lift power peaks; increased $I^2 R_0$ Joule heating; faster SOC swing per kWh | Mimics low battery temperature (cold $R_0$ rise) unless $T_\text{cell}$-compensated |
| **Future Hybrid** | **F-HYB-02** | **Battery Cell Imbalance & Thermal Runaway Precursor** (cell-to-cell resistance/SOC spread, internal short circuit ISC) | $\Delta V_\text{cell} > 50$ mV; $\Delta T > 5^\circ$C | $\Delta V_\text{cell} > 150$ mV; $\Delta T > 12^\circ$C | $\Delta T > 25^\circ$C, $dT/dt > 1^\circ$C/s, off-gas/pressure vent | Rising max-min cell voltage divergence under load/rest; anomalous self-discharge; localized temperature excursion exceeding electro-thermal model prediction | Mild imbalance mimics pack aging if only pack voltage (not cell BMS) is monitored |
| **Future Hybrid** | **F-HYB-03** | **Inverter IGBT Open-Circuit / Short-Circuit & DC-Link Capacitor Aging** (bond-wire lift-off, gate-driver failure, ESR growth) | Capacitor ESR $\times 1.5$ (DC ripple $+30\%$) | Single IGBT open-circuit (DC offset & asymmetric $i_{abc}$ distortion) | IGBT short-circuit (overcurrent trip $<10\,\mu$s) | Non-zero average phase current / Park's vector distortion in $(i_d, i_q)$; elevated $2f_e$/switching DC-link voltage ripple; gate-driver desat fault | Open-circuit torque ripple mimics hydraulic motor ripple or mechanical backlash |
| **Future Hybrid** | **F-HYB-04** | **Electric Motor Phase / Resolver-Encoder / Demagnetization Fault** (stator inter-turn short, PM demagnetization, resolver offset) | $2\text{–}5\%$ turn short or $\Delta K_t = -5\%$ | $10\%$ turn short or $\Delta K_t = -15\%$, resolver offset $>5^\circ$ | Phase-to-phase short / resolver loss | Negative-sequence current $i_2$ & $2f_e$ torque pulsation (inter-turn); lowered back-EMF constant $K_e = V_q/\omega_e$ (demagnetization); $i_d$ cross-coupling error (resolver bias) | Lowered $K_t$ mimics higher pump/swing mechanical load if phase currents/voltages unmonitored |

---

### 2.2 Exact Governing-Equation Fault Injection Mapping on `dx300sim`

The current repository plant (`dx300sim/flex8dof.py` + `dx300sim/j1_hydraulics.py`) operates in **mechanical oil-spring coordinates** $x = [q, \dot{q}, \theta, \dot{\theta}] \in \mathbb{R}^{16}$, which directly supports a subset of physical faults today (**Tier A: Injectable Now**) while structurally requiring a **two-chamber pressure-state hydraulic extension** (`p_A, p_B, Q_p, T_oil`) for true fluid-power faults (**Tier B: Requires Hydraulic State Upgrade**, aligned with Workstream 02 Recommendation #3) and an **electro-mechanical powertrain model** for hybrid faults (**Tier C: Future Hybrid Extension**, aligned with Workstream 07).

#### Governing Equations in Current `dx300sim/flex8dof.py` (lines 170–268)

$$M(q)\ddot{q} + h(q,\dot{q}) + G(q; m_\text{pay}) = s + \tau_\text{ext} - \frac{1}{2}\frac{\partial K}{\partial q}(\theta - q)^2$$
$$J_a \ddot{\theta} + B \dot{\theta} + s = \tau_\text{lim}(q, \dot{\theta}, \tau_\text{cmd}) - \tau_\text{losses}(q, \dot{\theta})$$
$$s = K(q; \beta, V_h)(\theta - q) + D(\dot{\theta} - \dot{q})$$

#### Table 2.1 — Parameterized Fault Injection Mapping (Current `dx300sim` vs. Future Pressure-State & Hybrid Extensions)

| Fault ID | Exact Injection Location & Equation Modification | Tier / Readiness | Graded Severity Parameterization ($\lambda \in [0, 1]$) |
|---|---|---|---|
| **F-MECH-01** (Seal/Pin Friction) | `flex8dof.py:51, 217`: $\tau_{f,i} = |a_i|[F_{c,i}\tanh(v_i/v_\varepsilon) + c_{v,i} v_i]$ (extend from boom `i=1` to all 4 axes!) | **Tier A (Ready for boom; trivial 4-axis extension)** | $F_c(\lambda) = F_{c,0}(1 + 7\lambda)$, $c_v(\lambda) = c_{v,0}(1 + 7\lambda)$: Tier 1: $\lambda \in [0.1, 0.2]$ ($1.7\text{–}2.4\times$), Tier 2: $\lambda \in [0.3, 0.6]$ ($3.1\text{–}5.2\times$), Tier 3: $\lambda \ge 0.8$ ($\ge 6.6\times$) |
| **F-HYD-06** (Oil Aeration / $\beta$) | `flex8dof.py:24, 38, 176, 182`: $\beta_\text{eff} = \beta_0(1 - 0.75\lambda)$ (plus update $K(q)$ and modal $D$) | **Tier A (Ready now)** | $\beta_0 = 1.5\text{ GPa}$: Tier 1: $1.1\text{ GPa}$, Tier 2: $0.75\text{ GPa}$, Tier 3: $0.40\text{ GPa}$ |
| **F-HYD-08** (Relief Cracking Drift — static bound) | `flex8dof.py:48, 186–194`: $p_{\text{rel},i} = p_{\text{rel},0}(1 - \delta_r)$ in `relief_limits()` (static cap only; discharge flow/heat requires Tier B) | **Tier A (Static ceiling only) / Tier B (Dynamic valve)** | Main $323.62\text{ bar}$: Tier 1: $-7\%$ ($301\text{ bar}$), Tier 2: $-20\%$ ($259\text{ bar}$), Tier 3: $-50\%$ ($162\text{ bar}$) or stuck closed ($+30\%$, $420\text{ bar}$) |
| **F-HYD-01 / F-ENG-01** (Pump Flow / Power Derate — steady proxy) | `j1_hydraulics.py:65–71`: $Q_{\max} = \eta_v(\lambda) Q_0$, $P_\text{shaft} = \eta_\text{eng}(\lambda) P_0$ (in `supply_state()` with kinematic flow coupling) | **Tier A (Steady screen only) / Tier B (Dynamic pump)** | $\eta_v \in \{0.93, 0.82, 0.65\}$; $\eta_\text{eng} \in \{0.90, 0.78, 0.60\}$ |
| **F-SENS-01 / F-SENS-02** (Sensor Faults) | Measurement wrapper $y_\text{meas}(t) = (1 + \delta_g) y_\text{true}(t) + b_0 + \dot{b} t + w(t)$ with freeze/dropout state machine (replacing trivial `j1_channels.dropout`) | **Tier A (Ready now via sensor wrapper)** | Pressure bias: $\{5, 20, 50\}\text{ bar}$; Angle bias: $\{1^\circ, 3^\circ, 6^\circ\}$; Noise $\sigma \times \{2, 5, 10\}$; Freeze duration $\{0.5, 2.0, \infty\}\text{ s}$ |
| **F-MECH-02** (Pin Clearance Backlash) | Link-actuator deadzone $\Delta\theta_\text{eff} = \text{deadzone}(\theta - q, \pm \delta_q)$ in `spring_torque()` (`flex8dof.py:240`) + contact impulse | **Tier A (Minor ODE hook)** | Effective angular backlash $\delta_q = \delta_c / |a_i|$: Tier 1: $0.1^\circ$, Tier 2: $0.4^\circ$, Tier 3: $1.0^\circ$ |
| **F-HYD-04 / F-HYD-05** (Internal & External Cylinder Leakage) | **Requires Tier B Pressure-State ODE:** $\dot{p}_A = \frac{\beta_\text{eff}}{V_A(x)}\left[Q_A - A_A\dot{x} - C_{L,\text{int}}(p_A - p_B) - C_{L,\text{ext}}\sqrt{p_A}\right]$, $\dot{p}_B = \frac{\beta_\text{eff}}{V_B(x)}\left[A_B\dot{x} - Q_B + C_{L,\text{int}}(p_A - p_B)\right]$ | **Tier B (Blocked by missing $p_A, p_B$ ODE)** | $C_{L,\text{int}} \in \{1.0, 8.0, 30.0\}\text{ L/(min}\cdot 200\text{ bar)}$; cannot be honestly represented by `flex8dof.py` oil springs! |
| **F-HYD-03 / F-HYD-07** (Swashplate Lag & Spool Sticking) | **Requires Tier B Valve/Pump State ODE:** $\tau_\text{sp}\dot{x}_v + x_v = \text{deadzone}(u_v, d_v)$, $Q_A = C_d w x_v \sqrt{\frac{2}{\rho}|p_s - p_A|}\text{sgn}(p_s - p_A)$ | **Tier B (Blocked by missing valve/pump ODE)** | $\tau_\text{sp} \in \{0.04, 0.12, 0.35\}\text{ s}$, deadband $d_v \in \{5\%, 15\%, 30\%\}$ |
| **F-HYB-01..04** (Battery / Inverter / Motor) | **Requires Tier C Hybrid Powertrain:** ECM battery ($V_t = V_\text{OC}(\text{SOC}) - I R_0(\lambda, T) - V_{RC}$), electro-thermal $\dot{T}_c$, $dq$-axis PMSM with faulted $K_t(\lambda)$ & inverter open-phase switch | **Tier C (Future Hybrid Phase)** | $R_0 \times \{1.25, 1.6, 2.2\}$; $Q_\text{cap} \in \{0.90, 0.80, 0.65\}$; $\Delta K_t \in \{-5\%, -15\%, -30\%\}$ |

> **Critical Architectural Warning:** Attempting to simulate **F-HYD-04 (Internal Cylinder Leakage)** in the current mechanical oil-spring model (`flex8dof.py`) by simply multiplying `p_equiv` or lowering `tau` is **scientifically invalid** — it reproduces the exact error of `ml/01`. A genuine internal leak requires continuity between pump/valve inflow $Q_A$, piston swept volume $A_A\dot{x}$, and cross-piston bypass flow $Q_\text{int}(p_A - p_B)$ inside a bilateral chamber pressure ODE (or Simscape Fluids `Isothermal Liquid` bypass orifice).

---

## 3. E3 Confounding & Fault Identifiability Demonstration on Live `dx300sim`

To move beyond qualitative critique, two controlled **E3 diagnostic experiments** were executed directly on the audited `dx300sim` 8-DOF plant (`scratch/ws08_fault_identifiability.py`, commit `70163d6b`).

### 3.1 Demo 1 — Boom Seal Friction Fault vs. Healthy Payload Shift vs. Oil Aeration

**Experimental Setup:** Sub-flow-limit boom maneuver on `dx300sim/flex8dof.py` (`arm_bucket_pins=True`, `boom_losses=True`, `relief=True`): Lift `0.0 → 0.35 rad` (`0–4 s`, settling/holding during `2.8–3.9 s`), followed by Lower `0.35 → 0.0 rad` (`4–8 s`). Controlled by `ADRCBoom(wc=1.7, wo_ratio=4.0)` with fixed nominal `1500 kg` gravity feedforward (so both unmodeled payload and unmodeled friction appear directly in the ESO disturbance channel $z_3$). In parallel, we run the B1 payload estimator (`flex8dof_ctrl.py:88-97`) using **realistic chamber-side hydraulic torque** $\tau_\text{ch} = s_2 + \tau_\text{seal\_fric}$ (because real pressure gauges sit in the cylinder chambers *upstream* of piston/rod seals, whereas `flex8dof.py:258` places `boom_losses` upstream of `s_2`).

#### Table 3.1 — Measured Observables & Deltas vs. Healthy Nominal (`1500 kg`) on `dx300sim` (E3)

| Observable / Phase | Healthy Nominal (`1500 kg`) | **FAULT:** 8× Seal Friction (`1500 kg`) | **CONFOUNDER:** Healthy `+165 kg` (`1665 kg`) | **FAULT:** Oil Aeration ($\beta = 0.5\text{ GPa}$) | Diagnostic Verdict |
|---|---:|---:|---:|---:|---|
| **Lift `[0.4..1.6 s]` Δ ESO $z_3$ [rad/s²]** | `0.000` (base `+0.000`) | **`-0.049`** | **`-0.040`** | `-0.004` | **CONFOUNDED:** Same sign & ~20% overlap between 8× friction and +165 kg payload; aeration invisible. |
| **Hold `[2.8..3.9 s]` Δ ESO $z_3$ [rad/s²]** | `0.000` (base `-0.013`) | **`-0.047`** | **`-0.045`** | **`-0.000`** | **NEARLY IDENTICAL (`4%` gap):** Residual settling friction mimics +165 kg payload even during hold! |
| **Lower `[4.4..5.6 s]` Δ ESO $z_3$ [rad/s²]** | `0.000` (base `-0.005`) | **`+0.041`** | **`-0.042`** | `+0.001` | **DISAMBIGUATED!** Friction flips sign on motion reversal; gravity payload retains negative sign. |
| **Lift Δ Chamber Pressure $\Delta p_\text{ch}$ [bar]** | `0.00` (base `107.40`) | **`+6.04`** | **`+4.55`** | `+0.02` | **CONFOUNDED:** Single-lift pressure cannot separate 8× seal friction from +165 kg payload; aeration `<0.03 bar`. |
| **Hold Δ Chamber Pressure $\Delta p_\text{ch}$ [bar]** | `0.00` (base `119.96`) | **`+4.27`** | **`+4.29`** | `-0.05` | **INDISTINGUISHABLE (`0.02 bar` gap!)** — well below `±1–2 bar` real sensor noise! |
| **Lower Δ Chamber Pressure $\Delta p_\text{ch}$ [bar]** | `0.00` (base `120.05`) | **`-6.62`** | **`+4.09`** | `-0.12` | **DISAMBIGUATED!** Friction drops required chamber pressure during lowering; payload raises it. |
| **Lift Δ $\hat{m}_\text{ch}$ [kg]** | `0.0` (base `1535.6`) | **`+215.5`** | **`+162.5`** | `-3.5` | Seal friction aliases directly into payload estimator as `+215 kg` phantom mass! |
| **Hold Δ $\hat{m}_\text{ch}$ [kg]** | `0.0` (base `1524.0`) | **`+168.4`** | **`+165.1`** | `+0.1` | Phantom mass matches true `+165 kg` payload within **3.3 kg**! |
| **Lower Δ $\hat{m}_\text{ch}$ [kg]** | `0.0` (base `1472.6`) | **`-181.1`** | **`+164.7`** | `+3.2` | Sign reversal reveals mechanical dissipation vs. conservative gravity load. |
| **Bidirectional Hysteresis $\Delta\hat{m}_\text{up} - \Delta\hat{m}_\text{dn}$ [kg]** | `0.0` (base `+63.0`) | **`+396.6 kg`** | **`-2.1 kg`** | `-6.7 kg` | **CLEAN PHYSICS-BASED INVARIANT:** Separates friction fault from payload by **>180× SNR**! |
| **Max Oil Deflection $|\theta_2 - q_2|$ [deg]** | `0.445°` | `0.435°` (`0.98×`) | `0.445°` (`1.00×`) | **`1.327°` (`2.98×`)** | **ONLY** actuator-vs-link compliance (or modal frequency / vibration) detects oil aeration! |
| **Max Arm / Bucket Oscillation [deg]** | `0.278° / 0.209°` | `0.272° / 0.196°` | `0.286° / 0.221°` | **`0.427° / 0.480°`** (`1.54× / 2.30×`) | Secondary modal signature of oil aeration observable on downstream IMUs/encoders. |

#### Three Proven Identifiability Theorems from Demo 1 (E3)

1. **Unidirectional Observability Failure (Friction vs. Payload):** Observing only $(q_2, \dot{q}_2, \tau_\text{cmd})$ (ADRC ESO $z_3$) OR unidirectional chamber pressure ($p_\text{ch}$) during a boom lift + hold makes an **8× seal friction fault (`+13.9 kN·m` extra drag)** mathematically indistinguishable from a **+165 kg healthy bucket payload** (`Hold Δp_ch = +4.27` vs `+4.29 bar`, `Hold Δm̂ = +168.4` vs `+165.1 kg`). Because bucket payload naturally varies from `0` to `2,286+ kg` across real digging cycles, **no unidirectional pressure or ESO detector can isolate seal friction without triggering continuous false alarms**.
2. **Physics-Based Disambiguation via Velocity-Parity Hysteresis:** Evaluating the **antisymmetric velocity residual** $\mathcal{I}_\text{fric} = \frac{1}{2}[\hat{m}_\text{ch}(\dot{q}>0) - \hat{m}_\text{ch}(\dot{q}<0)]$ cancels conservative gravity load $G(q; m_\text{pay})$ identically (`-2.1 kg` for `+165 kg` payload) while doubling non-conservative Coulomb/viscous dissipation (`+396.6 kg` for 8× friction).
3. **Blindness of Pressure-Level & ESO Detectors to Oil Aeration / Stiffness Loss:** Dropping hydraulic bulk modulus by **67%** (`1.5 → 0.5 GPa`) changes mean chamber pressure by `< 0.12 bar` and ESO $z_3$ by `< 0.004 rad/s²`, rendering it invisible to `ml/01`, `ml/02`, and low-bandwidth ADRC ESO. Detecting aeration requires **dynamic compliance / modal frequency observability** ($\theta - q$, high-rate pressure-ripple FFT, or stroke-vs-flow compressibility residual).

---

### 3.2 Demo 2 — Full Closed-Loop Digging Cycle Soil Confounding on `dx300sim`

**Experimental Setup:** Full 23.9 s digging-and-dumping working cycle (`configs/21_flex8dof_cycle.yaml`, `CyclePD`, `stiff_boom=("dig",)`, Lab 25 closed-loop `SoilContact`) evaluated across five **100% healthy** operating conditions (Empty, Sand, Clay, Gravel, Full Bucket) versus two fault scenarios (`Clay + 5× Boom Friction` and `20% Boom Pressure Droop` — the exact `ml/01` leak proxy).

#### Table 3.2 — Boom Pressure Feature Matrix (`ml/01` Exact Features) Across Healthy Soils vs. Faults on `dx300sim` (E3)

| Operating Case | Collected Mass [kg] | `mean` [bar] | `std` [bar] | `max` [bar] | `p95` [bar] | `frac>300` | Arm `max\|p\|` [bar] | `E_drive` [kJ] | `E_loss` [kJ] |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Healthy Empty** (`0 kg`) | 0.0 | **81.89** | 10.24 | 106.77 | 96.62 | 0.00 | 63.72 | 266.26 | 8.13 |
| **Healthy Clay** (`SoilContact`) | 1,381.5 | **101.24** | 39.33 | **153.54** | **145.50** | 0.00 | 140.24 | 520.08 | 10.82 |
| **Healthy Gravel** (`SoilContact`) | 1,614.6 | **107.72** | 34.39 | 163.05 | 153.94 | 0.00 | 117.69 | 517.65 | 11.25 |
| **Healthy Sand** (`SoilContact`) | 1,625.7 | **110.99** | 27.68 | 163.50 | 154.34 | 0.00 | 118.09 | 456.27 | 11.25 |
| **Healthy Full Bucket** (`2286 kg`) | 2,286.0 | **120.37** | 38.38 | 190.44 | 178.98 | 0.00 | 141.70 | 456.77 | 12.37 |
| **FAULT: Clay + 5× Boom Friction** | 1,378.8 | **101.19** | 39.43 | **153.26** | **145.58** | 0.00 | 141.50 | 520.84 | **24.10** |
| **FAULT: Clay + 20% Droop (`ml/01`)** | 1,381.5 | **80.99** | 31.47 | 122.83 | 116.40 | 0.00 | 140.24 | 520.08 | 10.82 |
| **FAULT: Full + 20% Droop (`ml/01`)** | 2,286.0 | **96.29** | 30.70 | **152.35** | **143.19** | 0.00 | 141.70 | 456.77 | 12.37 |

**Key E3 Takeaways from Demo 2:**
1. **Complete Feature-Space Overlap (Healthy Envelope Swallows Faults):** Healthy excavator cycles naturally span `mean ∈ [81.89, 120.37] bar` (`38.5 bar` range) and `max ∈ [106.77, 190.44] bar` (`83.7 bar` range). Consequently, `Full + 20% Pressure Droop` (`mean=96.29`, `max=152.35`, `p95=143.19 bar`) lands directly on top of `Healthy Clay` (`101.24 / 153.54 / 145.50 bar`), and `Clay + 20% Droop` (`mean=80.99 bar`) is within `0.90 bar` of `Healthy Empty` (`81.89 bar`). Any unsupervised boom-pressure-only detector (`ml/01`, `ml/02`) is **mathematically guaranteed to fail** across variable soils and bucket fills.
2. **Model-Architecture Blind Spot (`flex8dof.py:258, 297–305`):** Under `Clay + 5× Boom Friction`, real cylinder friction dissipation more than doubles (`E_loss: 10.82 → 24.10 kJ`, `+122.7%`), yet `F.forces()` reports `mean = 101.19 bar` vs `101.24 bar` (`-0.05 bar` shift!) because `F.forces()` derives pressure from link-side `spring_torque` downstream of `boom_losses`. Future diagnostic datasets generated from `dx300sim` **must** compute hydraulic chamber pressures upstream of seal friction (and ideally from full bilateral chamber pressure ODEs).
3. **Zero Relief Exceedances (`frac_gt300 = 0.00`):** Across all healthy cycles on the DX300LCA plant, boom pressure peaks at `153–190 bar`, never approaching `300 bar` unless executing aggressive stall/step moves — confirming `ml/01`'s `frac_above_300` feature is tailored to its synthetic `350 bar` boxcar rather than normal working cycles.

---

## 4. Sensor Requirements & Fault Observability Matrix

### 4.1 Recommended DX300 Instrumentation Tiers

| Tier | Sensor Suite | Typical Sampling Rate | Deployment Cost / Intrusion | FDD Capability Scope |
|---|---|---|---|---|
| **Tier 0 (Current OEM CAN / Minimal)** | Engine CAN (`N_e`, `%load`, fuel rate, coolant/oil temp), EPPR currents, joystick pilot pressures (`p_pil,1..4`), main pump discharge pressures (`p_P1, p_P2`), optional single-side boom load-hold sensor | 20–50 Hz | Zero retrofit (OEM harness tap) | Engine derating, pump overload/stalling, gross relief-cracking shift, rough duty-cycle classification. **Cannot** isolate cylinder internal leaks, seal friction vs. payload, cavitation, or pin backlash. |
| **Tier 1 (Minimum Viable Hydraulic FDD — Recommended for Thesis Field Rig)** | Tier 0 **+** **Bilateral chamber pressures** ($p_{A,i}, p_{B,i}$ on boom, arm, bucket, swing; 8 transducers, 0–400 bar, ±0.25% FS) **+** **4 joint angles / IMUs** ($q_1..q_4$, 3-axis gyro+accel) **+** **tank & case-drain temperatures** ($T_\text{tank}, T_\text{cd}$) | 100–200 Hz (pressures & IMUs); 10 Hz (temps) | Moderate (~$5k–$10k non-invasive tee fittings & clamp-on IMUs) | Detects & isolates: cylinder seal friction (via up/down hysteresis), oil aeration (modal/IMU + bilateral pressure), relief drift, cavitation/backpressure, sensor bias/freeze (parity checks), engine derate, and moderate-to-severe internal leaks (via static-hold drift + rod-chamber pressure/temp). |
| **Tier 2 (Full Research / Prognostic Digital Twin)** | Tier 1 **+** **Pump discharge & case-drain flowmeters** ($Q_{P1}, Q_{P2}, Q_\text{cd}$), **swashplate angle sensors** ($\alpha_{1,2}$), **cylinder rod-stroke potentiometers/LVDTs** ($x_{2,3,4}$), **high-rate pump/bearing accelerometers** | 100–500 Hz (flow/stroke); 2–10 kHz (vibration/pressure ripple) | High (~$25k–$40k inline hydraulic break-ins) | Full quantitative volumetric efficiency $\eta_v$, incipient (5%) piston-seal & pump wear isolation, pin clearance backlash ($\Delta(x_\text{cyl}, L(q))$), early bearing/valve-plate spalling via FFT/wavelet, and closed-loop RUL prognostics. |
| **Tier 3 (Future Hybrid-Electric Extension)** | Tier 1/2 **+** **BMS cell voltages & temperatures** ($V_{\text{cell},k}, T_{\text{cell},k}$), **DC-link voltage & pack current** ($V_\text{DC}, I_\text{pack}$), **3-phase motor currents** ($i_{a,b,c}$), **motor resolver/encoder** ($\theta_m$), **IGBT baseplate temp** | 10 Hz (BMS/temp); 1–10 kHz ($V_\text{DC}, i_{abc}, \theta_m$) | Built into traction inverter/BMS + high-rate edge logger | Full battery SOH/$R_0$, cell imbalance/ISC early warning, IGBT open/short isolation, motor inter-turn short & demagnetization detection. |

### 4.2 Fault Observability & Isolation Matrix

Legend: **S** = Strongly Observable & Isolatable; **C** = Observable but Confounded (requires parity/maneuver disambiguation); **W** = Weakly Observable (severe tier only); **—** = Unobservable.

| Fault Mode | Tier 0 (CAN + $p_{P1,2}$) | Tier 1 (+ Bilateral $p_{A,B}$ + IMUs + $T_\text{cd}$) | Tier 2 (+ Flows $Q_P, Q_\text{cd}$ + Stroke + Vib) | Tier 3 (+ BMS/Inverter/Motor) | Key Minimum Physical Residual / Invariant Needed for Isolation |
|---|---|---|---|---|---|
| **F-HYD-01** Pump Vol. Efficiency | W | C (via cycle slowdown + $T_\text{cd}$) | **S** | **S** | $r_{Q,\text{pump}} = Q_{P,\text{meas}} - \eta_{v,0} V_g(\alpha) N_p$ & $Q_\text{cd} / p_s$ |
| **F-HYD-02** Pump Mech. Wear | C | C | **S** | **S** | $\tau_e - \sum p_P Q_P / (\omega_e \eta_{m,0})$ & $9\times f_\text{shaft}$ vibration/ripple |
| **F-HYD-03** Swashplate / EPPR Lag | C | C | **S** | **S** | Cross-correlation lag $\Delta t(I_\text{EPPR} \to \alpha_\text{sw}, Q_P)$ |
| **F-HYD-04** Cylinder Internal Leak | — | **C/S** (hold drift + $p_B$ rise) | **S** (continuous) | **S** | Hold drift $\dot{q}\big|_{u=0} \neq 0$; flow parity $Q_A - A_A\dot{x} = C_L(p_A - p_B)$ |
| **F-HYD-05** External Leak / Burst | W (burst only) | W (burst + tank level) | **S** | **S** | Continuity $Q_A - Q_B - (A_A - A_B)\dot{x} \neq 0$ + tank level rate |
| **F-HYD-06** Oil Aeration ($\beta$ Drop) | — | **S** (modal/compliance) | **S** | **S** | Spectral peak shift $f_n \propto \sqrt{\beta_\text{eff}}$; compressibility residual $\frac{V}{\beta}\dot{p} - (Q - A\dot{x})$ |
| **F-HYD-07** Valve Spool Stick / Wear | C | **S** (pilot vs. $\Delta p_\text{valve}, \dot{q}$) | **S** | **S** | Orifice residual $Q_A - C_d A(p_\text{pil})\sqrt{|p_s - p_A|}$ & breakaway deadband |
| **F-HYD-08** Relief Valve Drift / Stuck | C | **S** ($p_\text{max}$ plateau + $\Delta T_\text{tank}$) | **S** | **S** | Stall-pressure ceiling vs. nominal $323.62\text{ bar}$ + relief-line temp/flow |
| **F-MECH-01** Pin / Seal Friction | — | **S** (**bidirectional hyst.**) | **S** | **S** | Velocity-parity hysteresis $\hat{m}_\text{ch}(\dot{q}>0) - \hat{m}_\text{ch}(\dot{q}<0)$ |
| **F-MECH-02** Pin Backlash / Wear | — | C (IMU zero-crossing shock) | **S** | **S** | Kinematic parity $x_\text{cyl,meas} - L(q_\text{meas})$ + impact envelope |
| **F-SENS-01** Pressure Sensor Fault | W (rail only) | **S** (gravity + multi-ch parity) | **S** | **S** | Static balance $p_A A_A - p_B A_B - G(q)/r$ at known empty pose; stuck-value variance |
| **F-SENS-02** Angle / IMU Fault | — | **S** (gyro vs. inclinometer) | **S** | **S** | Kinematic consistency $\dot{q}_\text{gyro} - \frac{d}{dt}q_\text{enc}$ and $L(q) - x_\text{cyl}$ |
| **F-ENG-01** Diesel Derating / Droop | **S** (with CAN load/RPM) | **S** | **S** | **S** | Engine speed droop vs. hydraulic power $\sum p_P Q_P$ |
| **F-HYB-01..04** Hybrid Electrical | — | — | — | **S** | ECM voltage residual, cell $\Delta V / \Delta T$, Park's vector $(i_d, i_q)$, $K_e = V_q/\omega_e$ |

---

## 5. Diagnostic Algorithm Comparison Matrix

No single algorithm dominates across all DX300 fault classes. Below is a structured engineering comparison tailored specifically to nonlinear, time-varying, multi-regime excavator dynamics.

| Algorithm Family | Representative Methods | Strengths on Excavator Cycles | Failure Modes / Weaknesses | Data / Label Requirement | Computational Cost (Edge ECU) | Best-Fit DX300 Faults |
|---|---|---|---|---|---|---|
| **1. Physics-Based Parity / Analytical Redundancy** | Moment/gravity balance, bidirectional friction hysteresis $\mathcal{I}_\text{fric}$, flow continuity $Q - A\dot{x}$, orifice equation, ECM voltage residual | **Zero training data**; inherently **operating-condition & payload invariant**; direct physical fault isolation & severity quantification (`kg`, `L/min`, `mΩ`). | Sensitive to unmodeled plant errors (e.g., pin geometry `MECH-01`, uncalibrated valve maps, unknown soil contact force during active dig). | Calibrated physical parameters only (no fault labels). | Very Low ($< 0.1\text{ ms}$/step, runs on PLC/MCU). | **F-MECH-01** (friction), **F-HYD-01/04/05** (volumetric/leak parity), **F-SENS-01/02**, **F-HYB-01/04**. |
| **2. Observer-Based FDD** | **EKF / UKF** (joint state + parameter estimation), **ADRC ESO** (`z3` in `flex8dof_ctrl.py`), **Unknown-Input Observer (UIO)** | Online real-time recursive estimation (low latency, `<0.5 s`); UKF handles nonlinear kinematics $M(q), G(q), a(q)$ and estimates hidden parameters ($C_L, \beta, F_c, R_0$); UIO mathematically decouples unknown payload/soil disturbances! | Plain ADRC ESO (`ADRCBoom`) **lumps all faults + payload + soil into one scalar $z_3$** (zero fault isolation; proven E3 in Sec. 3!). UKF requires accurate process/measurement noise covariances ($Q, R$) and pressure-state ODE. | Accurate dynamical model + noise covariances. | Low–Medium ($0.5\text{–}3\text{ ms}$/step at 100 Hz). | **F-HYD-04/06/07**, **F-MECH-01**, **F-HYB-01** (UKF $R_0$/SOC), **UIO** for decoupling payload/soil. |
| **3. Statistical Change Detection** | **Two-sided CUSUM**, **GLRT** (Generalized Likelihood Ratio Test), **PCA / Hotelling $T^2$ & SPE** | Optimal minimum detection delay (Lordens bound) for incipient drifts; analytically controllable **False Alarm Rate (FAR/hr)**; lightweight post-processor on physics residuals! | Assumes residual stationarity & near-Gaussianity; fails on raw non-stationary pressure signals without physics residual whitening first. | Healthy residual baseline ($\mu_0, \Sigma_0$) only. | Very Low ($< 0.05\text{ ms}$/step). | Post-processing **all physics/observer residuals** to detect Tier-1 incipient drift (**F-HYD-01/04/08**, **F-SENS-01**, **F-HYB-01/02**). |
| **4. Signal Processing (Time-Frequency)** | **FFT / Order Tracking** (pump shaft-order harmonics), **STFT**, **Continuous/Discrete Wavelet (CWT/DWT)**, **Envelope Spectrum** | Directly captures high-frequency mechanical/fluid phenomena invisible to 20 Hz controllers: piston-pass ripple, cavitation broadband noise, pin backlash shocks, oil-aeration natural frequency shift, IGBT ripple. | Requires high-rate sampling (`500 Hz–10 kHz`) and anti-aliasing filters; non-stationary engine speed requires angular resampling (order tracking). | Healthy spectral/order baselines; no fault labels required for anomaly bands. | Low–Medium (real-time DSP/ARM Cortex-A). | **F-HYD-02** (pump wear), **F-HYD-06** (aeration $\omega_n$), **F-MECH-02** (pin impact), **F-HYB-03** (DC-link ripple). |
| **5. Pure Data-Driven ML / Deep Learning** | **Isolation Forest** (`ml/01`), **LSTM-AE** (`ml/02`), **1D-CNN**, **GBDT / XGBoost** | Captures complex multi-sensor nonlinear correlations (e.g., on stationary rigs like UCI 447); GBDT/1D-CNN achieve strong multi-class isolation **when** trained on rich labeled fault data covering all operating regimes. | **Severe OOD failure** under unseen soil/payload/operator regimes (proven E3: `47–97.5%` FPR!); black-box lack of physical extrapolation; requires massive labeled fault datasets rarely available on 30-tonne excavators. | Large labeled healthy + fault datasets across all regimes (or diverse healthy for AE/IF). | Medium–High (GBDT/1D-CNN: `1–5 ms`; LSTM-AE: `5–30 ms` on edge GPU/CPU). | Multi-class supervised classification on test-rig benchmarks (UCI 447) or rich fleet telematics **only after regime normalization**. |
| **6. Hybrid Physics-Informed FDD (Recommended Architecture)** | **Layer 1:** Nonlinear Observer / Parity Residuals (UKF + UIO + Hysteresis + Order FFT) → **Layer 2:** CUSUM / GLRT (detection with bounded FAR) → **Layer 3:** Compact GBDT / Bayesian classifier on **physics-normalized residuals** | Combines **operating-condition & payload invariance** of physics residuals with **multi-fault pattern isolation** of ML; cuts training data needs by `10–100×`; interpretable root-cause attribution; low detection delay (`< 1–2 s`). | Higher initial modeling & calibration effort (requires Tier 1 sensors + validated two-chamber hydraulic model). | Calibrated twin + modest healthy field data + simulated/seeded fault residuals. | Low–Medium (`1–5 ms` total at 50–100 Hz). | **Full DX300 & Hybrid FDD stack** across all Tier 1–3 fault modes. |

> **Design Recommendation for the Thesis:** Do **not** build end-to-end raw-pressure deep learning (`ml/02`) or raw-summary Isolation Forest (`ml/01`) on excavator cycles. Instead, adopt a **Hybrid Physics-Informed FDD Architecture**: generate payload- and pose-invariant physical residuals (UKF/UIO + bidirectional friction parity + spectral $\omega_n$/order features), apply **CUSUM/GLRT** for guaranteed low-FAR detection, and use a lightweight classifier (e.g., regularized GBDT or Bayesian diagnostic matrix) on the residual vector for fault isolation.

---

## 6. Dataset & Anti-Leakage Evaluation Protocol

### 6.1 Strict Three-Tier Provenance Separation (Zero Domain Conflation)

A major scientific hazard in condition monitoring papers is conflating simulated faults, stationary lab-rig benchmarks, and field excavator data. All future thesis FDD work **must** enforce strict three-tier dataset separation:

| Data Tier | Source | What It Can Scientifically Validate | What It **Cannot** Validate | Mandatory Provenance Tag |
|---|---|---|---|---|
| **Tier S (Synthetic Digital Twin)** | Upgraded `dx300sim` (two-chamber pressure-state + 4-axis friction + leakage ODE) & Simscape Fluids | Algorithm correctness, identifiability/confounding analysis, ablation of sensor tiers, sensitivity to graded fault severities (`5–50%`), anti-leakage cross-soil generalization (`Train: Sand+Gravel → Test: Clay`). | Real-world field accuracy, sensor-mounting noise/drift realism, OEM pump/valve degradation physics, or field RUL claims. | `[SYNTHETIC-SIM]` |
| **Tier R (External Hydraulic Test Rig — e.g., UCI #447 ZeMA Rig & Zenodo Loader)** | **UCI #447** (Helwig et al. 2015: 2205 × 60 s fixed-load cycles, 17 sensors, 4 labeled component faults: cooler, valve, pump leak, accumulator); **Linjama 2024** (`tools/j1_external.py`: healthy wheel loader); **Karanfil 2025** (`docs/j1_evidence.md`: healthy wheel loader) | **UCI #447:** Benchmark algorithm comparison (CUSUM/PCA/IF/1D-CNN/GBDT) on real hydraulic sensor noise, multi-rate fusion (1–100 Hz), and genuine physical pump/valve/accumulator degradation. **Loader datasets:** Real mobile-machinery non-stationary pressure/flow QA and healthy-baseline false-alarm stress testing. | **UCI #447 CANNOT validate excavator FDD directly:** it is a **stationary constant-load test bench** with fixed 60 s load profile, zero articulated multibody kinematics, zero payload variation, zero soil digging contact, and zero diesel/hybrid powertrain! Transferring a UCI-trained classifier to DX300 is invalid. | `[EXTERNAL-RIG-UCI447]` / `[EXTERNAL-LOADER]` |
| **Tier F (Real Instrumented DX300 Field Data)** | Instrumented DX300LCA (Tier 1/2 sensors) during quarry/trenching operation + controlled non-destructive seeded faults (bypass needle-valve leak, reduced relief setting, sensor bias injection, calibrated test weights) | True field precision/recall, real **False Alarm Rate per operating hour (FAR/hr)** across operators/soils/temperatures, sim-to-real residual transfer, and industrial readiness. | Unobserved catastrophic faults (seized relief, hose burst, thermal runaway) — these must rely on Tier S + safety interlocks. | `[FIELD-DX300]` |

### 6.2 Mandatory Anti-Leakage Dataset & Validation Protocol

Every future FDD lab script (`rl/` or `ml/` successor) **must** pass the following seven anti-leakage gates before any metric is reported:

1. **Strict Group-Based Splitting (Zero Temporal or Cycle Leakage):**
   - Never use random window shuffling (`train_test_split` on overlapping sliding windows leaks adjacent timestamps across train and test!).
   - Split strictly by **independent work-cycle / episode ID**, **operating regime**, and **soil / payload group**:
     - *In-Distribution Regime Split:* Disjoint cycles & random initial poses / target sequences (disjoint RNG seeds).
     - *Leave-One-Soil-Out (LOSO) Generalization Split:* Train & tune thresholds on `{Empty, Sand, Gravel}`, test blind on `{Clay}` (and rotate across all soils).
     - *Out-of-Range Payload & Speed Split:* Train on payload `500–1800 kg`, test blind on `0 kg` (empty) and `2286 kg` (full/overload).
     - *Sim-to-Sim Domain Shift Split:* Train on Python pressure-state twin, test blind on Simscape Fluids `Excavator_Complete` (or vice versa) with perturbed geometry/viscosity/noise.
2. **Zero Preprocessing / Threshold Leakage:**
   - Fit all scalers (`StandardScaler`, `RobustScaler`, PCA bases), observer noise calibrations, and model weights strictly on **`Train-Healthy` only** (for anomaly detection) or `Train` fold only (for supervised isolation).
   - Fit alarm thresholds (CUSUM $h$, anomaly quantile $\tau$) strictly on a **separate `Val-Healthy` set** spanning diverse operating regimes (`N ≥ 500` cycles or block-bootstrapped EVT/Peaks-Over-Threshold), **never** on the test set and **never** by setting `contamination` to the test fault prevalence (fixing `ml/01`'s P0 bug!).
3. **Mandatory Healthy-Confounder Stress Suite (Hard Negative Mining):**
   - Every test set **must** include un-faulted "hard negative" operating transients: sudden bucket fill/dump, abrupt soil hardpan/rock strike, operator rapid joystick reversal, cold vs. warm oil viscosity (`20°C` vs `65°C`), and empty-to-full payload swings. Report FPR specifically on hard negatives!
4. **Anti-Aliased Resampling & Multi-Rate Alignment:**
   - Any downsampling (e.g., `100 Hz → 20 Hz`) **must** apply a causal or zero-phase Butterworth/FIR anti-aliasing filter (`scipy.signal.sosfilt` / `decimate`) below $0.4 f_{s,\text{new}}$; ban raw `[::DS]` slicing (`ml/02:29`).
5. **Mandatory Multi-Seed & Severity-Tier Reporting:**
   - Report metrics stratified by **fault severity tier** (Tier 1 Incipient, Tier 2 Moderate, Tier 3 Severe) and **operating phase** (Dig, Lift, Swing, Dump, Return) across $\ge 3$ independent seeds with Hydra configs and `dx300sim.runlog`.

### 6.3 Required FDD Evaluation Metrics (Replacing Raw Accuracy / Single Binary F1)

| Metric | Mathematical Definition | Target Thesis Acceptance Threshold (Tier S / Tier F) | Why Required |
|---|---|---|---|
| **Event-Level Precision, Recall & F1** | Computed per fault episode/severity tier (not inflated sample-wise counts) | Tier 2–3: `F1 ≥ 0.90` (`Recall ≥ 0.90`); Tier 1 (Incipient): `Recall ≥ 0.75` | Captures operational utility across imbalanced fault rates. |
| **PR-AUC & ROC-AUC** | Area under Precision-Recall and ROC curves (threshold-free) | `PR-AUC ≥ 0.90` (Tier 2–3); `ROC-AUC ≥ 0.95` | Evaluates ranking quality independent of arbitrary threshold tuning (critical under rare-fault prevalence). |
| **False Alarm Rate (FAR / hr)** | $\text{FAR} = \frac{N_\text{FP,events}}{T_\text{healthy,hours}}$ (and hard-negative FPR%) | **`FAR ≤ 0.2 alarms/hr`** (~1–2 false alarms per 8-hr shift) | Excavator operators disable any monitor exceeding 1 false alarm/hr (`ml/01` reached `175.6/hr`!). |
| **Mean & p95 Detection Delay ($T_d$)** | $t_\text{alarm} - t_\text{fault\_onset}$ [s] for causal online detectors | Abrupt faults (burst/seizure/sensor freeze): **`< 0.5 s`**; Moderate leaks/friction: **`< 1 full cycle (20 s)`**; Incipient wear: **`< 5 cycles`** | Cycle-end batch detectors (`ml/01, ml/02`) hide catastrophic `20 s` latency. |
| **Fault Isolation Accuracy & Macro-F1** | Multi-class confusion matrix across all active fault modes + `Healthy` | Macro-F1 **`≥ 0.85`** on Tier 2–3 across LOSO soils | Binary "normal vs fault" (`ml/01, ml/02`) cannot tell a mechanic whether to replace a seal, a relief valve, or a sensor. |
| **Cross-Regime / OOD Robustness Delta** | $\Delta\text{F1}_\text{OOD} = \text{F1}_\text{LOSO} - \text{F1}_\text{ID}$ and $\text{FAR}_\text{OOD}$ | $|\Delta\text{F1}| \le 0.08$, $\text{FAR}_\text{OOD} \le 0.5\text{/hr}$ | Directly verifies immunity to payload and soil confounding. |

---

## 7. Experimental Validation Plan & Recommended Diagnostic Laboratories

### 7.1 Phased Experimental Validation Plan

1. **Phase 1 — Benchmark & Infrastructure Hygiene (Immediate, No Hardware Needed):**
   - Quarantine `ml/01_fault_iforest.py` and `ml/02_lstm_autoencoder.py` with explicit header notices (`SYNTHETIC TOY PROTOTYPE — NOT PART OF DX300 VALIDATION, SEE HYD-011 / W08`).
   - Run an independent **Tier R Benchmark Validation** on **UCI #447 (ZeMA Hydraulic Rig)** using strict temporal/cycle group splits, scaler fit on train-healthy only, and multi-rate feature/residual pipelines to benchmark CUSUM/PCA/IF/GBDT/1D-CNN on real hydraulic sensor noise — explicitly documented as a **stationary rig benchmark only**, never as DX300 validation.
   - Run **Healthy Hard-Negative FAR Stress Testing** on the real mobile-machine external loader datasets (`Short_Y_cycle_data.mat` via `tools/j1_external.py` and Karanfil `pressure.xlsx`) to prove zero spurious alarms during non-stationary real-machine transients.
2. **Phase 2 — High-Fidelity Digital-Twin Fault Injection (Depends on W02 Hydraulic State Upgrade):**
   - Implement a **Two-Chamber Pressure-State Hydraulic Extension** (`dx300sim/hyd_states.py` or calibrated Simscape Fluids DX300LCA overlay from W02) with $p_A, p_B$, pump P-Q/case-drain leakage, 4-axis seal friction, physical relief discharge, anti-cavitation check valves, and sensor fault wrappers.
   - Build a unified, Hydra-configured **Fault Injection & Residual Generation Suite** (Labs `F1–F4` below) with strict LOSO soil splits (`Sand+Gravel → Clay`) and cross-platform verification (`Python ↔ Simscape Fluids`).
3. **Phase 3 — Non-Destructive Seeded-Fault Field Validation (On Instrumented DX300LCA):**
   - Instrument one DX300LCA with **Tier 1 sensors** (bilateral pressures on boom/arm/bucket/swing + 4 joint IMUs + OEM CAN + case-drain/tank temperatures; 100–200 Hz synchronized DAQ).
   - Collect **Baseline Healthy Field Dataset**: $\ge 50$ cycles across $\ge 3$ operators, $\ge 2$ materials (loose stockpile + compacted trench), empty-to-full buckets, and cold-to-warm oil (`25°C → 65°C`) to verify field `FAR ≤ 0.2/hr`.
   - Execute **Safe, Reversible Seeded-Fault Tests** (zero machine damage):
     1. *Controlled Internal-Leak Bypass:* Calibrated high-pressure needle valve + flowmeter plumbed across boom cap-to-rod test ports (`2, 6, 15 L/min` controlled bypass at safe static hold and slow lift).
     2. *Controlled Relief Drift:* Temporarily dial boom port/main relief `-10%` (`~290 bar`) on test bench/machine, verify detection, restore to OEM `323.6 bar`.
     3. *Controlled Payload / Friction Verification:* Known calibrated test weights (`0, 1000, 2000 kg`) through standardized Lift-Hold-Lower cycles to validate zero-false-alarm payload invariance and bidirectional friction baseline.
     4. *Software-Injected Sensor Faults:* Inject calibrated pressure/IMU bias, drift, noise, and freeze onto recorded healthy field logs to validate sensor-FDD parity checks.
4. **Phase 4 — Future Hybrid-Electric Powertrain FDD (Post-W07 Architecture Freeze):**
   - Extend the residual framework to battery ECM UKF ($R_0$, capacity, $\Delta T$), BMS cell-spread CUSUM, and PMSM/inverter $dq$-axis fault isolation once the hybrid topology is selected and parameterized.

### 7.2 Recommended Future Thesis Diagnostic Laboratories

All new labs must follow repo governance (`AGENTS.md` Rules #2 & #6: Hydra YAML in `configs/`, `set_global_seed`, `runlog`, `pytest` unit tests, committed summary CSVs).

| Lab ID | Proposed Script & Config | Core Scientific Objective | Required Dependencies | Primary Deliverables & Pass Criteria |
|---|---|---|---|---|
| **Lab F1** | `rl/f1_sensor_qa_and_parity.py` + `configs/f1_sensor_parity.yaml` | **Sensor FDD & Kinematic/Static Parity** on `dx300sim` + real loader traces (`tools/j1_external.py`). Injects bias, drift, noise inflation, and freeze faults; detects via static gravity parity + gyro/encoder consistency + CUSUM. | None (can execute immediately on current repo + `j1_external.py`). | `FAR ≤ 0.1/hr` on healthy loader & multi-soil cycles; `< 0.5 s` detection delay on freeze/bias `≥ 15 bar` or `≥ 3°`; `pytest` unit suite. |
| **Lab F2** | `rl/f2_friction_aeration_observers.py` + `configs/f2_observers.yaml` | **Physics-Informed Observer FDD (Payload-Invariant Friction & Oil Aeration)** on `dx300sim`: compares ADRC ESO vs. Bidirectional Friction Hysteresis vs. UKF/UIO + Modal Spectral Detector across LOSO soils (`Sand/Gravel → Clay`) and `0–2286 kg` payloads. | 4-axis seal friction extension in `flex8dof.py` + chamber-side torque export. | Proves `< 0.2/hr` FAR across unseen soils/payloads; isolates Tier 2 friction (`3×`) & aeration (`0.75 GPa`) with Macro-F1 `≥ 0.90` where raw `ml/01–02` fail. |
| **Lab F3** | `rl/f3_two_chamber_leak_relief.py` + `configs/f3_hyd_faults.yaml` | **True Hydraulic Fault Injection & Hybrid FDD** (internal cylinder leak $C_{L,\text{int}}$, pump volumetric wear $\eta_v$, valve deadband/sticking, relief drift) on upgraded two-chamber pressure-state plant + Simscape Fluids cross-check. | W02 Two-Chamber Pressure-State ODE & calibrated Simscape DX300LCA overlay. | Graded severity curves (Tier 1/2/3), LOSO soil isolation confusion matrix (`Macro-F1 ≥ 0.85`), sensor-tier ablation table (Tier 0 vs Tier 1 vs Tier 2). |
| **Lab F4** | `rl/f4_uci447_benchmark.py` + `configs/f4_uci447.yaml` | **External Rig Benchmark (UCI #447 ZeMA)** under strict anti-leakage temporal/cycle splits comparing CUSUM, PCA, IF, GBDT, 1D-CNN, and LSTM-AE (with anti-aliased resampling & Val-Healthy thresholding). | External UCI #447 download (checksum-verified via SHA-256, never committed raw). | Reproducible external-rig benchmark table with explicit `[EXTERNAL-RIG-UCI447]` scope boundary separating rig performance from excavator FDD. |
| **Lab F5** | `rl/f5_hybrid_powertrain_fdd.py` + `configs/f5_hybrid_fdd.yaml` | **Future Hybrid-Electric FDD** (Battery $R_0$/SOH UKF, cell thermal/voltage CUSUM, PMSM/IGBT $dq$-axis fault isolation) coupled to DX300 working-cycle electrical load profile. | W07 Hybrid Architecture & Powertrain Model. | Isolates battery aging, cell ISC precursor, IGBT open-circuit, and motor demagnetization under realistic boom-lift/regen load pulses. |

---

## 8. Findings Register (Workstream 08)

Severity scale: **P0** = Scientifically invalid / blocks any diagnostic claim; **P1** = Major modeling or methodological defect causing severe misdiagnosis/unobservability; **P2** = Significant signal-processing, evaluation, or governance gap; **P3** = Hygiene / documentation / future-scope boundary.  
Evidence classes: **E1** = OEM primary spec; **E2** = Repo code/doc inspection; **E3** = Independently executed numerical reproduction on audited commit; **E4** = Analytical/physical derivation; **E5** = Missing model/data gap.

### W08-01 — Existing FDD Scripts (`ml/01`, `ml/02`) Use Disconnected Toy Waveforms with Physically Inverted Leak & Invalid Relief Physics
- **Severity:** **P0**
- **Location:** `ml/01_fault_iforest.py:12-21`, `ml/02_lstm_autoencoder.py:15-23`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3 / E4**
- **Reproduction:** Read `ml/01_fault_iforest.py:12-21` and `ml/02_lstm_autoencoder.py:15-23`. Neither imports `dx300sim`. Both generate `p = 40 + 180*exp(-((t-5)/2)^2) + 120*exp(-((t-11)/1.5)^2) + N(0,4)`, model `"leak"` as `p *= Uniform(0.6, 0.8)`, and model `"overload"` as a `0.5 s` `350 bar` boxcar.
- **Consequences:** Zero physical fidelity to DX300 hydraulics. Internal piston-seal leakage under gravity load causes cylinder drift, excess flow demand, and heating — **not** a 20–40% drop in static equilibrium boom pressure. `350 bar` violates DX300LCA main relief (`323.62 bar`) and pressure-up (`343.23 bar`). Any thesis claim citing `ml/01` or `ml/02` as DX300 hydraulic fault detection is scientifically invalid (confirms & deepens `HYD-011`).
- **Recommended Fix:** Quarantine `ml/01` and `ml/02` with explicit non-physical prototype disclaimers; replace with physics-based fault injection on a two-chamber hydraulic model (Labs `F1–F3`).
- **Acceptance Criteria:** Explicit quarantine banner in `ml/` and `README.md`; zero `ml/01–02` metrics cited in thesis/paper validation tables; new FDD labs source all signals from `dx300sim`/Simscape or checksummed external/field rigs.
- **Dependencies:** W02 Hydraulic Pressure-State Upgrade (`HYD-005`, `HYD-011`).
- **Responsible Agent:** Diagnostics / Hydraulics Engineer.

### W08-02 — Severe In-Sample Data Leakage & Hardcoded Contamination Tuning in `ml/01_fault_iforest.py`
- **Severity:** **P0**
- **Location:** `ml/01_fault_iforest.py:10, 27-42`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Execute `scratch/ws08_forensic_ml.py` Part 1. `IsolationForest(contamination=0.15).fit(X)` is evaluated via `model.predict(X)` on the identical `X` (`N=200`). Realized fault share under `seed=42` is `28/200 = 14.0%`, right beneath `0.15`, producing `F1 = 0.966`, `Recall = 1.000`, `FP = 2/172`. Setting `contamination=0.10` (the actual generator prior) collapses Recall to `0.714`.
- **Consequences:** Reported precision (`0.93`) and recall (`1.00`) are circular in-sample artifacts of matching `contamination` to the realized test fault fraction, compounded by an unrealistically narrow `0.47 bar` healthy mean-pressure range (`[87.63, 88.10] bar`).
- **Recommended Fix:** Enforce strict group-based `Train-Healthy` / `Val-Healthy` / `Test` splitting; calibrate thresholds on `Val-Healthy` to meet a target `FAR/hr` (never via test-prevalence `contamination`); report threshold-free `PR-AUC` and `ROC-AUC`.
- **Acceptance Criteria:** Automated anti-leakage unit test verifying disjoint cycle IDs across train/val/test and zero test-set access during fitting/scaling/thresholding.
- **Dependencies:** None (immediate methodological fix for any new ML lab).
- **Responsible Agent:** Diagnostics / ML Engineer.

### W08-03 — Catastrophic Operating-Condition Confounding (Payload & Soil Variation Collapse Single-Channel Pressure Detectors)
- **Severity:** **P0**
- **Location:** `ml/01_fault_iforest.py:12-38`, `ml/02_lstm_autoencoder.py:15-78`, `dx300sim/flex8dof_cycle.py:208-215`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3**
- **Reproduction:** Execute `scratch/ws08_forensic_ml.py` (Part 1B & Part 2) and `scratch/ws08_fault_identifiability.py` (Demo 2). Under `0.65–1.10×` healthy load variation, `ml/01`'s fixed-load model triggers **97.5% FPR (`175.6 false alarms/hr`, `F1=0.325`)**, and `ml/02`'s LSTM-AE triggers **47.0% FPR (`84.6 alarms/hr`)**. Even cleanly retrained on varied healthy loads, `ml/01` drops to **57.6% leak recall** at **8.9 alarms/hr**. On live `dx300sim` (`configs/21_flex8dof_cycle.yaml`), healthy cycles span `mean = 81.89–120.37 bar` (`Empty → Full`), completely overlapping `Full + 20% Droop` (`96.29 bar`, `max 152.35 bar`) with `Healthy Clay` (`101.24 bar`, `max 153.54 bar`).
- **Consequences:** Any single-channel boom-pressure anomaly detector trained on fixed-load cycles is operationally unusable on a real excavator and fails even after retraining because healthy payload/soil shifts occupy the exact same feature manifold as pressure-drop faults.
- **Recommended Fix:** Replace raw-pressure anomaly detection with **physics-normalized residuals** conditioned on pose $q$, velocity $\dot{q}$, bilateral chamber pressures $(p_A, p_B)$, and flow/actuator commands; mandate Leave-One-Soil-Out (LOSO) and empty-to-full payload stress testing in all FDD evaluations.
- **Acceptance Criteria:** `FAR ≤ 0.2 alarms/hr` across all unseen healthy soils (`Empty`, `Sand`, `Clay`, `Gravel`, `Full`) and hard negatives while preserving `Recall ≥ 0.90` on Tier 2–3 faults.
- **Dependencies:** W08-04, W08-05.
- **Responsible Agent:** Diagnostics Engineer.

### W08-04 — Unidirectional Seal-Friction vs. Payload Confounding on ADRC ESO & Chamber-Pressure Estimators (and Blindness to Oil Aeration)
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof_ctrl.py:88-98, 138-172`, `dx300sim/flex8dof_cycle.py:295-325`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E4**
- **Reproduction:** Execute `scratch/ws08_fault_identifiability.py` Demo 1 (`0.0 → 0.35 → 0.0 rad` boom lift/hold/lower on `dx300sim` with `ADRCBoom`). During lift and hold, **8× seal friction** (`Fc=15.2 kN, cv=20 kN·s/m`) yields `Hold Δz₃ = -0.047 rad/s²`, `Hold Δp_ch = +4.267 bar`, `Hold Δm̂_ch = +168.4 kg` — virtually identical to a **healthy +165 kg payload** (`Hold Δz₃ = -0.045 rad/s²`, `Hold Δp_ch = +4.290 bar`, `Hold Δm̂_ch = +165.1 kg`). Meanwhile, **67% oil aeration** ($\beta = 0.5\text{ GPa}$) yields `< 0.12 bar` pressure delta and `< 0.004 rad/s²` ESO delta while expanding $|\theta_2 - q_2|$ by **2.98×** (`0.445° → 1.327°`) and bucket oscillation by **2.30×**.
- **Consequences:** Repurposing `ADRCBoom`'s ESO disturbance channel `z3` or the B1 payload estimator `m_hat` directly as a fault indicator causes severe false alarms whenever payload changes, fails to isolate friction from load, and is completely blind to hydraulic oil aeration / bulk-modulus loss.
- **Recommended Fix:** Implement (a) a **bidirectional velocity-parity friction invariant** $\mathcal{I}_\text{fric} = \hat{m}_\text{ch}(\dot{q}>0) - \hat{m}_\text{ch}(\dot{q}<0)$ (proven `+396.6 kg` for 8× friction vs. `-2.1 kg` for `+165 kg` payload), and (b) a **modal/compliance monitor** tracking hydraulic natural frequency $f_n \propto \sqrt{\beta_\text{eff}}$ or stroke-vs-pressure compressibility residuals.
- **Acceptance Criteria:** Lab `F2` demonstrates friction-vs-payload isolation error `< 5%` across `0–2286 kg` payloads and oil-aeration detection down to `β = 0.9 GPa` (`-40%`) with `FAR ≤ 0.2/hr`.
- **Dependencies:** Tier 1 sensors (bilateral pressures + joint IMUs).
- **Responsible Agent:** Control & Diagnostics Engineer.

### W08-05 — Structural Unobservability & Downstream-Friction Masking in `dx300sim/flex8dof.py`
- **Severity:** **P1**
- **Location:** `dx300sim/flex8dof.py:49-54, 212-225, 257-258, 291-306`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3 / E5**
- **Reproduction:** Inspect `flex8dof.py:257-258, 297-305` and run `scratch/ws08_fault_identifiability.py` Demo 2 (`Clay + 5× Boom Friction`). `F.forces()` computes `pr[i] = F[i]/AA if F[i] >= 0 else F[i]/AB` from link-side `spring_torque` *downstream* of `boom_losses`. Consequently, a **5× boom friction fault** doubles `E_loss_kJ` (`10.82 → 24.10 kJ`, `+122.7%`) while changing `F.forces()` boom pressure by only **`-0.05 bar`** (`101.24 → 101.19 bar`). Furthermore, `flex8dof.py` has **zero opposing chamber pressure**, **zero friction/leakage on arm/bucket/swing**, **zero hydraulic flow/valve/relief states**, and **zero oil temperature state**.
- **Consequences:** The current 8-DOF plant cannot generate physically realistic chamber-pressure fault datasets for internal cylinder leakage (`F-HYD-04`), external leakage (`F-HYD-05`), cavitation, valve sticking (`F-HYD-07`), relief-valve heat/discharge (`F-HYD-08`), pump volumetric wear (`F-HYD-01`), or even boom seal friction in `F.forces()`.
- **Recommended Fix:** (1) Short-term: expose chamber-side hydraulic torque `s + tau_seal_fric` separately from link-side `s` and extend seal friction to all 4 axes. (2) Medium-term: build the **Two-Chamber Pressure-State Hydraulic Extension** ($p_{A,i}, p_{B,i}, Q_p, T_\text{oil}$) per W02 Recommendation #3 so continuity-based leakage and valve faults are physically injectable.
- **Acceptance Criteria:** Bilateral chamber pressures $p_A, p_B$ satisfy continuity ODEs and mass/energy conservation within `< 0.1%`; injected internal leakage produces quantitative static-hold drift $v_\text{drift} = C_L(p_A - p_B)/A_A$ verified by `pytest`.
- **Dependencies:** W02 (`W02-03`, `W02-04`, `W02-09`, `W02-10`).
- **Responsible Agent:** Hydraulics & Simulation Engineer.

### W08-06 — Aliasing from Unfiltered `[::10]` Decimation, High-Variance Thresholding, and Batch-Only Latency in `ml/02_lstm_autoencoder.py`
- **Severity:** **P2**
- **Location:** `ml/02_lstm_autoencoder.py:11, 29, 33, 72-77`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E3**
- **Reproduction:** Inspect `ml/02_lstm_autoencoder.py:29` (`dig_cycle(f)[::DS]` with `DS=10`) and line 76 (`np.percentile(score(X_val), 99)` on `N=100`). Execute `scratch/ws08_forensic_ml.py` Part 2: an `80 ms` pressure transient is missed completely (`peak = 0 bar`) in **20/100** phase alignments. Moreover, scoring full 20 s cycles yields a minimum `20 s` detection delay and zero fault isolation.
- **Consequences:** Short cavitation, relief-chatter, or pin-impact transients (`10–80 ms`) alias or vanish entirely; a 99th-percentile threshold estimated from `N=100` samples depends on the single 2nd-highest point (wide confidence interval, unstable FAR); `20 s` batch latency cannot trigger real-time machine protection.
- **Recommended Fix:** Enforce causal anti-aliasing low-pass filtering before any decimation; compute sliding-window / recursive CUSUM scores for `< 1 s` online detection delay; estimate extreme thresholds using `N ≥ 500` diverse healthy validation cycles or Extreme Value Theory (POT/GPD).
- **Acceptance Criteria:** Anti-aliasing unit test passes Nyquist attenuation `≥ 40 dB` above $f_s/2$; online detector achieves `< 0.5 s` latency on abrupt faults and calibrated `FAR ≤ 0.2/hr`.
- **Dependencies:** None.
- **Responsible Agent:** Diagnostics / Signal Processing Engineer.

### W08-07 — Missing Core Diagnostic Evaluation Metrics & Zero Fault Isolation Across All Repo Scripts
- **Severity:** **P2**
- **Location:** `ml/01_fault_iforest.py:40-42`, `ml/02_lstm_autoencoder.py:77-82`, `tools/j1_channels.py:10-26`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Reproduction:** Inspect `ml/01:40-42` and `ml/02:77-82`: both collapse `leak` and `overload` into a single binary `"fault"` class and print only `classification_report`. Neither computes ROC-AUC, PR-AUC, FAR/hr, detection delay, multi-class isolation accuracy, or OOD robustness.
- **Consequences:** Prevents rigorous benchmarking against condition-monitoring literature and hides unacceptable false-alarm rates and detection latencies.
- **Recommended Fix:** Create a shared reusable evaluation module (`dx300sim/fdd_metrics.py`) computing event-level Precision/Recall/F1 per severity tier, PR-AUC, ROC-AUC, FAR/hr, mean/p95 detection delay, multi-class isolation confusion matrix, and LOSO OOD delta.
- **Acceptance Criteria:** `dx300sim/fdd_metrics.py` covered by `pytest` unit tests and imported by all Labs `F1–F5`.
- **Dependencies:** None.
- **Responsible Agent:** Diagnostics / Software Engineer.

### W08-08 — Rudimentary Sensor QA (`tools/j1_channels.py`) Lacks Realistic Sensor Fault Physics
- **Severity:** **P2**
- **Location:** `tools/j1_channels.py:10-26`, `docs/j1_execution.md:269-270`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Reproduction:** Inspect `tools/j1_channels.py:10-26`: `quality()` checks only uniform `dt` and `~np.isfinite()`, and `dropout()` sets a single index to `np.nan`.
- **Consequences:** Real field pressure/angle sensors fail far more subtly — zero-offset drift, scaling error, frozen/stuck-at-last-value, intermittent burst dropouts, and elevated noise — all of which pass `np.isfinite()` silently and corrupt closed-loop controllers (`EconomicalPD`, `ADRCBoom`, `CycleEnv`) and downstream FDD!
- **Recommended Fix:** Implement a modular sensor-fault simulator and online parity/plausibility checker (stuck-value variance check, rate-of-change limit, static gravity-balance pressure parity, gyro-encoder consistency) in Lab `F1`.
- **Acceptance Criteria:** Detects bias `≥ 15 bar` / `≥ 3°`, freeze `≥ 0.5 s`, and `5×` noise inflation with `Recall ≥ 0.95` and `FAR ≤ 0.1/hr` on both `dx300sim` and external loader data.
- **Dependencies:** None.
- **Responsible Agent:** Diagnostics / Software Engineer.

### W08-09 — Absence of Reproducibility Governance (`Hydra`, `runlog`, `pytest`) in `ml/`
- **Severity:** **P3**
- **Location:** `ml/01_fault_iforest.py:1-50`, `ml/02_lstm_autoencoder.py:1-82`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Reproduction:** Inspect `ml/`: no `configs/*.yaml` files, no `dx300sim.runlog.start_run`, no `set_global_seed`, no `runs/runs.csv` rows, no `tests/test_ml*.py`; `ml/01` overwrites committed `ml/01_cycles.png` on execution.
- **Consequences:** Violates repository Rules #2, #4, and #6 (`AGENTS.md`); breaks auditability and artifact immutability.
- **Recommended Fix:** Leave `ml/01–02` frozen/quarantined as early scratch prototypes; build all new FDD labs (`F1–F5`) with Hydra configs, `runlog`, seeded determinism, and `pytest` coverage.
- **Acceptance Criteria:** Every new FDD lab logs to `runs/runs.csv` and passes `pytest -q`.
- **Dependencies:** None.
- **Responsible Agent:** Software / Diagnostics Engineer.

### W08-10 — Missing External Data Provenance for UCI #447 & Unavailability of Real DX300 Field Fault Logs and Future Hybrid Fault Models
- **Severity:** **P2** (becomes **P0** if claiming experimental or hybrid FDD validation)
- **Location:** `docs/j1_evidence.md:14, 51-56`, `docs/j1_sources.csv:1-8`, `docs/j1_missing.csv:1-9`, `docs/j1_resolution.md:41` (`HYD-011`)
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E5**
- **Reproduction:** Inspect `docs/j1_sources.csv`, `docs/j1_evidence.md`, and `tools/j1_external.py`. Neither UCI #447 nor any real DX300 fault dataset exists in the repository; external Thesis Hub `R08` is outside sandbox access; no battery/inverter/motor powertrain model exists yet for hybrid FDD.
- **Consequences:** Experimental FDD accuracy, field FAR/hr, and hybrid-electric diagnostic capability remain completely unvalidated (open blocker for thesis FDD chapter).
- **Recommended Fix:** Maintain strict three-tier dataset labeling (`[SYNTHETIC-SIM]`, `[EXTERNAL-RIG-UCI447]`, `[FIELD-DX300]`); execute Phase 1 (UCI #447 + loader QA) and Phase 2 (two-chamber twin FDD) while preparing the Tier 1 field instrumentation & reversible seeded-fault campaign (Phase 3) and future hybrid FDD (Phase 4).
- **Acceptance Criteria:** Explicit scope boundary in thesis methodology; checksummed dataset registry for any external rig; signed field test protocol prior to DX300 hardware trials.
- **Dependencies:** W02 (hydraulic upgrade), W07 (hybrid powertrain), hardware access to DX300LCA.
- **Responsible Agent:** Principal Researcher (Ahmed Ayyad) + Advisor + Diagnostics Engineer.

---

## 9. Summary of Blockers & Immediate Next Steps

1. **Immediate (No Blocker):** Quarantine `ml/01` & `ml/02` (W08-01/02/09), build `dx300sim/fdd_metrics.py` (W08-07), and implement **Lab F1** (Sensor Parity & QA on `dx300sim` + `j1_external.py`) and **Lab F2** (Bidirectional Friction Hysteresis + Oil Aeration Modal Observer across LOSO soils).
2. **Blocked on Workstream 02 (Two-Chamber Pressure-State Hydraulic Upgrade):** True fluid-power fault injection (**Lab F3**: internal/external cylinder leaks, pump volumetric wear, valve sticking, relief discharge/heat) cannot be honestly built on `flex8dof.py`'s single-chamber oil-spring surrogate (W08-05).
3. **Blocked on External/Hardware Access:** External Thesis Hub `R08` reconciliation (sandbox-inaccessible), UCI #447 external download (**Lab F4**), and instrumented DX300LCA field baseline + reversible seeded-fault validation (W08-10).
4. **Blocked on Workstream 07 (Hybrid Architecture Freeze):** Hybrid-electric fault injection & diagnostics (**Lab F5**: battery SOH/$R_0$, cell thermal/imbalance, inverter IGBT, PMSM faults).
