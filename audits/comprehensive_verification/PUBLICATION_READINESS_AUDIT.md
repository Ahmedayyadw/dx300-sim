# Consolidated Publication Readiness Audit (`PUBLICATION_READINESS_AUDIT.md`)

**Consolidates:** [09_PUBLICATION_READINESS.md](09_PUBLICATION_READINESS.md), `docs/verification/PUBLICATION_EVIDENCE_MATRIX.md`, `docs/j1_plan_v3_audit.md`, `docs/j1_model_and_limits_plan.md`, `paper/*.tex`, and R14/R19–R22 publication tracks.  
**Audited Revision:** Anchor `70163d6b0795e60c3447e6c9f85862e2fd86018e` · Re-verified at `414306ae1b8bad5eb7bb33ab13d68ac741895d35`.  
**Venue Status:** **`DEC-1` OPEN** (no final journal or conference assumed).

---

## 1. Publication Readiness Verdict Across All Four Thesis Tracks (`J1–J4`)

| Track | Proposed Research Focus (per `PUBLICATION_EVIDENCE_MATRIX.md` & R14–R22) | Current Readiness | Hard Submission Blockers | Earliest Defensible Scope |
|---|---|---|---|---|
| **J1** | 8-DOF Flexible-Joint Modeling, Energy Closure, Hydraulic Limits & Multi-Controller Working-Cycle Benchmark | **NOT READY (HOLD)** | `NEW-01/02/03`, `W02-01` (`601 L/min > 494`), `W01-01` (L23 `+312%`), `W06-01..07`, `W04-04`/`W09-01` (`paper/` & `refs.bib`), `W09-03/05` (`n≥5` stats & LHS UQ), `DEC-1..7`. | **Track A:** Honest *Verified Simulation Benchmark* paper after closing `G1–G10` (`EXP-01..06`). **Track B:** *Validated Digital Twin* only after `EXT-1..6` field telemetry. |
| **J2** | Constrained Advanced Control (PD/LQR/ADRC/CT/RL) & Autonomous Trajectory Planning (`R13`, `R21`) | **BLOCKED** | Depends on feasible J1 plant (`G1–G4`), fixed ADRC margins (`DM=43.6 ms`) & flow anti-windup (`W06-02/03`), fixed L27 POMDP (`gamma<1`, obs rank `16/16`, `W06-04/05`), and unseen soil/disturbance generalization (`EXP-03`). | Simulation control paper after J1 baseline freeze; autonomy (`R21`) deferred until kinematic/flow feasibility solved. |
| **J3** | Hybrid Diesel-Electric Architecture, EMS & Fault-Aware Dispatch (`R07`, `R08`, `R18`) | **BLOCKED (CONCEPTUAL ONLY)** | Zero coupled diesel/BSFC (`EXT-4`), zero hybrid powertrain/EDLC/LTO model (`WS07`), disconnected synthetic FDD (`ml/01–02`, `54.5%` droop recall, `0` isolation, `WS08`), zero measured fault labels (`EXT-6`). | Post-J1 simulation studies (`L29–L33`, `F1–F4`) with bounded Willans/EDLC sensitivity + strictly segregated `[EXTERNAL-RIG-UCI447]` benchmark. |
| **J4** | Real-Time Digital Twin, HIL, Industrial Gateway, Safety/Cybersecurity, Fleet & Commercialization (`R09`, `R15`, `R19`, `R20`, `R22`) | **BLOCKED (CONCEPTUAL ONLY)** | Python runs at `0.29×` real-time (`62.7 s` per `18 s` cycle, `W05-09`); zero C/FMU export, zero WCET/jitter measurements, zero CAN hardware, zero multi-machine data, zero measured fuel/utilization economics. | Thesis future-work chapter until compiled real-time target + instrumented machine acquisition (`EXT-1..6`) exist. |

---

## 2. Unsupported Claims That Must Be Purged Before Any Submission

1. **"Validated DX300LCA Digital Twin":** **FALSE.** Zero Tier 5/6 physical DX300 measurements exist; connected-stroke L23 fails `A/B/C` (`+2.24–3.38%`) and `L` (`+312.2%`).
2. **"Working range agrees within `±2%`" (`README.md:116`, `docs/j1_model_and_limits_plan.md:85`):** **CONTRADICTED.** That number came from an unphysical angle-only sweep that violates arm cylinder travel by `+254 mm`.
3. **"Fuel savings / pump energy reduction":** **INDEFENSIBLE.** Actuator work (`433–486 kJ`) omits `>50%` of engine shaft demand; bounded DE08TIS fuel uncertainty (`±25–35%`) is `5–15×` larger than controller work differences (`2–5%`).
4. **"Recoverable / regenerative energy (`E_regen_kJ`)" (`docs/j1_model_and_limits_plan.md:213`):** **INDEFENSIBLE.** `252–293 kJ` is uncaptured mechanical braking heat dissipated in valves; actual electrical recovery requires storage sizing (`EDLC/LTO` for `400k` cycles/yr) and round-trip loss modeling.
5. **"Controller superiority" (PD vs LQR vs ADRC vs CT vs SAC vs BC):** **CONTRADICTED / UNVERIFIED.** P1 confounds Economical PD with Balanced-PD Residual SAC and payload-blind BC (`78%` miss) across a split cohort (`RT-1`, 4 missing checkpoints); L26 ranking completely inverted between oracle FF and `nominal_control=True`; L27 has zero converged seeds.
6. **"ML fault detection (`F1 = 0.966`)" (`ml/01–02`):** **REFUTED.** Prior score was in-sample train=test leakage on disconnected synthetic Gaussians; post-`d70c5a0` held-out synthetic droop recall is `54.55%` with zero fault isolation and zero plant coupling.
7. **"Simscape validates the coupled excavator" (`3D-2/3D-4`):** **OVERSTATED.** Only 12-node kinematic parity (`<4e-12 mm`) and refined fixed-mass prescribed replays pass; Simscape Fluids uses generic MathWorks defaults (`525 cc`, `ig=270`, `1450/1500/1000 mm`, `288–544 kW`).

---

## 3. Missing Experiments, Statistical & Reproducibility Blockers

### Required Experiments (`EXP-01` – `EXP-07`, detailed in `09_PUBLICATION_READINESS.md §9`)
- **`EXP-01`:** Re-run `L22/L25` across Sand/Clay/Gravel after fixing `NEW-01` (upward scoop fill), `NEW-02` (sticky clay `P<0`), `NEW-03` (integrated `pin_forces` moments), and `W01-05` (`50/25/10 ms` live-Jacobian soil hold).
- **`EXP-02`:** Flow-feasible working cycle (`≤ 494 L/min`, `≤ 147.1 kW` incl. efficiency & auxiliaries) across all 3 soils (`DEC-3`).
- **`EXP-03`:** Matched-work, matched-information 5-controller benchmark (`PD, LQR, ADRC w/ flow AW, CT, Residual SAC`) across 3 soils + unseen OOD soil + sensor noise + `±30%` plant mismatch with `n ≥ 5` RL seeds.
- **`EXP-04`:** Global Parametric UQ (`Lab 29`: LHS `N ≥ 100` over `beta, Vh, Fc/cv`, CoMs, `1,080 kg` cylinder masses, soil `c/phi/sigma_pen`) reporting 5th–95th percentile bands and PRCC/Sobol sensitivity indices.
- **`EXP-05`:** Clean P1 cohort freeze (`DEC-5`) if P1 remains in J1 (or archive P1 to thesis background).
- **`EXP-06`:** Aligned Simscape Fluids `3D-2/3D-4` rerun with DX300LCA strokes (`1440/1755/1150`), swing (`ig=129.29, Dm=194.5`), and regulated `≤ 147.1 kW` pump.
- **`EXP-07` (Track B only):** Synchronized DX300LCA quarry validation campaign (`EXT-1..6`).

### Statistical, Citation & Reproducibility Gaps
- **Small-N RL Power (`W09-03`):** `n = 3` seeds yields $t_{0.975,2} = 4.303$; upgrade to `n ≥ 5` seeds + paired Wilcoxon signed-rank + Holm-Bonferroni + 95% bootstrap CIs + Cliff's $\delta$ + p95/CVaR metrics.
- **Manuscript & Bibliography (`W04-04`, `W09-01`, `NEW-05`):** Archive Nov 2026 1-DOF `paper/`, purge 12 unrelated `paper/refs.bib` entries (11 V2X + `anderson_maturation_1975` rat morphine + local Zotero paths), add verified DOIs (`Reece1964`, `McKyes1985`, `Blouin2001`, `Hemami1994`, `Luengo1998`, `Spong1987`, `Gao2003`, `Shahna2026`), and remove insect-trap DOI `10.5281/zenodo.13134110` from `docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv:33`.
- **Reproducibility Packaging (`W05-08`, `W09-07/08`):** Make `pyproject.toml` installable (`pip install -e .`), add GitHub Actions CI (`pytest` + `ruff`), reconcile `requirements-math.txt` (`casadi` / Python 3.12), regenerate all committed CSVs/figures from one clean `git_dirty=False` tag, and update `CITATION.cff`.

*(For the full 10 Major / 10 Minor anonymous journal reviewer comments, Six-Tier V&V classification, and recommended section-by-section J1 manuscript outline, see [09_PUBLICATION_READINESS.md](09_PUBLICATION_READINESS.md).)*
