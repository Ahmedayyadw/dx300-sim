# Codex Correction Handover (`CODEX_CORRECTION_HANDOVER.md`)

**From:** Independent Multidisciplinary Scientific Audit Team (Workstreams 01–09)  
**To:** Codex (Primary Implementation Agent)  
**Verified Base SHA:** `414306ae1b8bad5eb7bb33ab13d68ac741895d35` (`codex/j1-corrections`) · Prior Audit Anchor: `70163d6b0795e60c3447e6c9f85862e2fd86018e`  
**Audit Isolation Guarantee:** Zero tracked repository files were modified by this audit. All audit artifacts live solely under `audits/comprehensive_verification/`.

---

## 1. Independent Verification of Codex Commits `4621642..414306a`

We independently audited and tested your 10 commits since `70163d6` (`59/59` targeted verification tests passed, `0` warnings + custom adversarial checks in `verify_414306a.py`).

### Verified Improvements (Do NOT Rework)
- `17bdd87` (`animate_cycle_2d.py` `np.degrees` fix, `flex8dof_env.py` finite `float32` bounds eliminating all 4 Gym warnings, `CubicSpline` cutting `q3` knot jump `4.23 → 0.0001 N·m` and fixing `q2_min + 2e-7` boundary crash, `soil.blade_components` restoring `+4002/-4002 N` clay face adhesion at `45°`).
- `1e5bbaf` (`tools/j1_energy.py` supply-power replay fix from `546.94 → 76.50 kW`, removal of soft-supply reversal jump, standalone `j1_relief.py`).
- `bbf7802` (retiring active `E_regen_kJ` in `rl/21,25,26` and `matlab/flex8dof/run_12d_speed.m` in favor of `E_negative_kJ`).
- `d70c5a0` (splitting synthetic healthy train/calibration/test in `ml/01_fault_iforest.py`, dropping healthy FPR `97.5% → 1.54%` and `0/200` on 6 stress proxies).
- `414306a` & `b28e50e` (BDF independent replay confirming `600.9804 L/min` vs Radau `600.981 L/min` and `0.803081 L` excess inlet volume).

---

## 2. Five Urgent New / Residual Defects Found at `414306a` (Fix First!)

| Priority | ID | Exact Location | Issue Verified at `414306a` | Required Fix & TDD Acceptance Test |
|---|---|---|---|---|
| **1 (P1)** | **`NEW-01`** | `dx300sim/bucket_soil.py:69,151` | `if v[1] > 0 or v_ref[1] > 0: forward = 0.` blocks collection during the entire upward-sweeping submerged scoop (`24.5%` of dig ref), slashing clay payload **-57.1%** (`1467.8 → 629.5 kg`, only `27.5%` bucket fill) and jumping clay closure residual **26×** (`-0.857 → -22.369 J`). | Gate collection on submerged bucket-mouth inward sweep (e.g., `d > 0` and tip moving into uncut soil ahead of cutting edge, excluding pure vertical withdrawal above/exiting the face), restoring physically plausible `~70–100%` fill and `< 1 J` closure. |
| **2 (P1)** | **`NEW-02`** | `dx300sim/soil.py:85-88` | `if best[0] < 0: raise ValueError(...)` still crashes physically valid sticky soft clay (`Soil('sticky_soft_clay', 1800, 10e3, 15, 10, 10e3)` at `alpha = 10°`, `d = 0.1 m`) because it rejects `P < 0` before adding positive tangential blade adhesion `ca*w*d*cot(alpha)`. | Check admissibility on total horizontal draft `H >= 0` (or clamp normal contact `P = max(P, 0)` while retaining tangential face shear `ca*w*d/sin(a)`). Add unit test for sticky soft clay at `alpha = 10°`. |
| **3 (P1)** | **`NEW-03`** | `dx300sim/flex8dof_pins.py:131-168`, `dx300sim/flex8dof_cycle.py:164-177` | `58f64d0` added separate `pitch_couples()` (`[1583.5, 18.1, -545.3] N·m`), leaving `pin_forces()` itself unclosed under `elastic_gradient=True`; held `tau_ext = J(q(t0))^T F_tip(t0)` also leaks up to `750 N·m` moment and `+99.9 kW` active power on reversal (`W01-05`). | Execute your own top-priority next experiment: evaluate `tau_ext = J(q(t))^T F_tip` live inside the ODE RHS across `50 / 25 / 12.5 ms` holds, and integrate elastic-gradient load transfer cleanly into `pin_forces()` (not only an external diagnostic). |
| **4 (P2)** | **`NEW-05`** | `docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv:26,33,34` | Row `D32` (`R02`) still cites rejected insect-trap dataset `https://doi.org/10.5281/zenodo.13134110`; rows `D25` (`SP001749.pdf4`) and `D33` (`SP001749.pdf17`) have malformed URLs. | Replace `zenodo.13134110` with explicit `REJECTED_INSECT_TRAP_CITATION` note and fix the two `SP001749.pdf` URLs. |
| **5 (P1)** | **`NEW-04` + `W02-01`** | `configs/24_flex8dof_cycle_fast.yaml`, `dx300sim/j1_hydraulics.py`, `dx300sim/j1_{engine,leak,relief}.py` | Digging flow still fails `494 L/min` (`600.98 L/min` peak, `0.803 L` unmet); `j1_engine`, `j1_leak`, `j1_relief` remain 100% uncoupled from `flex8dof.py`; `j1_leak.py` inherits dual-cylinder `Vh = 0.003 m³` ambiguity (`W04-06`). | After `DEC-3`, build the separate retimed flow-feasible dig candidate (preserving the `18 s` infeasible control) using your `≥ 1.21656×` bound and re-verify `tools.j1_screen` with zero shortfalls across Sand, Clay, and Gravel. |

---

## 3. Remaining Open High-Priority Workstreams (Post-`414306a` Queue)

1. **Control Stability, Anti-Windup & L27 RL Redesign (`W06-02..07`, `G7/G8` — Awaiting `DEC-4/5`):**
   - Feed post-`boom_losses` (including `c_flow`) applied mean torque into ADRC ESO anti-windup (`W06-03` — eliminates `8.34°` aggressive-step overshoot).
   - Address ADRC empty-dig margin failure (`DM = 43.6 ms < 1` step, `M_s = 3.43`, `wc = 10` unstable `W06-02`) via pose-scheduled $b_0(\mathbf{q})$ or conservative bandwidth.
   - Regularize B1 payload estimator near vertical (`|dg| > 0.05`) and reduce `4.3–6.0×` rate-noise torque chatter (`W06-06`).
   - Revise L27 MDP upon `DEC-4` (`gamma = 0.99/0.995`, observable pressures/history restoring `16/16` rank, smooth residual authority removing `1.88×` kink at `a = 0`, non-zero reset jitter). **Keep full L27 training on HARD HOLD (researcher-only launch).**
2. **Global UQ, Paired Statistics & Software Engineering Hygiene (`W04-10`, `W05-08/09`, `W09-03/05/08`):**
   - Add `[build-system]`/`[project]` to `pyproject.toml` (`pip install -e .` — currently external scripts fail without `PYTHONPATH=.`), add GitHub Actions CI (`pytest` + `ruff`), and reconcile `requirements-math.txt` (`casadi` / Python 3.12).
   - Optimize hot path (`kvec_diag`, cached `_pin_signature`, diagonal `G / k_diag` in `actuator_loop` — cuts `62.7 s` clay cycle `≥ 3×`).
   - Add `tools/j1_stats.py` (Wilcoxon signed-rank, Holm-Bonferroni, 95% bootstrap CIs, Cliff's $\delta$) and `rl/29_uq_lhs.py` (Hydra LHS global UQ `N ≥ 100`), and fix Lab 18 oracle `lc` adaptation (`W06-10`).
3. **Simscape Fluids Alignment (`W01-09`, `W02-05` — Gated on `EXT-7` Fluids License):**
   - Replace MathWorks defaults in `Excavator_Init_Params.m` (`maxPumpDisp=525 → 2×140 cc`, strokes `1450/1500/1000 → 1440/1755/1150 mm`, `swingGearRatio=270 → 129.293`, `swingDisp=180 → 194.5 cc`, `fcnPRV=400 → 323.6 bar`), fix isotropic `[Ic;Ic;Ic]` swing inertia bias (`+5,628 kg·m²`) in `dx300_set_pins.m`, and rerun `3D-2/3D-4` at `≤ 147.1 kW`.
4. **Manuscript & Artifact Regeneration (`W04-04`, `W09-01/02/07` — Gated on `DEC-1`):**
   - Archive Nov 2026 1-DOF `paper/` draft, purge 12 unrelated `paper/refs.bib` entries (11 V2X/GLOSA + `anderson_maturation_1975` rat morphine + local Zotero paths), regenerate stale `rl/j1_{l25,l26,ct,common}.csv` and `rl/j1_inverse_v2.pdf` from one clean `git_dirty=False` commit, and sync `README.md`, `docs/engineering_review.md`, and `docs/j1_model_and_limits_plan.md`.
5. **Coordination Boundaries (Strict):**
   - Do NOT edit `rl/01–14` (frozen), do NOT merge PR #41 to `master` without approval, do NOT launch long training or 100-move sweeps autonomously, and preserve `audits/comprehensive_verification/` as the independent audit record.
