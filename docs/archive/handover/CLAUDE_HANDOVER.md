# Claude Code Engineering Handover — Saturday, 19 December 2026

> **Do not reconstruct project history from chat transcripts.** This document and the referenced files contain the exact state needed to resume autonomous engineering on `dx300-sim`.

## 1. Mission & Hard Constraints

- **Target machine**: Doosan DX300LCA S/N 5001+ (M.Sc. thesis, Ahmed Ayyad, Okan University, advisor Dr. Can Gökçe).
- **Rules**: Read [AGENTS.md](../../../AGENTS.md), [CLAUDE.md](../../../CLAUDE.md), and [HANDOVER.md](../../../HANDOVER.md) first.
- **No-touch guardrails**:
  - **Hold full L27 training, L28 benchmarking, 100-move evaluations, and major hybrid expansion** until the conventional plant is frozen and approved.
  - **Do not modify frozen labs `rl/01–14`** or overwrite committed historical result CSVs/PNGs/NPZs by hand.
  - **Do not overwrite `audits/`** or the three historical audit worktrees at `199421d`.
  - **Do not reset, clean, `git add -A`, force-push, or merge into `master`**. PR #41 remains in draft.
  - **Do not fabricate OEM maps or claim surrogate engine maps are verified OEM data.**

## 2. Exact Repository & Git State

- **Checkout**: `/home/ahmed/ahmed/dx300-sim`
- **Branch**: `codex/j1-corrections` (base `199421d`)
- **Latest code commit**: `cdb7253478f3fcf99a341ee7909eed2aaaff4f70` *(run `git rev-parse HEAD` for the final docs commit containing this file)*
- **Intentionally dirty local files (DO NOT stage or revert)**:
  - `runs/runs.csv` (3 appended local-only L15 PD rows from 16 Dec)
  - `docs/research/MASTER_RESEARCH_MANIFEST.md` (unstaged R01–R22 summary table added by Codex at `22:02` on 17 Dec)
  - `matlab/excavator3d/dx300_excavator/Models/Complete/Excavator_Motion.slx` (modified locally at `22:50` on 17 Dec)
  - `MASTER_CONTINUATION.md` (untracked private master log — append checkpoints here, never commit)
  - `audits/`, `logs/`, `relief_cap.patch`, `.agents/`, `.claude/`, historical untracked `rl/` files, `tools/j1_crosscheck_figs.py`
  - Backup snapshot: `runs/handover.BPTzLtpR/` (inspect only; `sha256sum -c runs/handover.BPTzLtpR/archive.sha256`).
- **Tools & full-suite verification**:
  - `python -m tools.j1_verify` → **PASS** (`432.655340 kJ`, `629.468599 kg`, `rms_rad = 0.034841`, `residual = -22.369 J`, `reward = -720.0`).
  - `python -m pytest -q -ra` (full suite) → **`288 passed in 194.64s`**, zero warnings, zero skips, zero failures (up from `278` at `b97b62a`).
- **Environment**: Python 3.12 at `.venv/bin/python` (CPU: Ryzen 7 5800H, 16 logical CPUs, ~23 GiB RAM). Always set `OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1`.

## 3. Completed Work (Antigravity Shift — 17 Dec 2026)

Recovered Codex's latest state at `52872ea` (3 commits ahead of `b97b62a`), verified `fixed-{1,2,4,8}.jsonl`, and added 5 clean commits:

1. **`3ea5c54` `feat(model): add opt-in pose-updated Cartesian tip force for W01-05`**
   - Added opt-in `cartesian_tip_force` support in `dx300sim/flex8dof.py` (`dyn`), zero-mismatch reporting in `dx300sim/flex8dof_pins.py` (`pitch_couples`), and `F_tip_ext` propagation in `dx300sim/j1_cycle_env.py` (`step`). Default stays `False` (zero impact on historical results).
   - Added `test_cartesian_tip_force_opt_in_dyn_and_pins` in `tests/test_j1_contact_hold.py`.
2. **`cdbb42c` `feat(hydraulics): add dual-bank pump demand diagnostic and trajectory retiming tool`**
   - Added `pump_demand()` and `PROVISIONAL_CONFLUENCE` in `dx300sim/j1_hydraulics.py` (separates powered vs. overrunning makeup flow, per-pump displacement `cc/rev`, and provisional 2-bank load-sensing power/flow).
   - Added `tools/j1_retime.py` (`RetimedReference`, `simulate_cycle`) and `tests/test_j1_retime.py`.
3. **`3384457` `feat(energy): add provisional bracketed diesel-shaft baseline coupler`**
   - Added `tools/j1_diesel_baseline.py` coupling `dx300sim.j1_engine.DieselMap` with a clamped PI governor (RK4, `≤ 2.5 ms` sub-steps) and 3 synthetic surrogate brackets (`optimistic`, `nominal`, `conservative`) anchored strictly to the brochure rated points (`147 kW @ 1900 rpm`, `843.37 N·m @ 1300 rpm`, `224.34 g/kWh`).
   - Added `tests/test_j1_diesel_baseline.py`.
4. **`02f8d81` `fix(hydraulics): eliminate sub-ULP timestamp drift across hold boundaries in j1_retime`**
   - Used exact shared `np.linspace(k*dt, (k+1)*dt, parts+1)` edges and guarded sub-ULP rounding before `excess()`.
5. **`cdb7253` `fix(hydraulics): report strict_feasible as None when supply constraint is disabled`**
   - Prevents unconstrained runs (`supply=None`) from printing `strict_feasible=True`.

### Key Scientific Findings
- **W01-05 (`0.900 s` jump)**: Explained as a grazing boundary effect (`497.00 L/min` in `[0.8, 1.0] s` at 50 ms vs. `491.56` at 25 ms and `492.97` at 12.5 ms). Peak dig flow *rises* to `615.83 L/min` at 6.25 ms.
- **`-22.369 J` full-cycle residual**: Explained as pure O(dt²) post-hoc trapezoidal quadrature error on `lift_swing`/`dump`/`swing_back` after the ZOH boom switch (step `k=76`: `16.61 → 0.19 J` when refining `2.5 → 0.25 ms`, independent of `rtol=1e-6` vs `1e-9`). Not a physics bug.
- **Retiming**: Fixed-path kinematic bound `1.21656` **fails** closed-loop recomputation (`506.21 L/min > 494`). Dig-only `f = 1.35` (`19.25 s`, `+1.25 s`) **passes** strict pooled supply (`476.72 L/min` at `eta=0.85, aux=10 kW`; `484.87` at 25 ms; exact BDF match).
- **Dual-bank asymmetry**: Under provisional 2-bank routing (bucket on P2 alone), `B2` peaks at `336.35 L/min > 247 L/min` even on `dig_1.35`. Pooled feasibility is necessary, not sufficient.
- **Provisional diesel baseline**: On `dig_1.35_cart_strict`, zero torque limiting (`0.000 s`) across all brackets and power channels (vs. `266 rpm` droop / `0.956 s` limiting on 18 s control). Surrogate fuel: `38.0–66.6 g` (`ind_kw`), `54.4–84.3 g` (`bank_kw`), `56.3–86.4 g` (`common_kw`). Dig-only retiming beats uniform `1.30` on fuel/cycle (`69.17` vs `71.60 g` nominal `bank_kw`) due to shorter auxiliary/idle exposure.

## 4. Failed / Rejected Experiments (Do Not Repeat)

- `runs/handover.BPTzLtpR/dig-{1,2,4}.jsonl` — rejected by Codex (substeps shifted phase duration). Use `fixed-{1,2,4,8}.jsonl`.
- First 12-case retiming sweep (`task-109`) — failed with `ValueError: Invalid power series` due to `1e-16` float drift at hold boundary; fixed in `02f8d81`.
- `unif_1.21656_frozen` (`506.21 L/min`) and `dig_1.25_frozen` (`505.50 L/min`) — both fail pooled `494 L/min` after closed-loop recomputation.

## 5. Key Evidence & Artifact Locations

- **Reports**: [CONVENTIONAL_BASELINE_REPORT.md](../baseline/CONVENTIONAL_BASELINE_REPORT.md), [SCIENTIFIC_VERIFICATION_GATE.md](../baseline/SCIENTIFIC_VERIFICATION_GATE.md), [docs/j1_corrections.md](../../j1_corrections.md)
- **Registers**: [docs/j1_resolution.md](../../j1_resolution.md) (52 original), [docs/verification/AUDIT_CROSSWALK.csv](../../verification/AUDIT_CROSSWALK.csv) (100 overlapping), [docs/verification/LABORATORY_VALIDITY_MATRIX.csv](../../verification/LABORATORY_VALIDITY_MATRIX.csv) (39 labs), [docs/parameters/PARAMETER_EVIDENCE_REGISTER.csv](../../parameters/PARAMETER_EVIDENCE_REGISTER.csv) (94 IDs), [docs/parameters/PARAMETER_CONFLICT_REGISTER.csv](../../parameters/PARAMETER_CONFLICT_REGISTER.csv) (11 conflicts), [docs/parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv](../../parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv) (`EXT-1..8`)
- **Independent review**: [docs/verification/ANTIGRAVITY_VERIFICATION_PACKAGE.md](../../verification/ANTIGRAVITY_VERIFICATION_PACKAGE.md)
- **Local run archives (gitignored)**:
  - `runs/j1-retime-20261217/sweep.jsonl`, `diesel_baseline.jsonl`, and `.npz` traces (`base_18s_frozen`, `dig_1.30_cart_strict`, `dig_1.35_cart_strict`, `unif_1.30_frozen`)
  - `runs/handover.BPTzLtpR/fixed-{1,2,4,8}.jsonl`
- **22 Gemini research rounds**: First-pass ingested; see [docs/research/MASTER_RESEARCH_MANIFEST.md](../../research/MASTER_RESEARCH_MANIFEST.md) and [docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv](../../research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv). Never treat Gemini reports as primary OEM evidence.

## 6. Safe Start & Test Commands

```bash
cd /home/ahmed/ahmed/dx300-sim
git status --short --branch
git rev-parse HEAD
source .venv/bin/activate
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 MPLCONFIGDIR=/tmp/mpl
python -m pytest -qs tests/test_j1_contact_hold.py tests/test_j1_retime.py tests/test_j1_diesel_baseline.py
tools/j1_verify_local.sh quick
# Full suite (~3.5 min) + screen + verify:
# tools/j1_verify_local.sh full
```

## 7. Exact Next Experiment & Recommended Sequence

1. **Exact next experiment — `dig_1.35` soil-type & contact-rate sensitivity**:
   - Run `tools/j1_retime.py` on `sand` and `gravel` (not just `clay`) at `f = 1.35` (and check `parts=4`, 12.5 ms contact on `clay`) with `cartesian=True` and strict supply (`eta=0.85, aux=10 kW`). Check whether `dig_1.35` stays strictly feasible across all three soils and whether `B1`/`B2` flow can be kept `≤ 247 L/min` under a dynamic 2-pump bucket-confluence assumption (`bucket -> [0.5, 0.5]`).
2. **Matched-payload protocol for L26/L27 retimed baseline**:
   - Because retiming changed clay payload from `629.47` to `637.89 kg`, investigate whether terminating/scaling `dig` or calibrating `angle_rad`/`drive_kJ` in a *new* candidate config (`configs/27_j1_protocol_v2.yaml`, leaving `27_j1_protocol.yaml` untouched) yields a strictly feasible, matched-payload L26/L27 baseline.
3. **Internal-ODE quadrature option for `tools/j1_energy.py`** *(low-risk numerical polish)*:
   - Adding an optional 4-channel work accumulator state (or finer `0.5 ms` sample grid for post-dig ZOH steps) eliminates the `-22.37 J` O(dt²) trapezoidal quadrature residual without changing dynamics.
4. **Coupled pressure-state prototype (only behind opt-in flag, waiting on `EXT-2`/`EXT-3`)**:
   - Wire `dx300sim/j1_relief.py` and `dx300sim/j1_leak.py` into a standalone 1-axis (boom) coupled testbench to verify dynamic relief heat + cavitation/makeup before attempting 4-axis coupling.
5. **External blockers (require user/advisor action)**:
   - `EXT-1` (OEM pin survey/attachment ID), `EXT-2` (bank routing/pump regulator), `EXT-3` (relief bench curves), `EXT-4` (DE08TIS BSFC/torque/aux map), `EXT-5` (CAD mass/inertia), `EXT-6` (field soil/fault labels), `EXT-7` (Simscape Fluids license), `EXT-8` (advisor scope approval).
