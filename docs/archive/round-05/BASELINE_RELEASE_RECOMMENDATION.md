# Baseline Release Recommendation — Round 5

Date: 18 December 2026 · Evaluated branch: `feat/round-04-closure` (`72bae72e830e89335796907c1e094cb813ebe4e8`)

## 1. Final Numerical Baseline Decision

> ### **2. CONDITIONALLY ACCEPTED FOR LIMITED SIMULATION RESEARCH**

*(Not Decision 1 — unconditional `ACCEPTED FOR NUMERICAL RESEARCH` — because `R5-NEW-01` leaves `integrate_chamber()` vulnerable to `rtol=1e-9` discontinuity crashes and `max_step=inf` pulse skipping, bare `chamber()` still crashes Radau, dual-bank `B2 ≤ 247 L/min` required the newly tested provisional `PARTIAL_CONF [0.35, 0.65]` split rather than Round 4's `SWING_PRIORITY_ROUTING`, and soil fill-mode spans `239–1419 kg` clay / `831–1742 kg` gravel.)*

**Conditions for merging `feat/round-04-closure` into `codex/j1-corrections` (still NOT `master`):**
1. Fix `R5-NEW-01` (`dx300sim/j1_relief.py`): add explicit `max_step` default/warning or piecewise switching-time splits in `integrate_chamber()`.
2. Add `PARTIAL_CONF` (`boom → [0.35, 0.65]` during `lift_swing`/`swing_back`) alongside `SWING_PRIORITY_ROUTING` in `dx300sim/j1_hydraulics.py` (labeled `[ESTIMATED / PROVISIONAL]`), and use `f_dig = 1.50` (`19.80 s`) as the common 3-soil pooled-feasible cycle candidate (or `f_dig = 1.55` for margin under `projected` gravel fill).
3. Correct the swapped `mouth_sweep`/`vertical_gate` sentence in `ENGINEERING_EVIDENCE_HANDOVER.md:13` (for the evidence agent's next revision).
4. Obtain sign-off from a **fresh zero-overlap reviewer session** (since this same conversation thread authored Round 4 commits `a70e179..72bae72`).

## 2. Separate Physical Validation Verdict

> ### **NOT VALIDATED — BLOCKED (`GATE_H = BLOCKED`, `T5/T6 = 0`)**

This model is an **uncalibrated, numerically verified surrogate**, **not** a physically validated DX300LCA digital twin. Real-machine validation cannot be claimed until `EXT-1` through `EXT-8` are closed.
