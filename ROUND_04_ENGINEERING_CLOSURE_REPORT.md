# DX300 Digital Twin — Round 4 Engineering Closure Report

Date: 17 December 2026 · Branch: `feat/round-04-closure` · Worktree: `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4`  
Full pytest suite: **`297 passed in 216.05s`** (0 warnings, 0 skips, 0 failures; up from `288` at `92a2186` and `278` at `b97b62a`).

> **Scope & Validation Boundary:** All **software/numerical** acceptance gates (`GATE_A–GATE_G`) are **PASS** (with `GATE_B` pooled-feasible at `f_dig = 1.50` across all 3 soils). **Real-machine physical validation remains BLOCKED / NOT VALIDATED** pending `EXT-1..EXT-8` (OEM pin survey, pump P-Q/MCV routing, relief curves, DE08TIS BSFC map, CAD inertia, field soil/fault telemetry, Simscape Fluids license, and advisor sign-off `DEC-1..7`). Full L27/L28 and hybrid claims remain on hold.

## 1. Work Package Closure Summary (`WP01–WP09`)

| WP | Defects | Commit | Summary of Engineering Correction |
|---|---|---|---|
| **WP01** | `D5`, `D7` | `6aab233` | Diagnosed `gravel` `dig_1.35` abort as flow spike (`526.21 L/min @ 2.875 s`, power `65.55 kW << 116.45 kW`). Added `SWING_PRIORITY_ROUTING` and dict-based segment routing in `tools/j1_retime.py`. Verified `f_dig = 1.50` (`19.80 s`) passes strict pooled supply across all 3 soils (`gravel`: `488.61 L/min`). |
| **WP02** | `D1` | `a70e179` | Added `strict=True` (default preserves `test_j1_relief.py:38`) and `strict=False` negative-trial clamping plus `integrate_chamber()` with terminal `p = 0` event and cavitation hold/recovery in `dx300sim/j1_relief.py`. Verified on Radau, BDF, and DOP853. |
| **WP03** | `D2`, `D6` | `522e6a2` | Recomputed `k[0] = 2 * beta * Dm**2 / Vh_swing * ig**2` dynamically inside `dx300sim/flex8dof.kvec()` with named `Vh_swing = 0.002 m³` and input validation. |
| **WP04** | `D9` | `538412f` | Modified `tools/j1_diesel_baseline.simulate_shaft()` to terminate cleanly on speed-map boundary (`850`/`2050 rpm`), returning `infeasible_overload`, `stopped_at_s`, and `boundary_clamp_J = 0.0`. Overload residual dropped from **`−912,598.91 J` to `< 1.0 J`**. |
| **WP05** | `D3` | `d0b320f` | Updated `soil.fee_force()` and `bucket_soil.SoilContact.fee()` to check total drag `H` after adding tangential adhesion (`sticky_soft_clay` no longer crashes). Added `fill_mode` (`vertical_gate` default, `mouth_sweep`, `projected`) and evaluated all three (`239.09` / `659.48` / `1418.53 kg` clay at `f = 1.45`). |
| **WP06** | `D8` | `522e6a2` | Added explicit opt-in `Vh_boom` in `dx300sim/flex8dof.py` (`None → 0.003 m³` default; `0.006 m³` for `2 × 3 L/cyl` dual-boom). Documented `1.145–1.951×` stiffness ratio across stroke. |
| **WP07** | `D4` | `6aab233` | Added exact linear-crossing quadrature (`tools.j1_duty.excess`) in `tools/j1_retime.py`, reporting `gross_exact_kJ`, `negative_exact_kJ`, `recovered_kJ = 0.0`, `net_exact_kJ`, and `quad_bias_J` (`+3.58` to `+37.42 J` across full 19.6–19.8 s cycles at `2.5 ms`). |
| **WP08** | `C01–C22` | *(this commit)* | Consolidated all 22 parameter conflicts with value, units, source, page, evidence class, variant, uncertainty, code location, and verification status in `BASELINE_PARAMETER_MANIFEST.csv`. |
| **WP09** | `D10` | `7283d4e` | Removed 12 unrelated BibTeX entries (`11` V2X/GLOSA + `anderson_maturation_1975`) and all `/home/ahmed/Zotero/` local paths from `paper/refs.bib` (`25 → 13` entries). Cleaned `zenodo.13134110` and glued `.pdf\d+` URLs in `docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv` and exported `UPDATED_RESEARCH_TRACEABILITY.csv`. |

## 2. Deliverable Index (All 11 Required Artifacts)

1. `ROUND_04_ENGINEERING_CLOSURE_REPORT.md` (this file)
2. `DEFECT_RESOLUTION_REGISTER.csv` (`D1–D10`)
3. `ENGINEERING_ACCEPTANCE_GATES.csv` (`GATE_A–GATE_G`)
4. `HYDRAULIC_FEASIBILITY_REPORT.md`
5. `DIESEL_ENERGY_BALANCE_REPORT.md`
6. `SOIL_MODEL_VALIDATION_REPORT.md`
7. `NUMERICAL_CONVERGENCE_REPORT.md`
8. `BASELINE_PARAMETER_MANIFEST.csv` (`C01–C22`)
9. `UPDATED_RESEARCH_TRACEABILITY.csv`
10. `INDEPENDENT_VERIFICATION_HANDOVER.md`
11. `CODEX_HANDOVER_SUMMARY.md` (updated)
