# DX300 Scientific Verification Gate Status

Date: 17 December 2026 · Branch: `codex/j1-corrections` · HEAD (code): `cdb7253478f3fcf99a341ee7909eed2aaaff4f70` · Full pytest suite: **`288 passed in 194.64s`** (0 warnings, 0 skips, 0 failures)

**Global release decision: FULL L27 TRAINING, L28 BENCHMARKING, AND HYBRID EXPANSION REMAIN ON HOLD.**

| Gate | Scope | Status | Evidence / Key Finding | Blocking Item |
|---|---|---|---|---|
| **Gate 0** | State recovery & immutability | **PASS** | Recovered `52872ea` (3 commits ahead of `b97b62a`); preserved dirty checkout, `runs/runs.csv`, `audits/`, and frozen `rl/01–14`. | None |
| **Gate 1** | Unconstrained supply screen & retiming | **PASS (pooled) / PARTIAL (dual-bank)** | 18 s control fails (`600.97 L/min > 494`). Dig-only `f = 1.35` (`19.25 s`) passes strict pooled supply (`476.72 L/min`, `484.87` at 25 ms, exact BDF match). Provisional 2-bank `B2` still peaks at `336.35 L/min > 247`. | `EXT-2` (OEM bank routing / confluence) |
| **Gate 2** | Mechanical energy & contact discretization | **PARTIAL (software PASS)** | Conservative elastic gradient verified (`< 1e-3 J` drift). `-22.369 J` 18 s residual diagnosed as pure O(dt²) post-hoc trapezoidal quadrature error after ZOH boom switch (`k=76`: `16.61 → 0.19 J` from `2.5` to `0.25 ms`, independent of `rtol`). Opt-in `cartesian_tip_force` removes `1055.36 N·m` pin mismatch. | `EXT-1`, `EXT-5`, `EXT-6` (surveyed pins, CAD inertia, soil data) |
| **Gate 3** | Coupled hydraulic states & relief | **OPEN** | `j1_relief.py` and `j1_leak.py` are isolated component modules only; coupled plant still lacks dynamic chamber pressure, valve discharge, cavitation, and thermal states. | `EXT-2`, `EXT-3` |
| **Gate 4** | Conventional diesel baseline | **PARTIAL (surrogate only)** | `tools/j1_diesel_baseline.py` couples `DieselMap` + PI governor with `|shaft_residual| ≤ 0.0055 J`. Bracketed fuel (`8.5–19.4 L/h` on `dig_1.35`) is a **synthetic surrogate**, not an OEM map. | `EXT-4` (measured DE08TIS BSFC/torque/aux) |
| **Gate 5** | Geometry & L23 working range | **FAIL / BLOCKED** | Design A pin chain (`2.9705 m`) vs official `3.100 m` arm; L23 rank 4/6; reach/depth fail. | `EXT-1` |
| **Gate 6** | Coupled 3D / Simscape Fluids parity | **BLOCKED** | MATLAB R2026b gradient (`0.0023 N·m`) and mount exchange (`8.89e-16 m`) checked. Simscape Fluids license probe returned `0`. | `EXT-7` (Fluids license) |
| **Gate 7** | Controller & RL protocol (L26/L27) | **HOLD** | Causal holds, shared dig prefix, and CPU resume smoke verified. Full L27/L28 withheld until plant is frozen and retimed reference is approved. | `EXT-8` + Gates 1–4 |
| **Gate 8** | Fault detection (ml/01–02) | **OPEN** | Held-out synthetic split (`5/324` FP, `54.55%` drop recall). No real condition labels. | `EXT-6` |
| **Gates 9–12** | Hybrid, HIL, publication, deployment | **HOLD / BLOCKED** | Conditional on Gates 1–8 and advisor scope decision (`DEC-1`). | `EXT-8` |

## W01-05 Contact-Hold Refinement Summary (from `runs/handover.BPTzLtpR/fixed-{1,2,4,8}.jsonl`)

| Contact hold (ms) | Frozen `payload` (kg) | Cart. `payload` (kg) | Frozen `gross` (kJ) | Cart. `gross` (kJ) | Frozen `peak_lpm` | Cart. `peak_lpm` | `first_s` (s) | Frozen mismatch (N·m) | Cart. mismatch (N·m) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 50.00 | 629.469 | 630.938 | 145.280 | 144.981 | 600.981 | 600.648 | 0.900 / 0.895 | 1055.36 | 0.00 |
| 25.00 | 635.864 | 636.814 | 144.689 | 144.604 | 609.770 | 609.500 | 1.2825 | 515.88 | 0.00 |
| 12.50 | 636.335 | 636.631 | 144.505 | 144.432 | 613.516 | 613.436 | 1.2650 | 257.97 | 0.00 |
| 6.25 | 639.030 | 639.134 | 144.366 | 144.329 | 615.833 | 615.792 | 1.2600 | 128.18 | 0.00 |

- Frozen-to-Cartesian difference shrinks monotonically as O(h), and pin-moment mismatch halves cleanly per refinement (`1055 → 516 → 258 → 128 N·m`) vs. `0.00 N·m` for Cartesian tip force.
- The jump of `first_s` from `0.900 s` (50 ms) to `1.2825 s` (25 ms) is a grazing effect: in `[0.8, 1.0] s`, peak flow is `497.00 L/min` at 50 ms vs. `491.56 L/min` at 25 ms and `492.97 L/min` at 12.5 ms.
- Refining the contact step *increases* peak dig flow (`600.98 → 615.83 L/min` at 6.25 ms), which is why `dig_1.35` was verified at 25 ms (`484.87 L/min <= 494`).
