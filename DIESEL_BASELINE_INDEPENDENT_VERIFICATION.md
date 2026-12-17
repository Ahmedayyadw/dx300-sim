# Diesel Baseline Independent Verification — Round 5 (WP05)

Date: 18 December 2026 · Target SHA: `72bae72` · Verification branch: `verify/round-05`

## 1. Independent Verification of `D9` Overload Fix

| Test Case | Bracket | `speed_boundary_hit` | `infeasible_overload` | `stopped_at_s` | `min_rpm` / `max_rpm` | `boundary_clamp_J` | `shaft_residual_J` | Verdict |
|---|---|---:|---:|---:|---|---:|---:|:---:|
| `400 kW` overload (0–2 s) | conservative | True | True | `0.0688 s` | `860.29` / `1900.00` | `0.0 J` | **`−0.002045 J`** | **PASS** (was `−912,598.91 J`) |
| `130 → 0 kW` load drop @ `2020 rpm` | conservative | False | False | `None` | `1993` / `2021.87` | `0.0 J` | **`−0.000694 J`** | **PASS** |
| In-bounds full cycles (`R4`/`R5`) | all 3 | False | False | `None` | ~`1880–1905` | `0.0 J` | `≤ 0.0055 J` | **PASS** |

- **Mathematical consistency**: `VERIFIED`. Stopping cleanly at the last in-bounds RK4 sub-step eliminates all fictitious clamping torque (`boundary_clamp_J = 0.0`).
- **Minor nuance**: Because it breaks at the start of the crossing sub-step (`h ≤ 2.5 ms`), `min_rpm` records `860.29 rpm` rather than interpolating the exact `850.00 rpm` crossing. This is conservative and preserves exact energy conservation.

## 2. Separation of Numerical Consistency vs. Experimental Validation

The surrogate map (`tools/j1_diesel_baseline.py`) is **mathematically consistent** and anchored to three OEM brochure points (`147 kW` net @ `1900 rpm`, `843.37 N·m` @ `1300 rpm`, `224.34 g/kWh` rated). However:
1. It uses a **constant** `pump_efficiency` (`0.78–0.90`), ignoring low-load volumetric/mechanical efficiency collapse.
2. Part-load BSFC curvature, idle fuel rates (`0.45–0.90 g/s`), shaft inertia (`1.8–3.5 kg·m²`), and auxiliary load (`0–15 kW`) are **estimated synthetic brackets** (`EXT-4`).
3. **Experimental fuel validation status**: **NOT VALIDATED.** Do not report `L/h` or `g/t` as real DX300LCA fuel consumption.
