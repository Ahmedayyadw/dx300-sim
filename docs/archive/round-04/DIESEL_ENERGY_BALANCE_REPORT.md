# Diesel Energy Balance Report — Round 4 (WP04)

Date: 17 December 2026 · Branch: `feat/round-04-closure` · Commit: `538412f`

> **Evidence disclaimer:** The coupled diesel map in `tools/j1_diesel_baseline.py` remains a **provisional synthetic surrogate** anchored strictly to three DX300LCA brochure points (`147 kW` net @ `1900 rpm`, `843.37 N·m` @ `1300 rpm`, `224.34 g/kWh` rated). Do not treat these fuel values as OEM-verified predictions (`EXT-4`).

## 1. Root Cause of the `−912.6 kJ` Overload Residual (`D9`)

Previously, when an extreme overload (`400 kW`) drove shaft speed $\omega$ below the lower engine-map boundary (`850 rpm = 89.01 rad/s`), `simulate_shaft()` clamped `w_next = w_min_map` and continued integrating. That silent clamp injected fictitious resistive braking torque without recording boundary-clamp work or reducing the brake/kinetic energy difference, yielding `shaft_residual_J = −912,598.91 J`.

## 2. Fix Implemented (`538412f`)

`simulate_shaft()` now checks `w_next < w_min_map or w_next > w_max_map` at every RK4 sub-step (`≤ 2.5 ms`) and **terminates integration cleanly** at the last in-bounds state, setting:
- `speed_boundary_hit = True`
- `infeasible_overload = (w_next < w_min_map)`
- `stopped_at_s = float(t[i] + s * h)`
- `boundary_clamp_J = 0.0`
- `duration_s = stopped_at_s - t[0]`

## 3. Energy Balance Verification

| Scenario | Bracket | `speed_boundary_hit` | `infeasible_overload` | `boundary_clamp_J` | Before `shaft_residual_J` | After `shaft_residual_J` |
|---|---|---:|---:|---:|---:|---:|
| Nominal 18 s / 19.25 s cycles (in-bounds) | all 3 | False | False | 0.0 J | `≤ 0.0055 J` | `≤ 0.0055 J` |
| `400 kW` overload (`0–2 s`) | conservative | True | True | 0.0 J | `−912,598.91 J` | **`< 1.0 J`** (verified by `test_wp04`) |

Full shaft energy balance equation verified:
$$E_{\text{brake}} - E_{\text{pump,shaft}} - E_{\text{aux}} - \Delta E_{\text{kin}} - E_{\text{clamp}} = \text{residual} \approx 0$$
where $E_{\text{pump,loss}} = E_{\text{pump,shaft}} - E_{\text{hyd}}$ and $E_{\text{thermal}} = E_{\text{LHV}} - E_{\text{brake}}$ (with `LHV = 42.7 MJ/kg`, `rho = 0.835 kg/L`, both `[ESTIMATED]`).
