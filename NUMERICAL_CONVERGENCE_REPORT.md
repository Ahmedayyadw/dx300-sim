# Numerical Convergence & Stiffness Report — Round 4 (WP02, WP03, WP06, WP07)

Date: 17 December 2026 · Branch: `feat/round-04-closure`

## 1. Solver Stability Across Cavitation (`WP02 / D1`, `a70e179`)

- `dx300sim/j1_relief.chamber(..., strict=True)` preserves the strict `ValueError` guard on `pressure_pa < 0` required by `tests/test_j1_relief.py:38`.
- `strict=False` evaluates negative implicit-solver trial states at `p_eff = 0.0` with non-negative makeup (`rate_pa_s >= 0` when draining).
- `dx300sim/j1_relief.integrate_chamber()` enforces a terminal `p = 0` event and resumes cleanly through cavitation hold and subsequent refill. Verified on **Radau**, **BDF**, and **DOP853** (`tests/test_round04_closure.py::test_wp02_integrate_chamber_cavitation_and_recovery`).

## 2. Dynamic Swing Stiffness Propagation (`WP03 / D2`, `522e6a2`)

`dx300sim/flex8dof.kvec()` now recomputes `k[0] = 2 * beta * Dm**2 / Vh_swing * ig**2` on every call (with named `Vh_swing = 0.002 m³` and input validation):
- Default parameters: bit-for-bit identical to prior `2.4028147e7 N·m/rad`.
- `beta: 1.5 → 1.0 GPa`: `k[0]` updates to `1.6018765e7 N·m/rad` (`0.6667×`, previously stale).
- `ig: 129.293 → 133.377`: `k[0]` updates by `(133.377/129.293)² = 1.0642×` (previously stale).

## 3. Dual-Boom Dead Volume Sensitivity (`WP06 / D8 / C14`, `522e6a2`)

Added opt-in `Vh_boom` in `dx300sim/flex8dof.py` (`None` defaults to `Vh = 0.003 m³` for backward compatibility; `0.006 m³` represents `2 × 3 L` per cylinder for the equivalent dual-boom model).

| Stroke position | `k_boom(Vh = 0.003 m³) / k_boom(Vh = 0.006 m³)` | Physical interpretation |
|---|---:|---|
| `x = 0` (fully closed) | **1.9510×** | Head chamber dominated by dead volume |
| `x = s/2` (mid-stroke) | **1.1447×** | Cylinder volume dominates; `14.5%` stiffness shift |
| `x = s` (fully extended) | **1.7279×** | Rod chamber dominated by dead volume |

## 4. Sign-Crossing Quadrature Convergence (`WP07 / D4`, `6aab233`)

- Single symmetric crossing `[+100, −100]` over `50 ms`: `trapezoid(max(P, 0))` = `2.50` vs. exact linear crossing (`tools.j1_duty.excess`) = `1.25` (**`2.00×`** overestimate).
- Asymmetric crossing `[+30, −90]` over `40 ms`: `0.60` vs. `0.15` (**`4.00×`** overestimate).
- 3.8 s clay dig (25 crossings across 4 axes):
  - `2.5 ms` grid: `+0.3902 J` (`+0.00027%` pos, `+0.01378%` neg; cancels identically in `pos − neg`).
  - `50 ms` coarse grid: **`+85.6545 J`**.
- Full-cycle ZOH boom-step quadrature residual (`k=76`): `16.609 J` at `2.5 ms` → `0.191 J` at `0.25 ms` (independent of `rtol = 1e-6` vs `1e-9`).
- `tools/j1_retime.py` now reports `gross_exact_kJ`, `negative_exact_kJ`, `recovered_kJ = 0.0`, `net_exact_kJ`, and `quad_bias_J` on every run.
