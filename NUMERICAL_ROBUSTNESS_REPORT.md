# Numerical Robustness Report — Round 5 (WP06)

Date: 18 December 2026 · Target SHA: `72bae72` · Verification branch: `verify/round-05`

## 1. New Round 5 Solver Finding (`R5-NEW-01`) — `integrate_chamber()`

Independent stress testing of `dx300sim/j1_relief.integrate_chamber()` (`a70e179`) uncovered **three concrete limitations** (encoded as strict xfails in `tests/test_verify_round05.py`):

1. **`R5-NEW-01a` — Bare `chamber()` still crashes Radau:** By design (`strict=True` default to keep `tests/test_j1_relief.py:38` passing), calling `R.chamber()` directly inside `solve_ivp(..., method="Radau")` raises `ValueError: Invalid chamber or relief input` even with a terminal `p = 0` event.
2. **`R5-NEW-01b` — Tight tolerance crash on discontinuous port jump:** Under `rtol = 1e-9, atol = 1e-7`, `Radau` crashes in `sol2` (`j1_relief.py:110`) with `RuntimeError: Post-cavitation chamber integration failed: Required step size is less than spacing between numbers.` at the `t = 0.005 s` step discontinuity in `port_fn`. (`rtol = 1e-3` and `1e-6` both pass and return `5.000000 MPa`.)
3. **`R5-NEW-01c` — Default `max_step = inf` skips short refill pulses:** On a multi-cavitation pulse (`port = 0` `[0, 4 ms]`, `3e-3 m³/s` `[4, 8 ms]`, `0` `[8, 15 ms]`, exact `max_p = 8.0 MPa`, `end_p = 1.0 MPa`):
   - Default `max_step = inf`: `Radau` and `BDF` report `max_p = 1.00 MPa, end_p = 0.00 MPa` (**completely miss the 4 ms refill pulse!**), while `DOP853` gets `max_p = 8.00 MPa, end_p = 1.00 MPa`.
   - With `max_step = 5e-4 s`: **all three agree with exact analytics** — `Radau` (`8.0000 / 1.0000 MPa`), `BDF` (`8.0000 / 1.0000 MPa`), `DOP853` (`7.9998 / 0.9998 MPa`).

## 2. Soil Model Admissibility at Extreme Rake Angles (`D3`)

`sticky_soft_clay` ($\rho = 1800, c = 10\text{ kPa}, \phi = 15^\circ, \delta = 10^\circ, c_a = 10\text{ kPa}$) returns finite positive `H` across `[1°, 85°]` with zero crashes:
- `1.0°`: `P = −105,154.8 N, H = +56,360.3 N, V = −104,556.8 N` *(unphysical tensile `P` singularity outside `[10°, 90°]`)*
- `10.0°` (lower bound in `bucket_soil.py`): `P = −1,500.3 N, H = +7,052.3 N, V = −2,743.9 N`
- `30.0°`: `P = +2,053.9 N, H = +3,630.8 N, V = +239.4 N`
- `45.0°`: `P = +2,702.0 N, H = +3,547.4 N, V = +215.8 N`
- `85.0°`: `P = +5,569.5 N, H = +5,665.0 N, V = −1,819.4 N`

**Recommendation:** Warn or enforce `alpha_deg >= 10°` in `fee_force()` when `P < 0`, since `bucket_soil.py` already clips to `[10°, 90°]`.

## 3. Stiffness & Quadrature Robustness
- `kvec()` propagates `beta`, `ig`, `Vh_swing`, and `Vh_boom` identically to closed-form expectations (`test_r5_d2_d8`).
- Full-cycle `quad_bias_J` at `2.5 ms` is `+3.58` to `+37.42 J` (`0.0008%–0.0078%`), removed cleanly by `gross_exact_kJ`.
- **Verdict on Round 4 acceptance criteria**: `GATE_D` numerical criteria were **too permissive** for `integrate_chamber()` because they did not test discontinuous port steps at `rtol = 1e-9` or short-pulse skipping with `max_step = inf`.
