# Soil Model Validation Report — Round 4 (WP05)

Date: 17 December 2026 · Branch: `feat/round-04-closure` · Commit: `d0b320f`

## 1. Sticky Soft Clay Crash (`NEW-02 / D3`) — RESOLVED

Previously, `dx300sim/soil.py:85` rejected `P < 0` *before* adding the positive tangential blade-adhesion vector $C_a = c_a w d \cot \alpha$ (`blade_components`). At shallow rake angle ($\alpha = 10^\circ$) in cohesive/adhesive clay (`sticky_soft_clay`: $\rho = 1800\text{ kg/m}^3, c = 10\text{ kPa}, \phi = 15^\circ, \delta = 10^\circ, c_a = 10\text{ kPa}$), `N_a < 0` drove `P < 0` even though total drag `H` was strictly positive.  
Both `soil.fee_force()` and `bucket_soil.SoilContact.fee()` now evaluate `blade_components()` and reject only when `P < 0 and H < 0`. Verified in `tests/test_round04_closure.py::test_wp05_sticky_clay_and_fill_modes`.

## 2. Bucket Fill-Mode Comparison (`NEW-01 / C18`)

Added three explicit modes to `bucket_soil.SoilContact(..., fill_mode=...)`:
- `vertical_gate` *(default, preserves pinned 629.47 kg parity)*: projects `v` onto `v_ref` and zeros fill whenever `v[1] > 0 or v_ref[1] > 0`.
- `mouth_sweep` *(opt-in)*: `forward = max(0, v · (-bl))` along the reversed tip-to-pivot chord `-bl`.
- `projected` *(opt-in, legacy `70163d6`)*: `forward = max(0, v · v_ref / ||v_ref||)` with no upward cutoff.

### Actual Observed Results (`clay`, `f_dig = 1.45`, `T = 19.60 s`, `cartesian = True`)

| `fill_mode` | Strict feasible | `Q_max` (L/min) | Payload (kg) | Fill (% of 2286 kg) | Gross (kJ) | Exact (kJ) | Closure residual (J) | Surrogate fuel nom. (g) |
|---|:---:|---:|---:|---:|---:|---:|---:|---:|
| `mouth_sweep` | **PASS** | 445.46 | **239.09** | 10.5% | 402.60 | 402.59 | −31.70 | 61.17 |
| `vertical_gate` (default) | **PASS** | 452.56 | **659.48** | 28.8% | 433.47 | 433.46 | −22.10 | 65.37 |
| `projected` | — (unc.) | 442.20 | **1418.53** | 62.1% | 481.41 | 481.37 | −2.52 | 69.31 |

## 3. Physical Interpretation & Limitation
- All three modes pass pooled flow (`≤ 494 L/min`) and yield zero fill on pure vertical exit (`v = [0, 1]`) in `test_wp05`.
- **Honest finding on `mouth_sweep`**: Using the straight tip-to-pivot chord `-bl` (`L3 = 1.802 m`) is *too conservative* (`239.09 kg`, `10.5%` fill) because during bucket curl (`q4: 0° → −70°`), the tip moves mostly perpendicular to `-bl` rather than parallel to it. A physically accurate mouth-sweep criterion requires the true 2D bucket opening-plane normal (tip-to-heel/pin geometry, `EXT-1`) calibrated against weigh-scale quarry payload data (`EXT-6`).
- Therefore, `vertical_gate` is retained as the default to preserve pinned baseline parity, and the `239–1419 kg` spread must be treated as an epistemic soil-capture uncertainty bound until `EXT-6` is acquired.
