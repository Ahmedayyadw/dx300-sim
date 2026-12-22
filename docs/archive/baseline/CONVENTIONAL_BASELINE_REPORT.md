# DX300LCA Conventional Diesel-Hydraulic Baseline Report

Date: 17 December 2026 · Branch: `codex/j1-corrections` · Implementation SHA: `cdb7253478f3fcf99a341ee7909eed2aaaff4f70`

> [!WARNING]
> **EVIDENCE CLASSIFICATION — PROVISIONAL SURROGATE, NOT AN OEM MAP.**
> No measured DE08TIS BSFC surface, valve-bank routing map, or pump efficiency map is bundled in this repository (see `EXT-2` and `EXT-4` in [EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv](../../parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv)). All fuel numbers below are bracketed synthetic surrogates anchored **only** to three published DX300LCA brochure points. **Do not cite them as verified OEM fuel predictions or claim hybrid savings from them.**

## 1. Purpose and Control Trajectory

The historical 18 s fast clay cycle ([configs/24_flex8dof_cycle_fast.yaml](../../../configs/24_flex8dof_cycle_fast.yaml)) is preserved untouched as the **failing control**:
- Full-cycle unconstrained screening (`tools/j1_retime.py`, `2.5 ms` grid, Radau) reproduces `432.655340 kJ` gross positive actuator work and `629.4686 kg` collected clay payload (`0` relief-clipped samples).
- Peak pooled inlet demand is `600.97 L/min` during `dig` (`106.97 L/min` above the `494 L/min` official `2 × 247 L/min` pooled pump rating), with `0.8031 L` excess volume.
- **Even powered-only inlet flow (`588.35 L/min`) exceeds `494 L/min`**, proving the violation is not an artifact of overrunning makeup flow.
- All three non-dig segments remain below `494 L/min`: `lift_swing` (`426.47 L/min`), `dump` (`290.54 L/min`), `swing_back` (`279.06 L/min`).

## 2. Trajectory Retiming & Strict Shared-Supply Verification

Separate retimed references were generated with `tools/j1_retime.py` (exact waypoint poses preserved; velocities scaled by `1/f`, accelerations by `1/f²`) and recomputed in full closed-loop dynamics (soil contact + optional pose-updated Cartesian tip force `cartesian_tip_force=True`).

Raw outputs: `runs/j1-retime-20261217/sweep.jsonl` (gitignored local run archive).

| Case | Mode | Factor | `T` (s) | `dig` (s) | Pooled ≤ 494 | `Q_max` (L/min) | `Q_pow` (L/min) | `B1` / `B2` (L/min)* | `P_ind` / `P_bnk` / `P_com` (kW) | Payload (kg) | Gross work (kJ) | Specific (kJ/kg) | Pin mismatch (N·m) |
|---|---|---:|---:|---:|:---:|---:|---:|---|---:|---:|---:|---:|---:|
| `base_18s_frozen` | control | 1.00000 | 18.00 | 3.76 | FAIL | 600.97 | 588.35 | 262.82 / 430.10 | 102.50 / 118.91 / 118.91 | 629.47 | 432.66 | 0.6873 | 1055.36 |
| `base_18s_cartesian` | control | 1.00000 | 18.00 | 3.76 | FAIL | 600.63 | 588.03 | 262.81 / 429.19 | 102.12 / 118.29 / 118.29 | 630.94 | 432.44 | 0.6854 | 0.00 |
| `unif_1.21656_frozen` | uniform | 1.21656 | 21.75 | 4.53 | FAIL | 506.21 | 496.94 | 214.04 / 360.38 | 85.08 / 99.03 / 99.03 | 652.04 | 418.79 | 0.6423 | 884.88 |
| `unif_1.30_frozen` | uniform | 1.30000 | 23.20 | 4.83 | PASS | 489.53 | 480.61 | 199.79 / 346.31 | 79.35 / 92.31 / 92.31 | 647.87 | 414.00 | 0.6390 | 823.17 |
| `dig_1.25_frozen` | dig-only | 1.25000 | 18.90 | 4.65 | FAIL | 505.50 | 495.96 | 263.07 / 358.30 | 81.64 / 94.89 / 97.25 | 661.28 | 434.41 | 0.6569 | 851.52 |
| `dig_1.30_cart_strict` | dig-only | 1.30000 | 19.10 | 4.83 | **PASS** | 489.25 | 480.36 | 262.95 / 345.57 | 78.84 / 91.06 / 97.22 | 649.25 | 432.91 | 0.6668 | 0.00 |
| `dig_1.35_cart_strict` | dig-only | 1.35000 | 19.25 | 5.00 | **PASS** | 476.72 | 467.65 | 262.74 / 336.35 | 75.77 / 87.57 / 96.64 | 637.89 | 432.23 | 0.6776 | 0.00 |
| `dig_1.35_cart_p2` (25 ms) | dig-only | 1.35000 | 19.25 | 5.00 | **PASS** | 484.87 | 474.82 | 262.71 / 339.99 | 76.50 / 88.44 / 96.69 | 641.66 | 432.15 | 0.6735 | 0.00 |
| `dig_1.35_cart_bdf` (BDF) | dig-only | 1.35000 | 19.25 | 5.00 | **PASS** | 476.72 | 467.65 | 262.74 / 336.35 | 75.77 / 87.57 / 96.64 | 637.89 | 432.23 | 0.6776 | 0.00 |

\* `B1` / `B2` are **provisional** tandem two-bank peaks (`PROVISIONAL_CONFLUENCE`: swing→P1, boom→50/50, arm→50/50, bucket→P2; `[ESTIMATED / CHECK]`).

### Key findings
1. **The fixed-path kinematic bound (`1.21656`) fails when dynamics are recomputed** (`506.21 L/min` > `494 L/min`, `0.0060 L` excess) because closed-loop tracking and collected payload change (`629.47 → 652.04 kg`, `+3.6%`).
2. **Dig-only retiming at `f = 1.35` (`19.25 s`, `+1.25 s`) is the recommended pooled-feasible candidate**:
   - Passes strict shared supply (`reject_shortfall=True`) at `147 kW` net, `eta_pump = 0.85`, `aux = 10 kW`, and `494 L/min`.
   - Survives 25 ms contact-step refinement (`484.87 L/min`, `9.1 L/min` margin).
   - Matches BDF to 5 significant figures (`476.72 L/min`, `432.23 kJ`, `637.89 kg`).
   - Eliminates frozen-torque pin-moment mismatch (`1055.36 → 0.00 N·m`).
3. **Provisional dual-bank asymmetry (`B2 > 247 L/min`)**: Under fixed 50/50 boom/arm confluence with bucket on P2 alone, `B2` still peaks at `336.35 L/min` (> `247 L/min` per pump) during `dig`, and `B1` reaches `262.74 L/min` during `lift_swing`. **Pooled `494 L/min` feasibility is necessary but not sufficient** without OEM valve-bank confluence/priority data (`EXT-2`).
4. **Matched-payload caveat**: Collected clay mass shifts slightly across retimed cases (`629.47–661.28 kg`, up to `+5%`). Always compare specific energy (`kJ/kg`) and specific fuel (`g/t`), never raw work alone.

## 3. Provisional Coupled Diesel-Shaft Baseline

Coupled via `tools/j1_diesel_baseline.py` using `dx300sim.j1_engine.DieselMap` and a clamped PI governor integrating $J \dot{\omega} = \tau_{\text{eng}} - \tau_{\text{pump}} - \tau_{\text{aux}}$ (RK4, `≤ 2.5 ms` sub-steps).

**Brochure anchors (confirmed DX300LCA)**: `147 kW` net @ `1900 rpm` (`738.81 N·m`), `86 kgf·m` (`843.37 N·m`) @ `1300 rpm`, `165 g/(PS·h)` (`224.34 g/kWh`) at rated point only.  
**Estimated bracket assumptions (`[ESTIMATED / CHECK]`)**:
- `optimistic`: `eta_pump = 0.90`, `aux = 0 kW`, `bsfc_scale = 0.70`, `idle_rated = 0.45 g/s`, `J = 3.5 kg·m²`.
- `nominal`: `eta_pump = 0.85`, `aux = 8 kW`, `bsfc_scale = 1.00`, `idle_rated = 0.65 g/s`, `J = 2.5 kg·m²`.
- `conservative`: `eta_pump = 0.78`, `aux = 15 kW`, `bsfc_scale = 1.35`, `idle_rated = 0.90 g/s`, `J = 1.8 kg·m²`.
- Fuel density `0.835 kg/L`, LHV `42.7 MJ/kg`.

Raw outputs: `runs/j1-retime-20261217/diesel_baseline.jsonl`. All runs closed shaft energy balance within `|residual| ≤ 0.0055 J`.

| Case | Power channel | Bracket | `E_hyd` (kJ) | `E_pump` (kJ) | `E_aux` (kJ) | `E_brake` (kJ) | Fuel (g) | Rate (L/h) | Specific (g/t) | Eff. BSFC (g/kWh) | Max droop (rpm) | Torque-lim (s) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `base_18s_frozen` (FAIL) | `bank_kw` | conservative | 670.6 | 859.8 | 270.0 | 1129.9 | 81.80 | 19.59 | 129.96 | 260.6 | **266.0** | **0.956** |
| `dig_1.35_cart_strict` | `ind_kw` | optimistic | 432.2 | 480.3 | 0.0 | 480.3 | 38.01 | 8.51 | 59.59 | 284.9 | 13.9 | 0.000 |
| `dig_1.35_cart_strict` | `ind_kw` | nominal | 432.2 | 508.5 | 154.0 | 662.5 | 52.40 | 11.74 | 82.15 | 284.8 | 14.7 | 0.000 |
| `dig_1.35_cart_strict` | `ind_kw` | conservative | 432.2 | 554.1 | 288.7 | 842.9 | 66.59 | 14.91 | 104.39 | 284.4 | 15.9 | 0.000 |
| `dig_1.35_cart_strict` | `bank_kw` | optimistic | 674.2 | 749.1 | 0.0 | 749.4 | 54.37 | 12.18 | 85.23 | 261.2 | 16.3 | 0.000 |
| `dig_1.35_cart_strict` | `bank_kw` | nominal | 674.2 | 793.2 | 154.0 | 947.4 | 69.17 | 15.49 | 108.43 | 262.8 | 17.2 | 0.000 |
| `dig_1.35_cart_strict` | `bank_kw` | conservative | 674.2 | 864.3 | 288.7 | 1153.2 | 84.28 | 18.88 | 132.13 | 263.1 | 18.7 | 0.000 |
| `dig_1.35_cart_strict` | `common_kw` | optimistic | 704.9 | — | — | — | 56.34 | 12.62 | 88.32 | — | 18.4 | 0.000 |
| `dig_1.35_cart_strict` | `common_kw` | nominal | 704.9 | — | — | — | 71.15 | 15.93 | 111.54 | — | 19.2 | 0.000 |
| `dig_1.35_cart_strict` | `common_kw` | conservative | 704.9 | — | — | — | 86.42 | 19.36 | 135.48 | — | 20.9 | 0.000 |
| `unif_1.30_frozen` | `bank_kw` | nominal | 635.9 | 748.1 | 185.6 | 933.8 | 71.60 | 13.31 | 110.52 | 276.0 | 18.1 | 0.000 |

### Powertrain takeaways
1. **`dig_1.35_cart_strict` eliminates engine lugging**: Zero torque limiting (`0.000 s`) across all 3 brackets and all 3 power channels (`ind_kw`, `bank_kw`, `common_kw`), vs. `0.956 s` torque limiting and `266.0 rpm` droop on the failing 18 s control under conservative `bank_kw`.
2. **Per-pump displacement fits inside both candidates**: Under `dig_1.35_cart_strict`, peak pooled displacement at `1900 rpm` is `125.45 cc/rev` per pump (`127.60 cc/rev` at 25 ms contact refinement), below both the `140 cc/rev` K5V140 frame and the `131 cc/rev` candidate installed displacement (conflict `C03`).
3. **Dig-only retiming beats uniform retiming on fuel per cycle**: Although `unif_1.30_frozen` (`23.20 s`) reduces hydraulic work (`635.9` vs `674.2 kJ` on `bank_kw`), its `+3.95 s` longer duration adds `31.6 kJ` of auxiliary load and pushes the engine into worse part-load BSFC (`276.0` vs `262.8 g/kWh`), burning `71.60 g` vs `69.17 g` (`110.52` vs `108.43 g/t`).
4. **Valve metering dominates the hydraulic energy gap**: Moving from ideal independent-branch (`432.2 kJ`) to provisional 2-bank load-sensing (`674.2 kJ`) adds `+242.0 kJ` (`+56%`) of throttling/pressure-matching loss per cycle — confirming that `EXT-2` valve-bank routing is the single largest unmodeled hydraulic loss term.

## 4. Reproduction Commands

```bash
source .venv/bin/activate
python -m tools.j1_retime --mode dig --factors 1.0 1.25 1.30 1.35 --cartesian
python -m tools.j1_retime --mode dig --factors 1.35 --cartesian --strict --eff 0.85 --aux-kw 10.0
python -m tools.j1_diesel_baseline --mode dig --factor 1.35 --cartesian --power-channel bank_kw --strict
```
