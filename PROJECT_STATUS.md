# Project status

## 16 December 2026

[PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) is a draft from
`feat/b1-lqr-adrc` to `master`. Keep it open pending engineering review and explicit
merge approval. The [README](README.md) now covers B1 and Labs 22–28.

## Verified

- Clean feature baseline at 2e016e5 had 105 passing tests. Linux Python 3.12.3
  now reports 117 passed, four Gymnasium warnings. See [engineering review](docs/engineering_review.md).
- [3D-4](docs/moving_arm.md) executed locally on MATLAB R2026b Update 3. The original
  export reproduced byte for byte. The initialized unshifted arm failed the screen.
  Offline replay with preview passed for all three cylinders.
- [Lab 28](docs/soil_sensitivity.md) covers 20 soil combinations at two update
  periods plus clay controls and a four-period refinement. Peak loads are
  sensitive to update period. Both logged runs started from clean code.

## Done

| Area | Status | Main files |
|---|---|---|
| Boom-only study, Labs 03–14 (archived) | Done, frozen | `rl/01`–`rl/14`, `paper/` |
| 8-DOF simulation | Software checks and limited specification comparison | `dx300sim/flex8dof*.py`, `matlab/flex8dof/` |
| P1 benchmark at 323.6 bar (PD, residual/plain SAC, BC), Labs 15–20b | Done, on `master` | `rl/20_p1_summary_relief3236.csv` |
| Lab 21 working cycle + force atlas DC1–DC4 | Done, on `master` | `rl/21_*`, `matlab/flex8dof/run_12_force_atlas.m` |
| B1: LQR and ADRC boom baselines, 100 unseen moves × 4 payloads | Done | `rl/b1_summary.csv` |
| B1 relief-cap run (oil column capped at relief) | Done; summary added 16 Dec | `rl/b1_summary_cap.csv` |
| L22 prescribed path | Corrected external torque sign, clay arm ratio 0.590 | `dx300sim/bucket_soil.py`, `dx300sim/soil.py`, `rl/22_*` |
| L23 working range vs brochure (6 dims, max error 2.63 %) | Done | `rl/23_working_range.csv` |
| L24 realistic 18.0 s cycle (lift overlapped with swing) | Done | `rl/24_*`, `configs/24_flex8dof_cycle_fast.yaml` |
| L25 soil in the closed-loop cycle (+ stiff digging mode); L25b pin loads with soil | Done | `rl/25_cycle_soil_summary.csv`, `rl/25b_pin_loads_soil.csv` |
| L26/L27 PD, LQR, ADRC (+ digging mode) on the soil cycle | Done | `rl/26_cycle_controllers.csv` |
| J1 honest-limits table + Model-section writing plan | Done (Ahmed writes the prose) | `docs/j1_model_and_limits_plan.md` |
| L28 factorial soil sensitivity | Simulated, uncalibrated | `rl/28_soil_sensitivity.csv`, `rl/28_corner.csv` |

## Partial / open

- Motion replay without preview, loaded motion, shared pump and dynamic relief.
- Dealer verification of cylinder lengths, pin locations, mass properties, swing
  relief units and bucket width. Confirm primary soil references.
- No field validation of tracking, pressures, structural loads or energy.

## Known issues

- ruff reports ~1,400 findings, nearly all in the frozen labs and old scripts; black would reformat 76 files.
  Not fixed on purpose (frozen labs). New code should pass ruff/black.
- Labs 22, 23, 25, 25b, 26 have no Hydra config in `configs/` (CLAUDE.md asks for one in new labs).
- No CI workflow (`.github/` has issue/PR templates only).
- Uncapped B1 LQR reaches −338.023 bar on the rod side. See the signed-pressure audit.
