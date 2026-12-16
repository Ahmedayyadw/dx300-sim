# Project status

## 16 Dec 2026 engineering review

[PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) is a draft. Hold merge for engineering review and explicit approval. Lab 28 adds a paired-period soil grid. Moving-arm force agreement remains open.

Last updated: 16 Dec 2026 (handover from Claude Code to Claude). Branch with the newest work:
`feat/b1-lqr-adrc` (not merged into `master` yet).

## Verified this session

- `pytest -q`: 90 passed on `master`; 105 passed on `feat/b1-lqr-adrc` after merging `master` into it
  (Python 3.13, CPU, requirements.txt + requirements-math.txt).
- `master` merges into `feat/b1-lqr-adrc` with no conflicts (done, merge commit on the branch).
- `rl/b1_summary.csv` is reproduced exactly by `python tools/b1_table.py` (test `tests/test_b1_table.py`).

## Done

| Area | Status | Main files |
|---|---|---|
| Boom-only study, Labs 03–14 (archived) | Done, frozen | `rl/01`–`rl/14`, `paper/` |
| 8-DOF model, validated vs official data | Done | `dx300sim/flex8dof*.py`, `matlab/flex8dof/` |
| P1 benchmark at 323.6 bar (PD, residual/plain SAC, BC), Labs 15–20b | Done, on `master` | `rl/20_p1_summary_relief3236.csv` |
| Lab 21 working cycle + force atlas DC1–DC4 | Done, on `master` | `rl/21_*`, `matlab/flex8dof/run_12_force_atlas.m` |
| B1: LQR and ADRC boom baselines, 100 unseen moves × 4 payloads | Done | `rl/b1_summary.csv` |
| B1 relief-cap run (oil column capped at relief) | Done; summary added 16 Dec | `rl/b1_summary_cap.csv` |
| L22 bucket-soil force (FEE, 5 components, 3 soils) | Done | `dx300sim/bucket_soil.py`, `dx300sim/soil.py`, `rl/22_*` |
| L23 working range vs brochure (6 dims, max error 2.63 %) | Done | `rl/23_working_range.csv` |
| L24 realistic 18.0 s cycle (lift overlapped with swing) | Done | `rl/24_*`, `configs/24_flex8dof_cycle_fast.yaml` |
| L25 soil in the closed-loop cycle (+ stiff digging mode); L25b pin loads with soil | Done | `rl/25_cycle_soil_summary.csv`, `rl/25b_pin_loads_soil.csv` |
| L26/L27 PD, LQR, ADRC (+ digging mode) on the soil cycle | Done | `rl/26_cycle_controllers.csv` |
| J1 honest-limits table + Model-section writing plan | Done (Ahmed writes the prose) | `docs/j1_model_and_limits_plan.md` |

## Partial / open

- **3D-4 Simscape cross-check:** DX300 pins, masses, closed lengths in the MathWorks excavator model; boom
  force matches Python (corr 0.87, 1–2 % per phase), statics confirmed, bucket ok; **arm in motion still
  open**. Needs MATLAB R2026b (cannot run in the cloud session). `matlab/excavator3d/dx300_excavator/`.
- **README on the branch:** now the `master` full-arm README; it does not yet describe B1 or Labs 22–27.
- **[CHECK] items** in `docs/j1_model_and_limits_plan.md` (closed lengths, bucket width/mass, swing relief
  source, McKyes equation numbers, cycle-time citation) need primary sources or the dealer data.

## Known issues

- ruff reports ~1,400 findings, nearly all in the frozen labs and old scripts; black would reformat 76 files.
  Not fixed on purpose (frozen labs). New code should pass ruff/black.
- Labs 22, 23, 25, 25b, 26 have no Hydra config in `configs/` (CLAUDE.md asks for one in new labs).
- No CI workflow (`.github/` has issue/PR templates only).
- Short pressure spikes ~1 % above relief without the relief cap (J1 limit #11).
