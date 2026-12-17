# DX300LCA Conditional Numerical Baseline Release Manifest (`v0.6-rc1`)

Date: 18 December 2026 · Branch: `feat/round-06-controller-bench` · Worktree: `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r6`  
Code commit anchor: `4f02c1f` (includes `72bae72` Round 4 closure + `7e29ac5` `R5-NEW-01` fix + `4f02c1f` `PARTIAL_CONFLUENCE_ROUTING`)

> **Classification:** **`CONDITIONALLY ACCEPTED FOR LIMITED SIMULATION RESEARCH`** *(Round 5 verdict, with `R5-NEW-01b/c` and `PARTIAL_CONFLUENCE_ROUTING` now integrated).*  
> **Physical Validation Status:** **`NOT VALIDATED — BLOCKED (`EXT-1..EXT-8`)`**. Do NOT describe this release as a physically validated DX300LCA digital twin.

## 1. Baseline Configuration
- **Machine model**: 8-DOF flexible-joint planar front attachment + swing (`dx300sim/flex8dof.py`), `elastic_gradient=True`, `strict_geometry=True`, `cartesian_tip_force=True`, `boom_losses=True`, `relief=True` (`323.61945 bar` main, `275 bar` swing).
- **Dynamic stiffness**: `k[0]` recomputed dynamically from `beta`, `Dm`, `Vh_swing = 0.002 m³`, `ig`. Opt-in `Vh_boom` (`None → 0.003 m³` default; `0.006 m³` for `2 × 3 L/cyl` dual-boom).
- **Parameter manifest**: `BASELINE_PARAMETER_MANIFEST.csv` (all 22 conflicts `C01–C22`).
- **Solver configuration**: `scipy.integrate.solve_ivp(..., method="Radau", rtol=1e-6, atol=1e-8)`, `dt = 0.05 s` control hold, `fine_s = 0.0025 s` sampling grid. Isolated chamber: `dx300sim/j1_relief.integrate_chamber()` (`strict=False` trial clamping, default `max_step = (t_end - t_start)/200`, piecewise `switch_times`, terminal `p = 0` event).
- **Hydraulic supply & routing**: Strict pooled supply (`494.0 L/min`, `147.0 kW` net, `eta = 0.85`, `aux = 10.0 kW`, `reject_shortfall = True`). Provisional dual-bank routing: `PARTIAL_CONFLUENCE_ROUTING` (`dig`/`dump`: 50/50 boom/arm/bucket; `lift_swing`/`swing_back`: swing → P1, boom → `[0.35, 0.65]`, arm → 50/50; `[ESTIMATED / NOT OEM]`).
- **Reference trajectory**: `f_dig = 1.50` (`T = 19.80 s`, stretched `dig` segment of `configs/24_flex8dof_cycle_fast.yaml`; original `18.00 s` file preserved untouched as failing control).
- **Soil model alternatives**: `vertical_gate` *(default)*, `mouth_sweep` *(opt-in)*, `projected` *(opt-in)* in `dx300sim/bucket_soil.py`. Adhesion-inclusive admissibility (`soil.py`).
- **Engine model assumptions**: Provisional synthetic surrogate (`tools/j1_diesel_baseline.py`), 3 brackets (`optimistic`, `nominal`, `conservative`), anchored strictly to 3 brochure points (`147 kW @ 1900 rpm`, `843.37 N·m @ 1300 rpm`, `224.34 g/kWh` rated). Terminates cleanly on speed-map boundary (`850`/`2050 rpm`, `|shaft_residual_J| < 0.01 J`).
- **Energy quadrature**: Exact linear-crossing (`tools.j1_duty.excess`) reported as `gross_exact_kJ`, `negative_exact_kJ`, `recovered_kJ = 0.0`, `net_exact_kJ`.

## 2. External Evidence Blockers (`EXT-1..EXT-8`)
`EXT-1` (pin survey/L23), `EXT-2` (pump P-Q & MCV `SP001752`), `EXT-3` (relief curves & `Vh`), `EXT-4` (`DE08TIS` BSFC map), `EXT-5` (masses, `1,080 kg` cyls, inertia, swing ratio), `EXT-6` (soil & quarry telemetry/faults), `EXT-7` (Simscape Fluids license), `EXT-8` (advisor `DEC-1..7` & fresh zero-overlap reviewer).

## 3. Authorized vs. Prohibited Activities
- **Authorized (with limitations)**: `A` PID/LQR/ADRC simulation benchmarking, `B` bracketed hybrid feasibility studies, `E` synthetic fault injection.
- **Prohibited**: Real-machine controller claims, OEM fuel-burn claims, battery/storage sizing (`C`), hybrid EMS (`D`), FDD algorithm claims (`F`), real-time/HIL (`G`), manuscript submission (`H`).
