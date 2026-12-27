# Changelog

27 Dec 2026 • J1 uncertainty study added (`studies/j1_uncertainty`): 34 inputs, 128 input sets, two digging paths, plus 128 new sets as an extension. No statement passes the rule fixed before the study. The J1 path finished in 62 of 128 sets. The frozen cycle is unchanged.

22 Dec 2026 • J1 frozen at factor 1.12 (`config/j1_frozen_cycle.yaml`, still draft). Simscape replay with a filtered wrench: boom, arm and bucket torque NRMSE at most 10 % in every segment; bucket travel RMSE above 2 mm in `curl_exit` and `dump`; swing excluded. Figures rebuilt from frozen runs. PD, LQR and ADRC exceed the pooled flow and are not ranked (pending Dr. Gokce). See the [evidence ledger](docs/j1/evidence_ledger.md) and [limitations](docs/j1/limitations.md).

[17 December late shift](docs/archive/handover/CLAUDE_HANDOVER.md) · Added opt-in pose-updated `cartesian_tip_force` (`3ea5c54`), `pump_demand` dual-bank diagnostic and `tools/j1_retime.py` (`cdbb42c`, `02f8d81`, `cdb7253`), and `tools/j1_diesel_baseline.py` provisional surrogate coupler (`3384457`). Verified `dig_1.35` (`19.25 s`) passes strict pooled supply (`476.72 L/min`, `484.87` at 25 ms, exact BDF match) while fixed-path `1.21656` fails (`506.21 L/min`). Diagnosed `-22.369 J` residual as O(dt²) post-hoc quadrature error.

[17 December scientific corrections](docs/j1_corrections.md) · Reconciled 52 original defects and indexed 100 subsequent findings. Added validated software fixtures for gross power, pressure discharge, soil, dynamics, controls, diesel maps and diagnostics.

[17 December evidence review](docs/j1_evidence.md) · Added the source register, stroke and v3 geometry checks, shared pump sensitivity, loader sampling analysis and versioned workbook. Baselines unchanged.

[17 December recovery report](docs/j1_recovery.md) · Recovered all three L27 pilots, corrected secondary mount transforms, checked 12 nodes and isolated converter lag from interpolation in the original 3D-4 failures.

[17 December morning report](docs/j1_morning.md) · Added a weighted B1 observer experiment, R1 policy and mass stresses, CT-1, L27 smoke checks, a direct CAD lift, four hydraulic duty cases, range checks and synchronized clay playback.

[17 December follow-up](docs/j1_followup.md) • Weighted B1 stress checks and direct loaded lift ran. Weighted mass RMSE fell in 41 of 42 pairs but absolute work rose in 18. The rated-speed plant reached 288 kW. See the [repository audit](docs/j1_size.md).

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm NRMSE was 13.39% with weight only and 5.32% with a prescribed inertial wrench.

[Matched L26](rl/j1_l26.csv) covers three soils and three controllers with a shared digging loop. The [Fluids run](rl/j1_pump.pdf) exceeded the engine reference at 544 kW peak. Keep that plant out of DX300 energy comparisons.

[Matched sand replays](docs/j1_execution.md#3d-4--controlled-payload-decomposition) isolate translation as the largest correction. [B1 stress cases](rl/j1_b1_default.csv) reproduce the historical metrics, but the choice of torque signal changes the estimated payload substantially. Resolve that choice before ranking.

Newest first. Older history: `git log` and the lab tables in README.md.

## Unreleased (`feat/b1-lqr-adrc`)

### 16 Dec 2026 • Original J1 roadmap and unshifted motion

- Verified the recovery archive against 147 Git blobs and reconciled the
  original checkout without overwriting alternate inputs or the local run log.
- Audited all 39 entries of the 15 December J1 Labs Plan v3. Restored the
  original L27 and L28 definitions. Separated P1 cohorts and L21 versions.
- Added unshifted Simscape runs with a stationary hold, shorter input filters
  and solver step checks. Retained the failed baseline and reported the
  sampling sensitivity of force and the signed cylinder work.
- Python regressions reached 123 passes. Full loaded 3D-4, L25 energy closure
  and field validation remain open. PR #41 stays in draft.

### 16 Dec 2026 • Engineering review

- Converted existing PR #41 to draft. No merge. Updated README, review and handover.
- Corrected the Lab 22 actuator balance and regenerated its CSV and PNG. The prior
  126.5% clay arm estimate becomes 59.0%. Closed-loop soil dynamics are unchanged.
- Added signed-pressure, scenario, LQR and work checks. Python suite reached 117 passes.
- Added the Lab 28 paired-period sweep, refinement, two clean runlog records and
  vector/raster figures. The coarse-period force peaks are sensitive to sampling.
- Replayed 3D-4 locally, seeded the assembly and retained separate direct and
  offline preview results. Only the preview passes the provisional screen.

### 16 Dec 2026, Claude (handover session)
- Merged `master` into the branch (README full-arm rewrite, PR #39); no conflicts; 103 tests pass.
- `tools/b1_table.py --suffix _cap`: summary of the relief-cap run in `rl/b1_summary_cap.csv`
  (all controllers peak at 323.6 bar; LQR baseline 0.18 cm vs PD 0.47 cm). Default output unchanged (tested).
- Added `requirements-math.txt` (referenced by CLAUDE.md but missing).
- `docs/j1_model_and_limits_plan.md`: limit #5 (soil in pin loads) marked resolved (Lab 25b).
- Added AGENTS.md, PROJECT_STATUS.md, ROADMAP.md, CHANGELOG.md, HANDOVER.md.

### 15–16 Dec 2026, Claude Code
- B1: LQR and ADRC boom baselines with tuning sweep, final runs at 323.6 bar, opt-in relief cap.
- L22 bucket-soil force model (FEE, 5 components, 3 soils), official bucket width 1.334 m.
- L23 working range vs brochure; boom foot and joint limits from the literature.
- L24 18.0 s cycle with lift overlapped with swing.
- L25 soil in the closed-loop cycle, stiff digging mode; L25b soil in the pin loads.
- L26/L27 PD, LQR, ADRC (+ digging mode) on the soil cycle.
- J1 settings: arm 3.10 m, bucket radius 1.802 m identified from ISO digging forces; L21–L26 rerun.
- runlog: result files no longer mark a run `git_dirty`.
- 3D: DX300 Simscape excavator model, Python → Simscape bridge, 3D-4 statics confirmed, 2D animation.
- J1 honest-limits table and Model-section plan.

## v0.1.0 (`master`)
- P1 benchmark at 323.6 bar, Lab 21 cycle, force atlas, README full-arm rewrite (up to PR #39).
