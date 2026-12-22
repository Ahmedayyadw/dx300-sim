# J1 Labs Plan v3 • 15 December 2026

[17 December late shift](docs/archive/handover/CLAUDE_HANDOVER.md) · Opt-in Cartesian tip force (`3ea5c54`), closed-loop retiming (`dig_1.35` = `19.25 s`, `476.72 L/min` pooled-feasible), and provisional surrogate diesel baseline (`3384457`) complete. Next: `dig_1.35` across `sand`/`gravel`, 12.5 ms contact, and dynamic 2-pump confluence; keep full L27/L28 on hold pending `EXT-1..8`.

[17 December scientific corrections](docs/j1_corrections.md) · Resolve held soil wrench consistency and supply routing before refitting L23 or rerunning controller comparisons. Full L27 remains on hold.

[17 December evidence review](docs/j1_evidence.md) · Resolve L23 and EXT-1 first. Confirm the serial, linkage and hydraulic settings before freezing L27. Preserve the three pilot seeds.

[17 December recovery report](docs/j1_recovery.md) · L27 protocol frozen and pilots finished. The dense fixed-mass replay meets lift and dump screens. Physical load transfer remains open.

[17 December morning report](docs/j1_morning.md) · L27 zero-residual parity passed on three soils. Three converged policy seeds remain open. The [four-controller mechanical subset](rl/j1_common.csv) supports L28 preparation only. L23 fails for the 1.802 m geometry. 3D-4 has a direct fixed-mass lift check.

[17 December follow-up](docs/j1_followup.md) • Weighted B1 stress checks and direct loaded lift ran. Weighted mass RMSE fell in 41 of 42 pairs but absolute work rose in 18. The rated-speed plant reached 288 kW. See the [repository audit](docs/j1_size.md).

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm NRMSE was 13.39% with weight only and 5.32% with a prescribed inertial wrench.

[Matched L26](rl/j1_l26.csv) covers three soils and three controllers with a shared digging loop. The [Fluids run](rl/j1_pump.pdf) exceeded the engine reference at 544 kW peak. Keep that plant out of DX300 energy comparisons.

[Matched sand replays](docs/j1_execution.md#3d-4--controlled-payload-decomposition) isolate translation as the largest correction. [B1 stress cases](rl/j1_b1_default.csv) reproduce the historical metrics, but the choice of torque signal changes the estimated payload substantially. Resolve that choice before ranking.

The original workbook controls scope, dependencies and acceptance checks.
The [audit of all 39 entries](docs/j1_plan_v3_audit.md) records the implementation,
results, evidence gaps and publication readiness as of 16 December. Dates below
are the workbook targets. A date alone never establishes completion.

## Current position

- **Next lab is L27.** The controller protocol and three short pilots
  are recorded. The researcher launches long training. Require convergence
  for all three seeds. Preserve the L26 mechanical subset and complete
  common pump, feedback and relief checks before L28.
- **Parallel evidence gaps.** FIX-2 retained both settings. CHK-1 still needs
  the original numbered primary equations. Complete L23 and TIP-1 only with
  a matched configuration and verified masses.
- **Simscape.** Lift ran. The sand force replay passed only with a prescribed
  inertial wrench. Verify the applied wrench, actual pin reactions, swing inertia
  and coupled energy before a stronger 3D-4 claim.
- **Decisions.** DEC-1 remains open. Confirm the venue with Dr. Can.
  EXT-1 awaits verified dealer data. Retain both original and replacement
  RT-1 results until the paper cohort is decided.

## Original sequence

| Track | Workbook items and dependencies |
|---|---|
| Single moves | L15 → L16, L17 → L17b, L18. L19 → L20, with FIX-1 and RT-1 provenance checks. B1 depends on L15. R1 follows L20, B1 and RT-1 (17 Dec). |
| Cycle and design | L21 → DC-1 and FIX-2. L23 uses L21 and DC-1, then TIP-1 (18 Dec). L22 → CHK-1. L24 (17 Dec) and L22 feed L25 (18 Dec). |
| Controller comparison | L25 + B1 → L26 (19 Dec), with optional CT-1. L25 → L27 full-cycle SAC (20 Dec, ≥3 converged seeds). L26 + L27 → L28 common benchmark (21 Dec). |
| Simscape | 3D-1 Lift (17 Dec) → 3D-2 hydraulics (18 Dec) → 3D-3 with L22 soil (19 Dec) → 3D-4 with L25 (21 Dec) → 3D-5 final figures and animation (22 Dec). |
| Repository and writing | GIT-1, DOC-1, DOC-2. W-0 limits (26 Dec), W-1 author sections (19–27 Dec), W-2 review (28 Dec conditional on DEC-1), SUB after advisor approval. OLD remains thesis-only. |

Repository labels “Lab 27” and “Lab 28” refer to the L26 digging-mode
extension and supporting soil sweep respectively. Preserve filenames and
historical results. Keep [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41)
in draft. Merging requires explicit approval.
