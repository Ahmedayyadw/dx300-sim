# J1 Labs Plan v3 • 15 December 2026

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm force failed at 13.39%.

The original workbook controls scope, dependencies and acceptance checks.
The [audit of all 39 entries](docs/j1_plan_v3_audit.md) records the implementation,
results, evidence gaps and publication readiness as of 16 December. Dates below
are the workbook targets. A date alone never establishes completion.

## Current position

- **Next lab — FIX-2.** Recheck L21 and DC4 with 275 bar and 269.7 bar
  swing relief. CHK-1 is also due on 16 December. Verify the soil coefficients
  and failure-angle search against the original equations.
- **Main cycle — L25.** L24 meets its simulated timing screen. L25 still needs
  an independent energy balance within 1%. Existing L26 work is provisional.
- **Simscape — 3D-4 investigation.** The [unloaded replay](docs/moving_arm.md)
  isolates timing. Retain the 3D-1 to 3D-3 commissioning requirements and
  compare loaded cylinder forces and energy on the same L25 cycle.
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
