# Project status • 17 December 2026

22 Dec 2026 • J1 frozen at factor 1.12 (`config/j1_frozen_cycle.yaml`, still draft). Simscape replay with a filtered wrench: boom, arm and bucket torque NRMSE at most 10 % in every segment; bucket travel RMSE above 2 mm in `curl_exit` and `dump`; swing excluded. Figures rebuilt from frozen runs. PD, LQR and ADRC exceed the pooled flow and are not ranked (pending Dr. Gokce). See the [evidence ledger](docs/j1/evidence_ledger.md) and [limitations](docs/j1/limitations.md).

[17 December conventional baseline](docs/archive/baseline/CONVENTIONAL_BASELINE_REPORT.md) · [Verification gates](docs/archive/baseline/SCIENTIFIC_VERIFICATION_GATE.md) · [Claude handover](docs/archive/handover/CLAUDE_HANDOVER.md) · 18 s clay control fails (`600.97 L/min`); dig-only retiming `f = 1.35` (`19.25 s`) passes strict pooled supply (`476.72 L/min`, `484.87` at 25 ms, exact BDF match). Provisional 2-bank `B2` still peaks at `336.35 L/min > 247` (`EXT-2`). Bracketed diesel fuel (`8.5–19.4 L/h`) is a synthetic surrogate only (`EXT-4`).

[17 December scientific corrections](docs/j1_corrections.md) · The strict clay run rejects at hold 17. Both solvers exceed 494 L/min at 0.900 s. No conventional baseline or validated savings.

[17 December evidence review](docs/j1_evidence.md) · The J1 surrogate uses mixed inputs. L23 fails reach and depth. L27 pilots are preserved and L28 remains blocked.

[17 December recovery report](docs/j1_recovery.md) · All three short pilots completed. Only seed 2 met the terminal check. L27 convergence and L28 remain open.

[17 December morning report](docs/j1_morning.md) · The B1 link measurement is resolved in the model. Absolute payload needs independent tare. Rated-speed pump demand exceeds the engine reference. Reducing displacement changes the task. No field validation.

[17 December follow-up](docs/j1_followup.md) • Weighted B1 stress checks and direct loaded lift ran. Weighted mass RMSE fell in 41 of 42 pairs but absolute work rose in 18. The rated-speed plant reached 288 kW. See the [repository audit](docs/j1_size.md).

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm NRMSE was 13.39% with weight only and 5.32% with a prescribed inertial wrench.

[Matched L26](rl/j1_l26.csv) covers three soils and three controllers with a shared digging loop. The [Fluids run](rl/j1_pump.pdf) exceeded the engine reference at 544 kW peak. Keep that plant out of DX300 energy comparisons.

[Matched sand replays](docs/j1_execution.md#3d-4--controlled-payload-decomposition) isolate translation as the largest correction. [B1 stress cases](rl/j1_b1_default.csv) reproduce the historical metrics, but the choice of torque signal changes the estimated payload substantially. Resolve that choice before ranking.

[PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) remains a draft
from `feat/b1-lqr-adrc` to `master`. Do not merge without explicit approval.
The [original J1 Plan v3 audit](docs/j1_plan_v3_audit.md) supersedes earlier
completion labels. See the [roadmap](ROADMAP.md) for dependencies.

| Area | Evidence | Open acceptance check |
|---|---|---|
| L15–20, RT-1 | Original and replacement SAC/BC cohorts, four retrains evaluated | Select cohort, verify paired pump accounting. Plain retrained seeds changed materially. |
| B1, R1 | [Signed pressure audit](docs/engineering_review.md) and four payload cases | Uncapped excursions, capped values enforced by construction. Common robustness protocol missing. |
| L21, DC-1, L22–24 | Phase CSVs, atlas, corrected soil torque sign, six dimensions and 18.02 s cycle | Confirm the actual swing valve specification, CHK-1 sources, L23 remaining dimensions, TIP-1 and dealer inputs. |
| L25–26 | Soil, pins and cycle comparisons available | L25 mechanical residual below 1%. L26 provisional. CT-1 optional. |
| L27–28 | No verified cycle SAC or common benchmark | Require L25, three converged seeds and matched controllers. Repository 27 and 28 have different meanings. |
| 3D-1–5 | [MATLAB timing comparison](docs/moving_arm.md) and loaded sand replay | Lift executed. Verify applied wrench and dynamic pin loads. Complete plant and imposed motion have different inputs. |
| Writing | Limits and [model plan](docs/j1_model_and_limits_plan.md) available | DEC-1 unresolved. No evidence of full manuscript approval or submission. |

## Verification boundary

Python 3.12.3 reported 117 passed after repository recovery and 137 passed
through B1 stress replay, with four existing Gymnasium warnings. MATLAB R2026b
Update 3 executed the moving-arm cases locally. The [soil sweep](docs/soil_sensitivity.md)
remains a sensitivity study. No field validation of loads, energy or pressures.
Labs 01–14 are frozen. Some later scripts still lack Hydra configurations.
