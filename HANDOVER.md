# Handover • 17 December 2026

22 Dec 2026 • J1 frozen at factor 1.12 (`config/j1_frozen_cycle.yaml`, still draft). Simscape replay with a filtered wrench: boom, arm and bucket torque NRMSE at most 10 % in every segment; bucket travel RMSE above 2 mm in `curl_exit` and `dump`; swing excluded. Figures rebuilt from frozen runs. PD, LQR and ADRC exceed the pooled flow and are not ranked (pending Dr. Gokce). See the [evidence ledger](docs/j1/evidence_ledger.md) and [limitations](docs/j1/limitations.md).

[17 December late shift — Claude Code handover](docs/archive/handover/CLAUDE_HANDOVER.md) · Completed W01-05 diagnosis, opt-in Cartesian tip force (`3ea5c54`), closed-loop trajectory retiming (`cdbb42c`, `dig_1.35` = `19.25 s` strictly pooled-feasible at `476.72 L/min`), and provisional surrogate diesel baseline (`3384457`). Full L27/L28 remain on hold pending `EXT-1..8`.

[17 December scientific corrections](docs/j1_corrections.md) · Resume from [the continuation summary](docs/archive/handover/CODEX_HANDOVER_SUMMARY.md). Preserve all pilot results. Earlier training recommendations remain superseded.

[17 December evidence review](docs/j1_evidence.md) · Resume at L23 and EXT-1. Hold full L27 pending the machine and attachment decision. The earlier training recommendation below is superseded.

[17 December recovery report](docs/j1_recovery.md) · Resume with researcher-run L27 training. The three pilot archives are complete. Do not repeat them. See the commands, validation matrix and raw-data locations.

[17 December morning report](docs/j1_morning.md) · Resume with the L27 protocol and the attachment identification check. Preserve the 54 residual cases, including nine unsettled outcomes. The fresh-output MATLAB commands are in the execution log.

[17 December follow-up](docs/j1_followup.md) • Weighted B1 stress checks and direct loaded lift ran. Weighted mass RMSE fell in 41 of 42 pairs but absolute work rose in 18. The rated-speed plant reached 288 kW. See the [repository audit](docs/j1_size.md).

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm NRMSE was 13.39% with weight only and 5.32% with a prescribed inertial wrench.

[Matched L26](rl/j1_l26.csv) covers three soils and three controllers with a shared digging loop. The [Fluids run](rl/j1_pump.pdf) exceeded the engine reference at 544 kW peak. Keep that plant out of DX300 energy comparisons.

[Matched sand replays](docs/j1_execution.md#3d-4--controlled-payload-decomposition) isolate translation as the largest correction. [B1 stress cases](rl/j1_b1_default.csv) reproduce the historical metrics, but the choice of torque signal changes the estimated payload substantially. Resolve that choice before ranking.

Use the [original J1 Labs Plan v3 audit](docs/j1_plan_v3_audit.md) and
[roadmap](ROADMAP.md). [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41)
must remain in draft. No merge without explicit approval.

## Original Linux checkout recovered

- Original feature HEAD `3a21eb8` fast-forwarded to `d7c34ed` before this work.
  Local `runs/recovery-20261216-0dcf223/original-local-work.tar.gz` SHA-256
  `d7f2cb6590b619635003c9ef5e813d237dab62af8d635d25b4f95f7ba0ee5020`
  matched all 143 additions and four modifications against the manifest and
  Git tree `0dcf223a579e4063fcb57aeec96e742105f3d477`. The directory is ignored.
  Keep the archive, `originals/`, `restored-paths.txt` and named safety stash
  `DX300 verified local edits before J1 sync 0dcf223`. Do not reapply the stash
  over reconciled files.
- Preserve the intentionally dirty checkout. Upstream AGENTS.md and
  requirements-math.txt are active. Local versions remain in the verified backup.
  Alternate writing plan, L25 summary and motion trace have names containing
  `local` and `3a21eb8`. The active run log is the exact union by ID of 99
  incoming and 100 original rows, 102 unique at recovery. Six new J1 runs
  bring the local total to 108 and the committed total to 105. The three local-only historical
  records and recovered files were kept out of research commits.
- Do not clean untracked files or regenerate historical results in place. Use
  a separate checkout for real runs. Activate `.venv` at the repo root. No
  training was launched and no frozen lab was edited in this review.

## Next work within J1

1. Read the [execution record](docs/j1_execution.md) for scripts, findings
   and limits. Preserve both sand runs. They depend on stored Python inputs.
2. Resolve B1 signal-path consistency before accepting L26. Keep common mass
   and motion definitions for L27 and L28. Do not launch long training here.
3. Obtain the CHK-1 primary texts and EXT-1 data. Confirm venue and paper cohort.
4. Match pump torque control and measured loads. Do not infer fuel savings
   or machine health from generated signals. Keep PR #41 in draft.
