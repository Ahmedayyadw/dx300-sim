# DX300 engineering transfer · 17 December 2026

Antigravity takes the next implementation shift. Claude Code follows on Saturday. Use one writer per checkout. Read AGENTS.md, CLAUDE.md and HANDOVER.md first. This is the shared checkout at `/home/ahmed/ahmed/dx300-sim` on `codex/j1-corrections`. Start from the latest local commit. The checked incoming revision was `b97b62a72fe7a129516c1f910547f37d881a5d5b`. Use `git rev-parse HEAD` for the commit containing these instructions. The local MASTER_CONTINUATION.md records the final documentation SHA.

**Full L27 and L28 remain on hold.** No merge, push, publication, training, 100-move evaluation, hardware intervention or replacement of old results. PR 41 was an open draft against master at d5dc8ff. Its branch lacks this work. The three independent audit checkouts at 199421d are historical. Leave them intact. Do not reset, clean, bulk-stage or switch this checkout.

## Safe start

~~~bash
cd /home/ahmed/ahmed/dx300-sim
git status --short --branch
git rev-parse HEAD
git worktree list
source .venv/bin/activate
python -m pytest -qs tests/test_j1_moments.py tests/test_l25_pins_soil.py
~~~

Check for another writer and active solver jobs before launching work. Use the existing Python 3.12 environment. Append your revision, changes, commands, failures, result locations and next experiment here and in the local master before handing off. If a new checkout lacks private inputs use the original checkout for read-only evidence. Never commit private archives.

## Local state outside Git

The local snapshot `runs/handover.BPTzLtpR/` contains status.before (all paths), untracked.nul, dirty.patch, base and local.tar. Archive contents were compared to disk. Verify with `sha256sum -c runs/handover.BPTzLtpR/archive.sha256`. Inspect only. It predates subsequent handover updates. Ignored runs, checkpoints and environments remain in place outside the snapshot.

The only inherited tracked edit is three appended L15 PD rows from 16 December at 09:07:53, 09:39:43 and 10:07:38 in runs/runs.csv, SHA-256 84b9e55d031178abf946ca0c43451a5dab95db0f45939bc0ae367aea76677ea8. The 179 incoming untracked paths include 38 .agents and 38 .claude files, 17 audit files, 19 logs, 6 MATLAB files, 54 historical rl files, the private master, one local documentation copy, a patch, three skill lock files and one tool. None were staged. Preserve the unfinished patch and model variants without applying them.

## Engineering decisions and evidence

The [verification report](../../j1_corrections.md) gives model equations, limits and run commands. [Commit history](CODEX_HANDOVER_SUMMARY.md), [52 original defects](../../j1_resolution.md), [100 overlapping findings](../../verification/AUDIT_CROSSWALK.csv), [39 lab decisions](../../verification/LABORATORY_VALIDITY_MATRIX.csv) and [independent checks](../../verification/ANTIGRAVITY_VERIFICATION_PACKAGE.md) are the working records. Keep original audit artifacts immutable. Software tests characterize some known failures.

* The existing 18 s clay case fails strict pooled flow. Radau and BDF first exceeded 494 L/min at 0.900 s, with a peak near 600.981 L/min. A 1.21656 uniform time factor is a fixed-path estimate only. No supply bypass. PD and zero-action mechanical diagnostics agreed at 432.655340 kJ and 629.469 kg. Earlier payloads and policies are incomparable.
* Full baseline tests passed 278 in 208.44 s. Logs in runs/queue-start.UTi8FI include full7.log, releases-final.log, parity6.log, screen6.log, diagnostic.log, loader-check.json, quick-final.log and bdf-final.log. Keep the intermediate red logs. The 70-check quick and BDF manifests are in runs/j1-verify.eQ9hXiTk and runs/j1-verify.GVWsnvIy. Use `tools/j1_verify_local.sh full` and `tools/j1_verify_local.sh bdf` only when results need refreshing.
* See [external blockers](../../parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv). MATLAB R2026b was available, Fluids license probe failed. No coupled SLX replay. Missing attachment survey, mass properties, bank routing, regulator and valve measurements, fuel maps, field soil and sensor labels prevent machine validation. Diesel, relief and leak modules are isolated. The loader dataset checks signal arithmetic only.
* Next engineering work is W01-05. Compare frozen torque with a constant Cartesian tip force mapped through the current Jacobian. Preserve the 50 ms control reference. Refine only contact and payload updates to 25 and 12.5 ms. Check work, closure, pressure, flow and payload before proposing a default change. Retiming follows contact convergence. Independent review and approved scope must precede controller comparisons.

## Antigravity shift update · 17 December 2026 (code through `cdb7253`)

See [CLAUDE_HANDOVER.md](CLAUDE_HANDOVER.md) for full Saturday takeover instructions, [CONVENTIONAL_BASELINE_REPORT.md](../baseline/CONVENTIONAL_BASELINE_REPORT.md) for tables/numbers, and [SCIENTIFIC_VERIFICATION_GATE.md](../baseline/SCIENTIFIC_VERIFICATION_GATE.md) for gate status.

* Recovered `52872ea` (3 commits ahead of `b97b62a`). Added commits `3ea5c54` (opt-in `cartesian_tip_force` in `flex8dof`/`flex8dof_pins`/`j1_cycle_env`), `cdbb42c` (`pump_demand` + `tools/j1_retime.py`), `3384457` (`tools/j1_diesel_baseline.py` provisional surrogate coupler), `02f8d81` (hold-boundary timestamp monotonicity fix), and `cdb7253` (`strict_feasible=None` when `supply=None`).
* W01-05: Explained the `0.900 s → ~1.26 s` first-crossing shift as a grazing effect (`497.00 L/min` at 50 ms vs `491.56` at 25 ms in `[0.8, 1.0] s`). Diagnosed `-22.369 J` full-cycle residual as pure O(dt²) post-hoc trapezoidal quadrature error on ZOH boom steps (`k=76`: `16.61 → 0.19 J` from `2.5` to `0.25 ms`, independent of `rtol`).
* Retiming (`runs/j1-retime-20261217/sweep.jsonl`): Fixed-path `1.21656` fails closed-loop recomputation (`506.21 L/min > 494`). Dig-only `f = 1.35` (`19.25 s`) passes strict pooled supply (`476.72 L/min` at `eta=0.85, aux=10 kW`; `484.87` at 25 ms; exact BDF match). Provisional 2-bank `B2` still peaks at `336.35 L/min > 247` (`EXT-2` blocker).
* Next experiment: Test `dig_1.35` across `sand` and `gravel` and 12.5 ms contact (`parts=4`), plus dynamic 2-pump bucket confluence.
