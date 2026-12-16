# Handover • 16 December 2026

[Execution log](docs/j1_execution.md) • FIX-2 paired simulations complete. High-speed swing exceeds both settings. CHK-1 equilibrium checked, original sources pending. L25 mechanical balance passed. Lift ran. Sand arm force failed at 13.39%.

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
  incoming and 100 original rows, 102 unique. The three local-only historical
  records and recovered files were kept out of research commits.
- Do not clean untracked files or regenerate historical results in place. Use
  a separate checkout for real runs. Activate `.venv` at the repo root. No
  training was launched and no frozen lab was edited in this review.

## Next work within J1

1. Run FIX-2, the paired swing settings on L21 and DC4. Resolve CHK-1 against
   the primary sources. DEC-1 and the RT-1 cohort choice require author input.
2. Demonstrate the L25 energy balance with the pickup and dump terms before
   accepting L26 or starting J1 L27. Preserve original and replacement P1 tables.
3. Follow the [3D-4 runbook](docs/moving_arm.md). Retain all failed cases.
   The historical `motion_review.py` exits 1 for the seeded case by design.
   Use `motion_timing.py` for separate unshifted comparisons.
4. Complete the original Lift, hydraulic relief and soil wrench checks before
   claiming full L25 parity. No solver result substitutes for field evidence.
