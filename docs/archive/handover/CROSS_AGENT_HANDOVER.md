# Cross-Agent Handover — Post-Round 6 Repository Preservation

Date: 18 December 2026 · For: Claude Code (Saturday, 19 Dec 2026), Codex, and Fresh Independent Reviewers

## 1. Where Everything Lives (GitHub + Local)
- **Frozen Round 6 baseline (`v0.6-rc1`)**: `origin/feat/round-06-controller-bench` (`421c90c`) — local worktree `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r6` (**DO NOT mutate; branch off it for any new work**).
- **Primary J1 branch**: `origin/codex/j1-corrections` (`92a2186`) — local `/home/ahmed/ahmed/dx300-sim` (intentionally dirty local checkout; preserve untouched).
- **Independent audits**: `origin/verify/round-03` (`88c6291`), `origin/verify/round-05` (`424d173`), `origin/evidence/audits-and-consolidation` (`325ea4e`).
- **Draft PRs (ALL draft — DO NOT merge without fresh zero-overlap reviewer + advisor approval)**:
  - PR #42: `codex/j1-corrections` → `master`
  - PR #43: `feat/round-06-controller-bench` → `codex/j1-corrections`
  - PR #44: `evidence/audits-and-consolidation` → `codex/j1-corrections`
- **Thesis Hub (Google Drive)**: `1lmubIzCuzmjBDH97V8BK3aF2onJnaNHT` (`00 — Project Management`: `1o661Ocw1CoveEDPgZC-nkO5nDxI1xmLj`).

## 2. Hard Guardrails
- **Do not** claim real-machine performance, OEM fuel burn, or publication readiness (`EXT-1..8` remain open).
- **Do not** start battery sizing, hybrid EMS, FDD algorithms, HIL, or full L27 training yet.
- **Do not** force-push, delete branches, modify frozen `rl/01–14`, or modify `verify/round-03`/`verify/round-05`.

## 3. Recommended Next Step (When Resuming)
1. **Fresh independent review of PR #43** (especially `974f99d` symmetric fallback and `CONTROLLER_BENCHMARK_RESULTS.csv`), including one final clean `pytest -q -ra` on `421c90c` (expected `304 passed`).
2. **Low-pass filtered noise mitigation experiment** (on a new branch off `421c90c`): resolve the `clay_noise_s42` strict-supply abort (`6.20–6.85 s`) across PD/PID/LQR/ADRC by adding a causal first-order/Butterworth velocity filter or torque rate limiter (reusing Lab 12's filtering design).
3. **Collect `EXT-1..EXT-8`** (physical machine metrology, `SP001752` MCV schematic, `DE08TIS` BSFC map, quarry telemetry, Simscape Fluids license, advisor `DEC-1..7`).
