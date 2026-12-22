# DX300 continuation • 17 December 2026

**Hold full L27 and downstream comparisons.** Read [scientific record](../../j1_corrections.md), [original defects](../../j1_resolution.md), [new audit findings](../../verification/AUDIT_CROSSWALK.csv) and [external dependencies](../../parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv). The machine and front remain provisional.

## Resume

Local branch `codex/j1-corrections` began at `199421d430aba328e98763d4db655ca155a3c6a2` with four inherited engineering edits checkpointed separately. No merge or push. [PR 41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) was open draft into master at `d5dc8ff8840764df7450acdae95a105e128a3f41`, no checks listed. Three independent audit checkouts remain at the original base. Preserve the local modified runs/runs.csv, untracked research, audits, MATLAB, labs, helper files and private MASTER_CONTINUATION.md. Never stage the whole tree.

```bash
git status --short --branch
git worktree list
git log -3 --format='%H %s'
source .venv/bin/activate
python -m pytest -qs tests/test_j1_moments.py tests/test_l25_pins_soil.py
tools/j1_verify_local.sh full
tools/j1_verify_local.sh bdf
```

The highest-priority next experiment is the paired tip-wrench refinement described in the [correction record](../../j1_corrections.md). Keep the 18 s trajectory as the failing control. Test a separate retimed dig, initially using 1.21656 as the kinematic time factor, then recompute dynamics and supply. Do not use the soft allocation as a solved trajectory. Full pressure and efficiency data are missing. Independent reviewers should use the [Antigravity package](../../verification/ANTIGRAVITY_VERIFICATION_PACKAGE.md), verify the force and energy derivations separately and retain mismatches.

## Verification history

**Final full suite** — 278 passed in 208.44 s, no warnings, skips or failures reported. The release, matched replay, quick and BDF logs remain local. The passing tests include characterization of known physical failures.

The 70163d6 checkout passed 224 tests with four infinite observation-space warnings. Initial P0 probes failed five of six cases. Three additional negative replay checks failed on the missing frame annotation import, off-grid payload and conditional pressure metric. First integrated rerun had two failures and 263 passes from mixing spline and linear conventions and using a current protocol with historical pilot rows. Next had 268 passes and one stale pilot configuration failure in a process started before the archive split. The isolated archive comparison and new guards passed together. An intermediate full rerun passed 275 tests. The final two-pose moment checks passed and the excess-volume test includes command jumps. Current isolated release cases passed four tests including the symbolic derivative. The extended verification script passed 70 quick checks and both BDF grids. The 18 s matched replay passed after the protocol update. No field validation or policy training took place.

## Local engineering revisions

This table ends at the verified implementation. Use `git rev-parse HEAD` for the containing documentation revision and `git show --stat SHA` for its files.

- `38d73734fc8c79e72496b60291826434245ebbb0` chore(j1): preserve inherited opt-in balance and supply prototype
- `e38c396342ce9c5d7fd0e756e7dbb8bd54ca98f3` fix(j1): verify conservative releases and separate gross work, losses and supply limits
- `374c7031dfadaca45d52b7d909d455d70a53b405` fix(model): align linkage loads and viewers, guard soil contact and mirror MATLAB gradient
- `b4a96d54c4c4dbf1f3028f18156996ce980d0a68` fix(control): enforce causal holds and verify matched L27 smoke protocol and CPU resume
- `3f7b687765446a6ba415fdf68a84be6d301a91e6` fix(audit): pin evaluation inputs, guard replay and check external hydraulic signals
- `59eb13370223fedc5c0137771b53f0c29cecb7c7` fix(j1): verify reference mounts and account for auxiliary shaft demand and short phases
- `70163d6b0795e60c3447e6c9f85862e2fd86018e` test(j1): reproduce dig flow shortfall on accepted samples and package local verification
- `4621642ecbc9663a77b3ad7a3a4c671ab3f32a71` feat(model): bound mapped diesel shaft response and isolate boom leakage physics
- `d70c5a096c72bb6984c7accf27c49c3232737549` fix(ml): split synthetic healthy calibration from held-out variation and fault replay
- `209976ebb579f5351856fff71a0a01ac6d9e936b` docs(j1): trace research, parameter conflicts, lab impact and independent checks
- `1e5bbafc35fe9e98606cafb45081189c97b32e61` fix(hydraulics): replay plant power, remove reversal jump and verify isolated relief heat
- `17bdd874f9b23fe5480981829550ac8cf63e5547` fix(model): restore face adhesion, reject exit fill and enforce consistent stroke derivatives
- `bbf780221b8aedcbd5abf9741f76046b5a534178` fix(energy): label uncaptured negative work explicitly in new cycle outputs
- `8ae1e87f59352033272eb94c1f9ab1ee7e46ae12` fix(protocol): isolate pilots, verify matched dig mass and pin provisional PD normalization
- `58f64d0411b2edd5dae4e89a75938d5e5f8a790e` fix(mechanics): distinguish elastic couples from held load error in link moment checks
- `b28e50ef6229e1143811a0027d72f846d3f461db` test(hydraulics): integrate excess inlet volume and bound fixed-path retiming
- `414306ae1b8bad5eb7bb33ab13d68ac741895d35` chore(verification): capture additional inputs and package independent BDF replay
- `b97b62a72fe7a129516c1f910547f37d881a5d5b` docs(j1): record verified flow failure, numerical evidence and gate handover
- `f3bed79a421dfeb26de94fd2fe1cc34737a42bab` docs(handover): preserve local state and establish independent DX300 restart instructions
- `f5ab387770431b216151ab96415461b61cb2646f` test(mechanics): compare held tip force and joint torque on refined dig grids
- `52872eacb5a62e1a4ee83cc703e3b5c70d4ea815` fix(verification): preserve the control phase boundary during contact refinement
- `3ea5c54b9b365be4743ff04125c41d98354c5388` feat(model): add opt-in pose-updated Cartesian tip force for W01-05
- `cdbb42c` feat(hydraulics): add dual-bank pump demand diagnostic and trajectory retiming tool
- `3384457` feat(energy): add provisional bracketed diesel-shaft baseline coupler
- `02f8d81576af57e1f557b20d055042f1373aca76` fix(hydraulics): eliminate sub-ULP timestamp drift across hold boundaries in j1_retime
- `cdb7253478f3fcf99a341ee7909eed2aaaff4f70` fix(hydraulics): report strict_feasible as None when supply constraint is disabled
- `92a2186cffed5dfdbc1d9f9f62d5234641f26db0` docs(handover): record retiming, provisional diesel baseline, gates and Claude handover
- *(Branch `feat/round-04-closure` in `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4`)*: `a70e179` (WP02), `522e6a2` (WP03/WP06), `538412f` (WP04), `d0b320f` (WP05), `6aab233` (WP01/WP07), `7283d4e` (WP09), `d1a8b22` (Round 4 tests), `72bae72` (Round 4 docs).
- *(Branch `feat/round-06-controller-bench` in `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r6`)*: `7e29ac5` (R5-NEW-01 fix), `4f02c1f` (`PARTIAL_CONFLUENCE_ROUTING`), `6447c4d` (`CyclePID`), `d1636d6` (`tools/j1_ctrl_bench.py` + Round 6 tests), `974f99d` (symmetric `integrate_chamber` fallback), `421c90c` (Round 6 reports/plots — **FROZEN**).
- *(Branch `evidence/audits-and-consolidation`)*: `325ea4e` (43 files, `1.2 MB` under `audits/`).
- *(Branch `chore/round-06-preservation`)*: `MASTER_REPOSITORY_STATUS.md`, `BRANCH_AND_WORKTREE_INVENTORY.csv`, `RESEARCH_DELIVERABLE_INDEX.csv`, `BASELINE_VERSION_HISTORY.md`, `CROSS_AGENT_HANDOVER.md`. All 7 dedicated branches pushed to `origin`; Draft PRs #42, #43, #44 created.

See [CLAUDE_HANDOVER.md](CLAUDE_HANDOVER.md) and [INDEPENDENT_VERIFICATION_HANDOVER.md](INDEPENDENT_VERIFICATION_HANDOVER.md) for subsequent handovers.
