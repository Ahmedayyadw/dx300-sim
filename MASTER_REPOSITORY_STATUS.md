# DX300 Digital Twin — Master Repository Status & Preservation Report

Date: 18 December 2026 · Remote: `https://github.com/Ahmedayyadw/dx300-sim.git`

> **Preservation Summary:** All completed engineering, independent verification, and scientific evidence work from Codex J1 through Round 6 has been safely preserved on **7 dedicated, traceable branches** pushed to GitHub (`origin`) with **zero force-pushes, zero branch deletions, zero merges into `master`, zero credentials/secrets, and zero large files (> 2 MB)**. The frozen Round 6 controller benchmark (`feat/round-06-controller-bench` @ `421c90c`) is untouched.

## 1. Active Remote Branches & Draft Pull Requests

| Branch | Category | Exact SHA | Remote (`origin`) | Draft PR |
|---|---|---|---|---|
| `master` | Main (protected/untouched) | `6b73e953691338d8b87e27ea0542dd0ba3052142` *(remote)* | Synced (`origin/master`) | — |
| `codex/j1-corrections` | Production implementation (J1–Takeover) | `92a2186cffed5dfdbc1d9f9f62d5234641f26db0` | **PUSHED** | [PR #42](https://github.com/Ahmedayyadw/dx300-sim/pull/42) (`→ master`) |
| `feat/round-04-closure` | Production implementation (Round 4 closure) | `72bae72e830e89335796907c1e094cb813ebe4e8` | **PUSHED** | *(included in PR #43)* |
| `feat/round-06-controller-bench` | **Frozen Round 6 benchmark (`v0.6-rc1`)** | `421c90c1a8de296ffb28d4409d7f935fff4917d8` | **PUSHED** | [PR #43](https://github.com/Ahmedayyadw/dx300-sim/pull/43) (`→ codex/j1-corrections`) |
| `verify/round-03` | Independent verification (Round 3) | `88c629170b80a8e6676e69a0665423933de5e1c5` | **PUSHED** | *(kept separate)* |
| `verify/round-05` | Independent verification (Round 5) | `424d17328a31ce6ec437472f366324247eef82b3` | **PUSHED** | *(kept separate)* |
| `evidence/audits-and-consolidation` | Scientific evidence (`audits/`, 43 files, 1.2 MB) | `325ea4edadc86bff5f83fa4d189d7269cff1f30b` | **PUSHED** | [PR #44](https://github.com/Ahmedayyadw/dx300-sim/pull/44) (`→ codex/j1-corrections`) |
| `chore/round-06-preservation` | Repository preservation deliverables | *(this commit — run `git rev-parse HEAD`)* | **PUSHED** | *(preservation branch)* |

Pre-existing open PRs left untouched: [PR #40](https://github.com/Ahmedayyadw/dx300-sim/pull/40) (`feat/flex8dof-official-params`), [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) (`feat/b1-lqr-adrc`).

## 2. Merge-Conflict Analysis (Strict Fast-Forward Verified)
All primary implementation and verification branches form a clean fast-forward chain with **zero merge conflicts**:
- `origin/master` → `codex/j1-corrections`: `+125` commits (**FF, 0 conflicts**)
- `origin/feat/b1-lqr-adrc` → `codex/j1-corrections`: `+28` commits (**FF, 0 conflicts**)
- `codex/j1-corrections` → `feat/round-04-closure`: `+8` commits (**FF, 0 conflicts**)
- `feat/round-04-closure` → `feat/round-06-controller-bench`: `+6` commits (**FF, 0 conflicts**)
- `codex/j1-corrections` → `verify/round-03`: `+1` commit (**FF, 0 conflicts**)
- `feat/round-04-closure` → `verify/round-05`: `+1` commit (**FF, 0 conflicts**)
- `verify/round-03`, `verify/round-05`, and `evidence/audits-and-consolidation` touch disjoint new paths from `feat/round-06-controller-bench` (**0 overlapping files**).

## 3. Local-Only Files Intentionally Excluded From Git Push
Inside `/home/ahmed/ahmed/dx300-sim` (`codex/j1-corrections`), the following local-only artifacts remain intact and unpushed:
- `runs/runs.csv` (3 appended local-only L15 PD rows from 16 Dec)
- `docs/research/MASTER_RESEARCH_MANIFEST.md` (Codex's unstaged R01–R22 summary table)
- `matlab/excavator3d/dx300_excavator/Models/Complete/Excavator_Motion.slx` (locally modified 17 Dec 22:50)
- `MASTER_CONTINUATION.md` (private master log)
- `runs/handover.BPTzLtpR/` (245 MB snapshot backup) & `runs/j1-retime-20261217/` / `runs/r4-closure/` / `runs/r5-verify/` (gitignored `.npz`/`.jsonl` archives)
- `.venv/`, `.venv-d3rlpy/`, `.agents/`, `.claude/`, `.codex/`, `.aws/`, `logs/`, `rl/models/`, `relief_cap.patch`, historical untracked `rl/` files.
