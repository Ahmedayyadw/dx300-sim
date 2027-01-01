# AGENTS.md: instructions for any AI coding assistant

This repo is shared by Claude Code, Claude (chat/cloud), Codex, Gemini CLI and Cursor. Read this file, then
[CLAUDE.md](CLAUDE.md) (detailed lab rules), then [HANDOVER.md](HANDOVER.md) (where the last session stopped).

## What the project is

DX300 excavator digital twin for Ahmed Ayyad's M.Sc. thesis (Okan University, advisor Dr. Can Gökçe):
8-DOF flexible-joint model of the front attachment (swing, boom, arm, bucket + oil-spring hydraulics),
working cycles with soil, pin/cylinder forces, and controller benchmarks (PD, LQR, ADRC, SAC, BC).
Python package `dx300sim/`, numbered lab scripts in `rl/`, MATLAB/Simscape mirror in `matlab/`.

## Setup and checks

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt            # pinned; requirements-math.txt adds sympy/control/casadi/statsmodels
pytest -q                                  # full suite, about 1 min on CPU; must stay green
```

## Rules (summary; CLAUDE.md is authoritative)

1. Run scripts from the repo root. Never start long training or 100-move evaluations yourself: give the
   command to the user. Short report/figure scripts (seconds to ~1 min) are fine.
2. New labs: Hydra config in `configs/`, no hardcoded parameters, seed with `dx300sim.runlog.set_global_seed`,
   log with `runlog.start_run(...)` / `run.finish(...)`, commit `runs/runs.csv` with its results.
3. Labs `rl/01`–`rl/14` are frozen (published results). Do not refactor or reformat them.
4. Never change committed result files (CSV/PNG/NPZ) by hand; regenerate them with their script and say so.
5. Mark anything not from official DX300 data as ESTIMATED / [CHECK]. Never invent numbers; quote CSVs.
6. Tests first for new code (pytest in `tests/`); show the test output before saying something works.
7. Git: work on a feature branch, Conventional Commits (`feat(lab25): ...`, `fix(model): ...`), no force-push,
   never merge into `master` or tag a release without the user's approval.
8. Keep PROJECT_STATUS.md, ROADMAP.md, CHANGELOG.md and HANDOVER.md current at the end of each session.

## Style

- Python 3.12+, black/ruff line length 100 (only on files you touch; old labs are excluded by convention).
- Short plain-English comments and docstrings; units in names (`_kN`, `_bar`, `_deg`).
- `matlab/` and result files are excluded from pre-commit formatters.

## Closing a task
- Show the command and output that prove the result.
- Write four lines in HANDOVER.md: done, proof, next, open.
- Physics or model changes get a second review before merge.
