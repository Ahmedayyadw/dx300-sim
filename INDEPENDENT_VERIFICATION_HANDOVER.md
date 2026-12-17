# Independent Verification Handover — Round 4 Closure

Date: 17 December 2026 · Engineering branch: `feat/round-04-closure` · Worktree: `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4`

## 1. Branch & Worktree Isolation
- **Round 4 engineering branch**: `feat/round-04-closure` (`/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4`) — 100% clean working tree, branched from `92a2186`.
- **Previous engineering checkout**: `codex/j1-corrections` (`/home/ahmed/ahmed/dx300-sim`) — **UNTOUCHED** at `92a2186`.
- **Round 3 audit checkout**: `verify/round-03` (`/home/ahmed/.gemini/antigravity/scratch/dx300-sim-verify-r3`) — **UNTOUCHED** at `88c6291`.
- **Do not merge into `codex/j1-corrections` or `master` until a fresh independent reviewer completes re-verification.**

## 2. Commits to Review (`92a2186..HEAD`)
- `a70e179` — `fix(hydraulics): add strict=False trial-state handling and integrate_chamber (WP02)`
- `522e6a2` — `fix(mechanics): recompute swing stiffness in kvec and add Vh_swing/Vh_boom (WP03, WP06)`
- `538412f` — `fix(energy): stop diesel shaft integration cleanly at speed-map boundary (WP04)`
- `d0b320f` — `fix(soil): check adhesion-inclusive admissibility and add mouth_sweep fill mode (WP05)`
- `6aab233` — `feat(hydraulics): add swing-priority routing and exact sign-crossing quadrature (WP01, WP07)`
- `7283d4e` — `docs(provenance): remove unrelated BibTeX entries, Zotero paths and broken URLs (WP09)`
- `d1a8b22` — `test(closure): add Round 4 engineering closure regression suite`
- *(plus final docs commit — run `git rev-parse HEAD`)*

## 3. Exact Re-Verification Commands (Run from `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4`)

```bash
cd /home/ahmed/.gemini/antigravity/scratch/dx300-sim-r4
git rev-parse HEAD
git status --short --branch
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 MPLCONFIGDIR=/tmp/mpl
PYTHONPATH=. /home/ahmed/ahmed/dx300-sim/.venv/bin/python -m pytest -ra tests/test_round04_closure.py tests/test_j1_relief.py tests/test_j1_diesel_baseline.py tests/test_j1_retime.py
# Run Round 3 adversarial suite (copied to /tmp so pytest rootdir stays in Round 4):
cp /home/ahmed/.gemini/antigravity/scratch/dx300-sim-verify-r3/tests/test_verify_round03.py /tmp/test_r3_check.py
PYTHONPATH=. /home/ahmed/ahmed/dx300-sim/.venv/bin/python -m pytest -ra --rootdir=. --override-ini="pythonpath=." -k "not test_d10" --runxfail /tmp/test_r3_check.py
# Full test suite (~3.5 min):
PYTHONPATH=. /home/ahmed/ahmed/dx300-sim/.venv/bin/python -m pytest -q -ra
# Baseline 18 s parity check:
PYTHONPATH=. /home/ahmed/ahmed/dx300-sim/.venv/bin/python -m tools.j1_verify
```

## 4. Specific Items for the Independent Reviewer to Challenge
1. **`D1` design decision**: Confirm `chamber(..., strict=True)` default (preserving `test_j1_relief.py:38`) paired with `integrate_chamber()` / `strict=False` is acceptable, or decide whether `test_j1_relief.py:38` should be updated to pass `strict=True` explicitly.
2. **`D3` `mouth_sweep` vs `vertical_gate` vs `projected`**: Inspect the `239.09` vs `659.48` vs `1418.53 kg` spread in `SOIL_MODEL_VALIDATION_REPORT.md` and confirm keeping `vertical_gate` as default pending `EXT-1`/`EXT-6`.
3. **`D7` `f_dig = 1.50` across all 3 soils**: Independently verify `clay` and `sand` at `f_dig = 1.50` (and `12.5 ms` contact refinement on `gravel`) and inspect `SWING_PRIORITY_ROUTING` partial boom confluence (`boom ≈ [0.35, 0.65]`) during `lift_swing`.
4. **`D9` boundary stop**: Verify `simulate_shaft()` energy balance when stopping at both `w_min_map` (`850 rpm`) and `w_max_map` (`2050 rpm`).
5. **External blockers (`EXT-1..EXT-8`)**: Confirm no claim of physical machine validation is made anywhere in the deliverables.
