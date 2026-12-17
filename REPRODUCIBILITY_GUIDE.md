# Reproducibility Guide — Round 6

```bash
# 1. Enter isolated Round 6 worktree
cd /home/ahmed/.gemini/antigravity/scratch/dx300-sim-r6
git rev-parse HEAD
git status --short --branch

# 2. Deterministic single-thread math libraries
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 MPLCONFIGDIR=/tmp/mpl
export PYTHONPATH=.

# 3. Full standard regression suite (~3.5 min)
/home/ahmed/ahmed/dx300-sim/.venv/bin/python -m pytest -q -ra

# 4. Round 5 adversarial suite (from /tmp so pytest rootdir stays in Round 6)
cp /home/ahmed/.gemini/antigravity/scratch/dx300-sim-verify-r5/tests/test_verify_round05.py /tmp/test_r5_check.py
/home/ahmed/ahmed/dx300-sim/.venv/bin/python -m pytest -ra --rootdir=. --override-ini="pythonpath=." --runxfail /tmp/test_r5_check.py

# 5. Re-run the full 40-case controller benchmark (~5-6 min on 6 workers)
/home/ahmed/ahmed/dx300-sim/.venv/bin/python -u -m tools.j1_ctrl_bench --workers 6 --out-csv CONTROLLER_BENCHMARK_RESULTS.csv

# 6. Regenerate comparison plots
/home/ahmed/ahmed/dx300-sim/.venv/bin/python -m tools.j1_ctrl_plots CONTROLLER_BENCHMARK_RESULTS.csv plots/
```
