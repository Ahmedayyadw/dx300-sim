#!/usr/bin/env bash
# CPU verification only. No training, sweep, mutable result paths or run-log writes.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
source .venv/bin/activate
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 DX300_WANDB=0
out=$(mktemp -d runs/j1-verify.XXXXXXXX)
echo "Output directory $out"
export MPLCONFIGDIR="$PWD/$out/mpl"
exec > >(tee "$out/session.log") 2>&1
git rev-parse HEAD > "$out/commit"
git status --porcelain -uall > "$out/status"
git diff HEAD -- dx300sim tools tests configs matlab ml rl/*.py > "$out/local.diff"
python -V
python -m pip freeze > "$out/packages"
sha256sum configs/{27_j1_cycle,27_j1_protocol,27_j1_pilot_archive,24_flex8dof_cycle_fast,j1_checks}.yaml \
    dx300sim/{flex8dof*,j1_*,bucket_soil,soil}.py tools/j1_*.py tools/j1_verify_local.sh tests/test_j1*.py ml/*.py rl/{j1_inverse,j1_fit}.csv \
    > "$out/inputs.sha256"
python -m tools.j1_mounts "$out/mounts.csv"
python -m tools.j1_calibrate --from-saved "$out/pose"
if [[ -n "${J1_LOADER_MAT:-}" ]]; then
    python -m tools.j1_external "$J1_LOADER_MAT" | tee "$out/loader.json"
fi
case ${1:-full} in
    quick) python -m pytest -q tests/test_j1_{mechanics,moments,mounts,supply,screen,controls_v2,provenance,external,leak,engine,relief,replay_guards}.py ;;
    full)
        python -m pytest -q -ra
        python -m tools.j1_screen
        python -m tools.j1_verify
        python ml/01_fault_iforest.py
        ;;
    bdf)
        # Same held inputs, state and measurement grid. Change only the integrator.
        python -u - <<'PYCODE'
from unittest.mock import patch
from scipy.integrate import solve_ivp
from tools.j1_screen import screen


def bdf(*args, **kwargs):
    kwargs["method"] = "BDF"
    return solve_ivp(*args, **kwargs)


with patch("dx300sim.j1_cycle_env.solve_ivp", bdf):
    a, b = screen(1), screen(2)
    print("BDF max_end_angle_delta_rad", max(abs(a[:4]-b[:4])))
PYCODE
        ;;
    *) echo "Usage: $0 [quick|full|bdf]" >&2; exit 2 ;;
esac
sha256sum --quiet -c "$out/inputs.sha256"
test "$(git rev-parse HEAD)" = "$(cat "$out/commit")"
echo "Completed ${1:-full} checks for $(cat "$out/commit")" | tee "$out/complete"
