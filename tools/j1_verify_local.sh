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
git diff HEAD -- dx300sim tools tests configs matlab/flex8dof > "$out/local.diff"
python -V
python -m pip freeze > "$out/packages"
sha256sum configs/{27_j1_cycle,27_j1_protocol,24_flex8dof_cycle_fast,j1_checks}.yaml \
    dx300sim/{flex8dof*,j1_*,bucket_soil,soil}.py tools/j1_*.py rl/{j1_inverse,j1_fit}.csv \
    > "$out/inputs.sha256"
python -m tools.j1_mounts "$out/mounts.csv"
python -m tools.j1_calibrate --from-saved "$out/pose"
if [[ -n "${J1_LOADER_MAT:-}" ]]; then
    python -m tools.j1_external "$J1_LOADER_MAT" | tee "$out/loader.json"
fi
case ${1:-full} in
    quick) python -m pytest -q tests/test_j1_{mechanics,mounts,supply,controls_v2,provenance,external}.py ;;
    full)
        python -m pytest -q -ra
        python -m tools.j1_screen
        python -m tools.j1_verify
        ;;
    *) echo "Usage: $0 [quick|full]" >&2; exit 2 ;;
esac
sha256sum --quiet -c "$out/inputs.sha256"
test "$(git rev-parse HEAD)" = "$(cat "$out/commit")"
echo "Verified $(cat "$out/commit")" | tee "$out/complete"
