#!/bin/bash
# J1 primary set: 3 soils x (baseline, PD, LQR, ADRC) = 12 runs, at most 6 in parallel.
# From the repo root:  mkdir -p runs; nohup bash tools/j1_ctrl_primary.sh > runs/j1_ctrl_primary.log 2>&1 &
# Optional: CYCLE=configs/<frozen>.yaml OUT=runs/<dir> nohup bash tools/j1_ctrl_primary.sh ...
cd "$(dirname "$0")/.." || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
PY=.venv/bin/python
[ -x "$PY" ] || PY=/home/ahmed/ahmed/dx300-sim/.venv/bin/python
export PY CYCLE="${CYCLE:-configs/j1_ctrl_cycle.yaml}" OUT="${OUT:-runs/j1-ctrl-primary}"
[ -e "$OUT" ] && { echo "refusing to overwrite existing $OUT"; exit 1; }
mkdir -p "$OUT"
for soil in clay sand gravel; do
  for ctrl in baseline pd lqr adrc; do
    echo "$soil $ctrl"
  done
done | xargs -P 6 -n 2 bash -c \
  '"$PY" -m tools.j1_ctrl_run --soil "$0" --controller "$1" --cycle "$CYCLE" --out "$OUT/$0_$1.json" > "$OUT/$0_$1.log" 2>&1'
status=$?
echo "done, exit $status, $(ls "$OUT"/*.json 2>/dev/null | wc -l)/12 results in $OUT"
exit $status
