#!/usr/bin/env bash
# flow_prop feasibility and timing (energy not valid: throttle loss is non-physical): 3 soils x factors 1.0 / 1.12 / 1.35, one process per case, 9 in parallel.
# Same cases and flags as freeze2 except --supply-mode flow_prop and no trace. Start:  bash runs/j1-flowprop-20261220/run.sh
# Read:  python runs/j1-flowprop-20261220/summarize.py
set -u
cd "$(dirname "$0")/../.."
OUT=runs/j1-flowprop-20261220
mkdir -p "$OUT"
shopt -s nullglob dotglob
prior=("$OUT"/*.jsonl "$OUT"/*.log)
if (( ${#prior[@]} )); then
  echo "Refusing to start with previous output in $OUT" >&2
  exit 1
fi
# Reserve the batch log before backgrounding, even if two launchers start together.
(set -o noclobber; : > "$OUT/xargs.log") || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 DX300_WANDB=0

job() {  # job soil:factor
  soil=${1%%:*}; f=${1##*:}; name="${soil}_f${f}"
  source .venv/bin/activate
  timeout 3600 python -m tools.j1_retime --soil "$soil" --factors "$f" --mode dig \
    --retime-segments dig lift_swing --parts 4 --cartesian --strict --eff 0.85 --aux-kw 10 \
    --supply-mode flow_prop --diagnose-strict --target-payload-kg 620 --fill-stop predictive \
    --soil-after-stop --post-stop-mode rhs --exit-phase curl --exit-s auto --handover bumpless \
    --out "$OUT/$name.jsonl" > "$OUT/$name.log" 2>&1
  rc=$?
  [ "$rc" -eq 124 ] && echo "TIMEOUT after 3600 s" >> "$OUT/$name.log"
  [ "$rc" -ne 0 ] && echo "exit code $rc" >> "$OUT/$name.log"
  return "$rc"
}
export -f job
export OUT

nohup bash -c 'printf "%s\n" clay:1.0 clay:1.12 clay:1.35 sand:1.0 sand:1.12 sand:1.35 gravel:1.0 gravel:1.12 gravel:1.35 \
  | xargs -P 9 -I{} bash -c "job {}"' >> "$OUT/xargs.log" 2>&1 &
echo "started pid $!, logs in $OUT/*.log"
