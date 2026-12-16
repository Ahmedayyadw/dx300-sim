#!/bin/bash
# Re-run the J1 labs with the identified bucket link 1.802 m (configs 21/24, plant.bucket_L).
# Order matters: 22, 25, 25b and 26 read the cycle settings of configs 21/24.
set -e
cd "$(dirname "$0")/.."
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
$PY rl/21_flex8dof_cycle.py
$PY rl/21_flex8dof_cycle.py --config-name 24_flex8dof_cycle_fast
$PY rl/22_bucket_soil.py
for s in none sand clay gravel; do $PY rl/25_cycle_soil.py $s; $PY rl/25_cycle_soil.py $s --stiff-dig; done
$PY rl/25_cycle_soil.py clay 3 1.5                      # the kp 3 / kd 1.5 clay variant in the summary
for s in none sand clay gravel; do $PY rl/25b_pin_loads_soil.py $s; done
$PY rl/25b_pin_loads_soil.py plot
for s in none sand clay gravel; do for c in pd pd_dig lqr adrc; do $PY rl/26_cycle_controllers.py $s $c; done; done
$PY rl/26_cycle_controllers.py --plot
echo ALLDONE
