#!/bin/bash
# Lab B1 tuning sweep: 20 tuning moves (seed 7), empty + full bucket, same plant as the PD (Lab 15b)
cd "$(dirname "$0")/.."
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
$PY rl/15_flex8dof_pd.py ctrl.type=pd out_csv=logs/b1_tune_pd.csv
for g in "1.0 1.0" "10.0 1.0" "100.0 10.0"; do set -- $g
  $PY rl/15_flex8dof_pd.py ctrl.type=lqr ctrl.lqr.q_e=$1 ctrl.lqr.q_w=$2 out_csv=logs/b1_tune_lqr_${1}_${2}.csv; done
for w in 1.7 2.5 3.5; do
  $PY rl/15_flex8dof_pd.py ctrl.type=adrc ctrl.adrc.wc=$w out_csv=logs/b1_tune_adrc_${w}.csv; done
echo ALLDONE
