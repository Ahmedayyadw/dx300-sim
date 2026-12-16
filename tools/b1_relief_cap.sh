#!/bin/bash
# Lab B1 with the relief cap (plant.relief_cap=true): same 100 unseen moves and payload variants as tools/b1_final.sh
cd "$(dirname "$0")/.."
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
V="variants=[baseline,fill_half,fill,dump] scenarios.seed=123 scenarios.n=100 plant.relief_cap=true"
$PY rl/15_flex8dof_pd.py ctrl.type=pd   $V out_csv=rl/b1_pd_new100_variants_cap.csv
$PY rl/15_flex8dof_pd.py ctrl.type=lqr  ctrl.lqr.q_e=3.0 ctrl.lqr.q_w=1.0 $V out_csv=rl/b1_lqr_new100_variants_cap.csv
$PY rl/15_flex8dof_pd.py ctrl.type=adrc ctrl.adrc.wc=1.7 $V out_csv=rl/b1_adrc_new100_variants_cap.csv
echo ALLDONE
