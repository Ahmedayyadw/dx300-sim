#!/bin/bash
# Lab B1 final + R1 payload robustness: 100 unseen moves (seed 123), 4 payload variants
# (baseline full bucket; fill_half, fill, dump = payload step at t = 5 s), PD vs LQR vs ADRC.
# Settings picked from the tuning sweep (tools/b1_tune.sh, 20 tuning moves):
#   LQR q_e = 3, q_w = 1 (q_e = 10 and 100 push the boom above the relief pressure: rejected)
#   ADRC wc = 1.7 rad/s = PD bandwidth (wc = 2.5 above relief, 3.5 unstable)
cd "$(dirname "$0")/.."
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
V="variants=[baseline,fill_half,fill,dump] scenarios.seed=123 scenarios.n=100"
$PY rl/15_flex8dof_pd.py ctrl.type=pd   $V out_csv=rl/b1_pd_new100_variants.csv
$PY rl/15_flex8dof_pd.py ctrl.type=lqr  ctrl.lqr.q_e=3.0 ctrl.lqr.q_w=1.0 $V out_csv=rl/b1_lqr_new100_variants.csv
$PY rl/15_flex8dof_pd.py ctrl.type=adrc ctrl.adrc.wc=1.7 $V out_csv=rl/b1_adrc_new100_variants.csv
echo ALLDONE
