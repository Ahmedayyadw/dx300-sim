"""Pump terms of a sampled flex-model boom move, on the boom paper's definition.

The boom-only plant (rl/boom_env_real.py) accumulates, per step, W_pos_J += max(tau*om, 0) dt and
vol_m3 += A * |v| dt, with v = r(theta) * om, A = A_cap if v >= 0 else A_ann. Here the same two integrals
are taken over the flex model's boom cylinder pair: tau = s[1] (boom actuator torque), r = cylinder
moment arm, A_cap / A_ann from p['cyl'][0] (one equivalent cylinder, equal to the boom plant's N_CYL=2
areas: checked in tests/test_flex8dof_pump.py). The pump energy is then rl/lab09_common.e_pump_J of
(W_pos_J, vol_m3); this module does not know the pump constants.
"""
import numpy as np

from dx300sim import flex8dof as F


def pump_terms(t, X, ps, stride=1):
    """W_pos [J] and swept volume V [m3] of one move.

    t: (n,) times [s]; X: (n, 16) states; ps: n parameter dicts (payload changes); stride: keep
    every stride-th sample (run_move samples the fine grid 0.005 s; stride 10 gives the 0.05 s
    control grid that the env and the BC/SAC evaluations see). Trapezoid rule on the kept samples.
    """
    t = np.asarray(t, dtype=float)
    idx = np.arange(0, len(t), stride)
    P = np.empty(len(idx))
    Q = np.empty(len(idx))
    for j, k in enumerate(idx):
        x, p = X[k], ps[k]
        tau = F.forces(t[k], x, p)[0][1]
        om = float(x[5])
        v = float(F.cyl_arms(x[:4], p)[0]) * om
        b, r, _, _ = p['cyl'][0]
        A_cap = np.pi / 4 * b * b
        A_ann = A_cap - np.pi / 4 * r * r
        P[j] = tau * om
        Q[j] = (A_cap if v >= 0.0 else A_ann) * abs(v)
    tk = t[idx]
    dt = np.diff(tk)
    W = float(np.sum(0.5 * (np.maximum(P[1:], 0.0) + np.maximum(P[:-1], 0.0)) * dt))
    V = float(np.sum(0.5 * (Q[1:] + Q[:-1]) * dt))
    return W, V
