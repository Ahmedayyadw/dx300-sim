"""Pump energy of the flex boom model uses the boom paper's definition (rl/lab09_common.e_pump_J):
E_pump = (W_pos + dp_valve * V) / eta_pump, with W_pos the positive boom work and V the swept volume.
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "rl"), ROOT]

from lab09_common import A_ANN_M2, A_CAP_M2, HYD, e_pump_J  # noqa: E402
from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_pump as PU  # noqa: E402


def test_boom_cylinder_areas_equal_boom_only_plant():
    """The flex boom cylinder (one equivalent cylinder) has the boom plant's cap and annulus areas."""
    p = F.params(relief=True)
    b, r, _, _ = p["cyl"][0]
    assert abs(np.pi / 4 * b * b - A_CAP_M2) < 1e-12
    assert abs(np.pi / 4 * (b * b - r * r) - A_ANN_M2) < 1e-12


def test_pump_energy_nonnegative_on_fixed_move():
    """One fixed 2 s move with the economical PD: W_pos, V and E_pump are all >= 0."""
    p = C.setup(payload_kg=0.0, relief=True, boom_losses=True, arm_bucket_pins=True)
    ctrl = C.EconomicalPD(p, estimator=True)
    m, _ = C.run_move(p, ctrl, 0.2, 0.9, T=2.0, dt=0.05)
    assert m["W_pos_J"] >= 0.0 and m["vol_m3"] >= 0.0
    e_kJ = e_pump_J({"W_pos_J": m["W_pos_J"], "vol_m3": m["vol_m3"]}) / 1e3
    assert e_kJ >= 0.0


def test_pump_terms_match_boom_paper_on_constant_speed_move():
    """Boom-only identity: constant boom speed om and cylinder moment arm, extending (v > 0).
    Then V = A_cap * arm * om * T and W_pos = sum of max(tau*om, 0) dt, and the flex helper returns
    exactly the boom paper's W_pos and V, so e_pump_J agrees with the boom-paper formula."""
    p = C.setup(payload_kg=0.0, relief=True, boom_losses=False, arm_bucket_pins=False)
    p["tau_fn"] = lambda t, x, pp: np.zeros(4)
    q = np.array([0.0, 0.3, np.radians(-80.0), np.radians(-60.0)])
    om = 0.05
    x = np.concatenate([q, [0.0, om, 0.0, 0.0], q, np.zeros(4)])
    t = np.arange(0.0, 1.0 + 1e-9, 0.05)
    X = np.tile(x, (len(t), 1))
    ps = [p] * len(t)
    W, V = PU.pump_terms(t, X, ps)
    arm = F.cyl_arms(q, p)[0]
    assert arm > 0.0
    # volume: A_cap * |arm * om| * T (trapezoid on a constant rate is exact)
    assert abs(V - A_CAP_M2 * arm * om * (t[-1] - t[0])) < 1e-9 * max(1.0, V)
    powers = np.array([F.forces(tk, xk, pk)[0][1] * om for tk, xk, pk in zip(t, X, ps)])
    W_ref = float(np.sum(0.5 * (np.maximum(powers[1:], 0) + np.maximum(powers[:-1], 0)) * np.diff(t)))
    assert abs(W - W_ref) < 1e-9 * max(1.0, W_ref)
    e_kJ = e_pump_J({"W_pos_J": W, "vol_m3": V}) / 1e3
    assert abs(e_kJ - (W + HYD.DP_VALVE_PA * V) / HYD.ETA_PUMP / 1e3) < 1e-12
    assert e_kJ >= 0.0


def test_pump_terms_subsampling_matches_control_grid():
    """stride picks the control-step samples of run_move (fine grid 0.005 s, control 0.05 s)."""
    p = C.setup(payload_kg=0.0, relief=True, boom_losses=False, arm_bucket_pins=False)
    p["tau_fn"] = lambda t, x, pp: np.zeros(4)
    q = np.array([0.0, 0.3, np.radians(-80.0), np.radians(-60.0)])
    x = np.concatenate([q, [0.0, 0.05, 0.0, 0.0], q, np.zeros(4)])
    t_fine = np.arange(0.0, 1.0 + 1e-9, 0.005)
    X = np.tile(x, (len(t_fine), 1))
    ps = [p] * len(t_fine)
    W_c, V_c = PU.pump_terms(t_fine, X, ps, stride=10)
    W_f, V_f = PU.pump_terms(t_fine[::10], X[::10], ps[::10])
    assert abs(W_c - W_f) < 1e-12 and abs(V_c - V_f) < 1e-12
