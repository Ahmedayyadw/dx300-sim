import numpy as np
import pytest


def test_screen_inlet_sign_and_no_credit():
    from dx300sim import flex8dof as F
    from tools.j1_screen import demand

    p = F.params()
    q = p["q0"]
    lo, hi = F.relief_limits(q, p)
    w = np.array([0.4, 0.3, -0.25, -0.5])
    x = np.r_[q, np.zeros(4), p["th0"], w]
    p["tau_fn"] = lambda *_: np.where(w > 0, hi, lo)
    q1, p1 = demand(0, x, p)
    assert p1 == pytest.approx(F.actuator_torque(0, x, p) @ w / 1000)
    assert q1 > 494 and p1 > 147
    p["tau_fn"] = lambda *_: np.where(w > 0, lo, hi)
    q2, p2 = demand(0, x, p)
    assert q2 == q1 and p2 == 0


def test_pooled_manifold_and_clip():
    from dx300sim import flex8dof as F
    from tools.j1_screen import inspect_sample

    p = F.params()
    q = p["q0"]
    p["tau_fn"] = lambda *_: 2 * F.relief_limits(q, p)[1]
    x = np.r_[q, np.zeros(4), p["th0"], [0.4, 0.3, 0.25, 0.5]]
    flow, positive, manifold, clipped, ratio = inspect_sample(0, x, p)
    assert manifold >= positive > 0 and clipped and flow > 0 and ratio > 0


def test_time_budget_crossings_and_boundary():
    from tools.j1_screen import time_budget

    # Triangular 60 L/min excess over 1s then a discontinuous command change
    result = time_budget([0, 2, 2, 3], [0, 120, 60, 60], 60)
    assert result == pytest.approx((0.5, 0.5, 2))
