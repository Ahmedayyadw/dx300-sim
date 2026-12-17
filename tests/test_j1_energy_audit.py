"""Independent storage calculation, using the three specialist initial conditions."""

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_dyn as D


def storage(x, p, hold):
    q, v, a, w = x.reshape(4, 4)
    s = np.sin(np.cumsum(q[1:]))
    z = p["z0"] + np.r_[0, np.cumsum(p["L"] * s)[:-1]] + p["lc"] * s
    kinetic = v @ D.M(q, p["P"]) @ v + w @ p["J"] @ w
    return (kinetic + (a - q) @ F.kvec(q, p) @ (a - q)) / 2 + p["g"] * (p["m"] @ z) - hold @ a


@pytest.mark.parametrize("case", ["SW-001", "HYD-001", "MECH-04"])
def test_release(case):
    p = F.params(relief=False, bucket_L=1.802 if case == "MECH-04" else 1.60)
    hold = np.zeros(4)
    grid = None
    if case == "SW-001":
        q = np.deg2rad([0, 20, -85, -50])
        a = q + [0.005, 0.015, -0.010, 0.012]
        v, end, tol = [0.2, 0.3, -0.2, 0.25], 0.25, 1e-9
    elif case == "HYD-001":
        q = np.deg2rad([0, 20, -85, -55])
        a = q + np.linalg.solve(F.kvec(q, p), 0.8 * F.relief_limits(q, p)[1])
        v, end, tol = [0, 0.25, -0.2, -0.3], 0.2, 1e-8
    else:
        q = np.deg2rad([0, 20, -85, -45])
        hold = D.G(q, p["P"])
        a = q + np.linalg.solve(F.kvec(q, p), hold) + np.deg2rad([0, 0.35, -0.35, -0.35])
        v, end, tol = [0.3, -0.15, 0.2, -0.15], 0.5, 1e-8
        grid = np.linspace(0, end, 101)
    p.update(B=np.zeros((4, 4)), D=np.zeros((4, 4)), tau_fn=lambda *_: hold, strict_geometry=True)
    x = np.r_[q, v, a, np.zeros(4)]
    for corrected in (False, True):
        p["elastic_gradient"] = corrected
        sol = solve_ivp(
            lambda t, y: F.dyn(t, y, p),
            (0, end),
            x,
            method="Radau",
            rtol=tol,
            atol=tol * 0.01,
            t_eval=grid,
        )
        assert sol.success and sol.t[-1] == end and np.isfinite(sol.y).all()
        drifts = np.abs([storage(y, p, hold) - storage(x, p, hold) for y in sol.y.T])
        print(case, corrected, "peak/end J", drifts.max(), drifts[-1])
        assert drifts.max() < 0.001 if corrected else drifts.max() > 1


def test_symbolic_link_torque():
    sp = pytest.importorskip("sympy")
    q, a = sp.symbols("q a", real=True)
    k = sp.Function("K")(q)
    torque = -sp.diff(k * (a - q) ** 2 / 2, q)
    assert sp.simplify(torque - k * (a - q) + sp.diff(k, q) * (a - q) ** 2 / 2) == 0
