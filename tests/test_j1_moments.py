"""Planar link moments about each instantaneous COM, without yaw motion."""

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P


@pytest.mark.parametrize("shift", [0, 0.01])
def test_pitch_balance(shift):
    p = F.params()
    q = np.deg2rad([0, 20, -85, -55])
    tip = np.array([-12000.0, 5000.0])
    ext = P.tip_jacobian(q, p).T @ tip
    q[3] += shift
    p.update(elastic_gradient=True, tau_ext=np.r_[0, ext], F_tip_ext=tip)
    th = q + np.linalg.solve(F.kvec(q, p), 0.75 * F.relief_limits(q, p)[1])
    x = np.r_[q, np.zeros(4), th, np.zeros(4)]
    pos = P.aligned_pins(q, p)
    loads = P.pin_forces(0, x, p)
    groups = [
        dict(A=loads["A"], B1=loads["boom_cyl"], B2=-loads["arm_cyl"], B3=-loads["B3"]),
        dict(
            B3=loads["B3"],
            C1=loads["arm_cyl"],
            C2=-loads["bkt_cyl"],
            C3=loads["rocker_C3"],
            C4=-loads["C4"],
        ),
        dict(C4=loads["C4"], D1=loads["link_D1"], D2=tip),
    ]
    moments = []
    for i, (base, angle, group) in enumerate(zip(["A", "B3", "C4"], np.cumsum(q[1:]), groups)):
        center = pos[base] + p["lc"][i] * np.array([np.cos(angle), np.sin(angle)])
        moments.append(sum(np.linalg.det([pos[k] - center, v]) for k, v in group.items()))
    required = p["Ic"] * np.cumsum(F.dyn(0, x, p)[5:8])
    print("missing couples Nm", required - moments)
    assert max(abs(required - moments)) > 100
    gradient, held = P.pitch_couples(x, p)
    assert bool(np.linalg.norm(held) > 1) == bool(shift)
    np.testing.assert_allclose(moments + gradient + held, required, atol=0.01, rtol=0)
