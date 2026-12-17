"""Fixed compliance synthetic chamber. All numbers here are test excitations."""

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from dx300sim.j1_relief import chamber


@pytest.mark.parametrize("method", ["Radau", "DOP853"])
def test_release_and_closure(method):
    compliance = 1e-11
    crack = 20e6
    g = 1e-10
    p0 = 30e6

    def ode(t, y):
        a = chamber(y[0], 0, 0, compliance, crack, g)
        return a.rate_pa_s, a.relief_w

    s = solve_ivp(ode, [0, 0.5], [p0, 0], method=method, rtol=1e-9, atol=1e-9)
    assert s.success
    p, heat = s.y
    np.testing.assert_allclose(p, crack + (p0 - crack) * np.exp(-g * s.t / compliance), rtol=2e-9)
    assert np.all(np.diff(heat) >= 0)
    np.testing.assert_allclose(
        heat + compliance * p**2 / 2, compliance * p0**2 / 2, atol=1e-5, rtol=0
    )


def test_makeup_and_piston_work():
    a = chamber(0, 0, 0.003, 1e-11, 20e6, 1e-10)
    assert a.makeup_m3_s == 0.003 and a.rate_pa_s == 0
    for p in (1e6, 20e6, 30e6):
        a = chamber(p, 0.004, 0.002, 1e-11, 20e6, 1e-10)
        assert p * 1e-11 * a.rate_pa_s == pytest.approx(p * 0.004 - p * 0.002 - a.relief_w)
    with pytest.raises(ValueError):
        chamber(-1, 0, 0, 1e-11, 20e6, 1e-10)
