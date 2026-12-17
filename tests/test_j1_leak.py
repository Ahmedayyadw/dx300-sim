"""Synthetic boundary conditions and conductance, never OEM fault labels."""

import math

import pytest

from dx300sim import flex8dof as F
from dx300sim.j1_leak import blocked_hold, load_hold

P = F.params()
A = math.pi / 4 * P["cyl"][0, 0] ** 2
B = A - math.pi / 4 * P["cyl"][0, 1] ** 2
G = 1e-11


def test_fixed_load_changes_flow_and_drift_without_pressure_scaling():
    healthy = load_hold(P, 2e5, 1e6, 0)
    fault = load_hold(P, 2e5, 1e6, G)
    assert healthy.head_pa == fault.head_pa == pytest.approx((2e5 + B * 1e6) / A)
    assert healthy.makeup_m3_s == healthy.drift_m_s == healthy.heat_w == 0
    assert fault.makeup_m3_s == pytest.approx(G * (fault.head_pa - 1e6))
    assert fault.drift_m_s == pytest.approx(-fault.makeup_m3_s / A)
    assert fault.rod_return_m3_s == pytest.approx(fault.makeup_m3_s + B * fault.drift_m_s)
    assert fault.heat_w == pytest.approx(-2e5 * fault.drift_m_s - 1e6 * fault.rod_return_m3_s)


@pytest.mark.parametrize("a,b", [(12e6, 1e6), (1e6, 12e6), (1e6, 1e6)])
def test_clamp_conserves_volume_and_dissipates_stored_energy(a, b):
    x = 0.3 * P["cyl"][0, 2]
    va = P["Vh"] + A * x
    vb = P["Vh"] + B * (P["cyl"][0, 2] - x)
    state = blocked_hold(P, x, a, b, G, 0.5)
    assert va * state.head_pa + vb * state.rod_pa == pytest.approx(va * a + vb * b)
    loss = va * (a**2 - state.head_pa**2) + vb * (b**2 - state.rod_pa**2)
    assert state.heat_j == pytest.approx(loss / (2 * P["beta"]))
    assert state.heat_j >= 0
    if a != b:
        assert min(a, b) < min(state.head_pa, state.rod_pa)
        assert max(state.head_pa, state.rod_pa) < max(a, b)
    assert blocked_hold(P, x, a, b, 0, 10) == blocked_hold(P, x, a, b, G, 0)
    tiny = blocked_hold(P, x, a, b, G, 1e-10)
    assert tiny.heat_j / 1e-10 == pytest.approx(G * (a - b) ** 2)


@pytest.mark.parametrize("x,g,t", [(-1, G, 1), (2, G, 1), (0, -G, 1), (0, G, -1), (0, math.nan, 1)])
def test_invalid_state(x, g, t):
    with pytest.raises(ValueError):
        blocked_hold(P, x, 0, 1e6, g, t)
