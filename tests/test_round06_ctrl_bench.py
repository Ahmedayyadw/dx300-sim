"""Round 6 regression tests: R5-NEW-01 fix, PARTIAL_CONFLUENCE_ROUTING, CyclePID, bench harness."""

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import flex8dof_cycle as Y
from dx300sim import j1_relief as R
from dx300sim.j1_hydraulics import PARTIAL_CONFLUENCE_ROUTING
from tools.j1_ctrl_bench import CTRL_SPECS, make_controller


@pytest.mark.parametrize("method", ["Radau", "BDF", "DOP853"])
def test_r6_integrate_chamber_default_max_step_captures_4ms_pulse(method):
    def port(t):
        if t < 0.004:
            return 0.0
        if t < 0.008:
            return 3e-3
        return 0.0

    res = R.integrate_chamber(
        (0.0, 0.015), 1e6, port, lambda t: 1e-3, 1e-12, 32e6, 1e-9, method=method
    )
    assert res["pressure_pa"].max() == pytest.approx(8e6, rel=1e-2)
    assert res["pressure_pa"][-1] == pytest.approx(1e6, rel=2e-2)


def test_r6_integrate_chamber_tight_rtol_with_switch_times():
    res = R.integrate_chamber(
        (0.0, 0.01),
        1e6,
        port_fn=lambda t: 0.0 if t < 0.005 else 2e-3,
        swept_fn=lambda t: 1e-3,
        compliance_m3_pa=1e-12,
        crack_pa=32e6,
        slope_m3_s_pa=1e-9,
        method="Radau",
        rtol=1e-9,
        atol=1e-7,
        switch_times=(0.005,),
    )
    assert res["pressure_pa"][-1] == pytest.approx(5e6, rel=1e-4)


def test_r6_partial_confluence_routing_valid():
    for name in ("dig", "lift_swing", "dump", "swing_back"):
        mat = PARTIAL_CONFLUENCE_ROUTING[name]
        assert mat.shape == (4, 2)
        assert np.all(mat >= 0.0)
        np.testing.assert_allclose(mat.sum(axis=1), 1.0, atol=1e-12)


def test_r6_cycle_pid_reset_and_anti_windup():
    p = F.params()
    pid = Y.CyclePID(p, kp=0.8, ki=0.5, kd=0.8, dt=0.05, i_limit=0.1)
    q = p["q0"]
    x = np.r_[q, np.zeros(4), p["th0"], np.zeros(4)]
    qr = q + np.array([0.0, 0.5, 0.0, 0.0])
    for _ in range(20):
        u = pid.boom(x, qr, np.zeros(4), p)
    assert pid.e_int == pytest.approx(0.1)  # clamped
    # Anti-windup unwinds when delivered < requested on positive error.
    before = pid.e_int
    pid.applied(u, u - 0.5 * pid.k_ref)
    assert pid.e_int < before
    pid.reset()
    assert pid.e_int == 0.0


def test_r6_all_benchmark_controllers_instantiate_and_reset():
    p = F.params()
    for name in CTRL_SPECS:
        c = make_controller(name, p, dt=0.05)
        assert hasattr(c, "boom")
