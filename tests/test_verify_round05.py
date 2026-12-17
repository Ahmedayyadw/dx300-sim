"""Independent Scientific Verification Round 5 — adversarial test suite.

Lives strictly on verify/round-05. Captures new Round 5 findings (R5-NEW-01)
as strict xfails alongside verified Round 4 closures.
"""

from dataclasses import replace

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import j1_relief as R
from dx300sim import soil as S
from tools.j1_diesel_baseline import BRACKETS, simulate_shaft


@pytest.mark.xfail(strict=True, reason="R5-NEW-01a: bare chamber() retains strict=True and crashes Radau on negative trial step")
def test_r5_d1_bare_chamber_radau_crash():
    ev = lambda t, y: y[0]
    ev.terminal = True
    ev.direction = -1
    sol = solve_ivp(
        lambda t, y: [R.chamber(y[0], 0.0, 1e-3, 1e-12, 32e6, 1e-9).rate_pa_s],
        (0.0, 0.02),
        [1e6],
        method="Radau",
        events=ev,
    )
    assert sol.status == 1


@pytest.mark.xfail(strict=True, reason="R5-NEW-01b: integrate_chamber crashes Radau at rtol=1e-9 on discontinuous port step")
def test_r5_d1_integrate_chamber_tight_rtol_discontinuity():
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
    )
    assert res["pressure_pa"][-1] == pytest.approx(5e6, rel=1e-3)


@pytest.mark.xfail(strict=True, reason="R5-NEW-01c: integrate_chamber default max_step=inf skips 4 ms refill pulse under Radau")
def test_r5_d1_integrate_chamber_default_max_step_skips_pulse():
    def port(t):
        if t < 0.004:
            return 0.0
        if t < 0.008:
            return 3e-3
        return 0.0

    res = R.integrate_chamber(
        (0.0, 0.015), 1e6, port, lambda t: 1e-3, 1e-12, 32e6, 1e-9, method="Radau"
    )
    assert res["pressure_pa"].max() == pytest.approx(8e6, rel=0.05)


@pytest.mark.parametrize("method", ["Radau", "BDF", "DOP853"])
def test_r5_d1_integrate_chamber_with_max_step_matches_analytic(method):
    def port(t):
        if t < 0.004:
            return 0.0
        if t < 0.008:
            return 3e-3
        return 0.0

    res = R.integrate_chamber(
        (0.0, 0.015), 1e6, port, lambda t: 1e-3, 1e-12, 32e6, 1e-9, method=method, max_step=5e-4
    )
    assert res["pressure_pa"].max() == pytest.approx(8e6, rel=1e-3)
    assert res["pressure_pa"][-1] == pytest.approx(1e6, rel=1e-3)


def test_r5_d9_diesel_underspeed_and_overspeed_closure():
    t = np.linspace(0.0, 2.0, 801)
    ru = simulate_shaft(t, np.full_like(t, 400.0), np.full_like(t, 400.0), BRACKETS["conservative"])
    assert ru["speed_boundary_hit"] and ru["infeasible_overload"]
    assert ru["boundary_clamp_J"] == 0.0
    assert abs(ru["shaft_residual_J"]) < 0.01

    bo = replace(BRACKETS["conservative"], target_rpm=2020.0)
    ro = simulate_shaft(t, np.where(t < 0.5, 130.0, 0.0), np.full_like(t, 200.0), bo)
    assert abs(ro["shaft_residual_J"]) < 0.01


def test_r5_d2_d8_kvec_perturbation_and_guards():
    p = F.params()
    k0 = F.kvec(p["q0"], p)[0, 0]
    assert F.kvec(p["q0"], dict(p, beta=0.75e9))[0, 0] == pytest.approx(0.5 * k0, rel=1e-12)
    assert F.kvec(p["q0"], dict(p, Vh_boom=0.006))[1, 1] < F.kvec(p["q0"], p)[1, 1]


def test_r5_d3_sticky_clay_finite_and_nonnegative_H():
    sticky = S.Soil("sticky_soft_clay", 1800.0, 10e3, 15.0, 10.0, 10e3)
    for al in (10.0, 30.0, 45.0, 85.0):
        r = S.fee_force(0.1, al, sticky)
        assert np.isfinite(r["H"]) and r["H"] > 0.0
