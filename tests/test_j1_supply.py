from types import SimpleNamespace

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import flex8dof_cycle as Y
from dx300sim import j1_hydraulics as H


def test_gross_boundary_and_no_hidden_clipping():
    p = F.params(relief=False)
    p.update(boom_losses=True, tau_fn=lambda *_: np.array([0.0, 2e6, 0.0, 0.0]))
    x = np.r_[p["q0"], np.zeros(4), p["th0"], [0, 0.5, 0, 0]]
    gross, loss = F.drive_power(0, x, p)
    assert gross[1] == 1e6 and loss[1] > 0
    p["Fc"] *= 2
    g2, l2 = F.drive_power(0, x, p)
    assert g2[1] == gross[1] and l2[1] > loss[1]


def test_phase_partition_includes_each_interval_once():
    t = np.array([0.0, 0.5, 1.0])
    h = dict(
        t=t, power_kW=np.tile([2.0, -3, 0, 0], (3, 1)), pressure_bar=np.ones((3, 4)), pins_kN={}
    )
    ref = SimpleNamespace(
        segments=[dict(name="p", payload=0, t_start=a, t_end=b) for a, b in [(0, 0.3), (0.3, 1.02)]]
    )
    a, b = Y.phase_summary(h, ref)
    assert a["E_drive_kJ"][0] == pytest.approx(0.6)
    assert b["E_negative_kJ"][1] == pytest.approx(2.1)
    assert b["duration"] == pytest.approx(0.7)


def test_supply_on_real_geometry_and_overrun():
    p = F.params()
    p.update(
        boom_losses=True,
        supply=dict(shaft_kw=100, efficiency=0.8, max_lpm=494, reject_shortfall=False),
    )
    q = p["q0"]
    lo, hi = F.relief_limits(q, p)
    p["tau_fn"] = lambda *_: np.where(w > 0, hi, lo)
    w = np.array([0.4, 0.3, -0.25, -0.5])
    x = np.r_[q, np.zeros(4), p["th0"], w]
    result = H.supply_state(q, w, p["tau_fn"](), p)
    assert result["demand_lpm"].sum() > 494
    assert result["served_lpm"].sum() <= 494 + 1e-9
    assert result["shaft_kw"] == pytest.approx(100)
    assert F.drive_power(0, x, p)[0].sum() == pytest.approx(80000)
    p["tau_fn"] = lambda *_: hi
    x[13] = -1
    gross, loss = F.drive_power(0, x, p)
    assert gross[1] == pytest.approx(-hi[1])
    assert 0 < loss[1] < abs(gross[1])
    p["supply"]["reject_shortfall"] = True
    with pytest.raises(ValueError, match="flow"):
        F.dyn(0, x, p)


@pytest.mark.parametrize("bad", [np.inf, np.nan, 0, -1])
def test_supply_input(bad):
    with pytest.raises(ValueError):
        H.dispatch([1], [1], bad, 494, 1)


def test_phase_without_samples_and_hold_jump():
    t = np.array([0.0, 1.0, 2.0])
    h = dict(
        t=t,
        power_kW=np.ones((3, 4)),
        left_power_kW=np.full((2, 4), 3.0),
        pressure_bar=np.ones((3, 4)),
        pins_kN={},
    )
    ref = SimpleNamespace(
        segments=[
            dict(name="p", payload=0, t_start=a, t_end=b)
            for a, b in [(0, 0.2), (0.2, 0.6), (0.6, 2.0)]
        ]
    )
    summaries = Y.phase_summary(h, ref)
    assert sum(s["E_drive_kJ"][0] for s in summaries) == pytest.approx(4.0)
    assert np.isnan(summaries[1]["p_peak_bar"]).all()


def test_drive_signed_overrun_high_speed():
    p = F.params()
    q = p["q0"]
    p.update(boom_losses=True, tau_fn=lambda *_: F.relief_limits(q, p)[1])
    x = np.r_[q, np.zeros(4), p["th0"], [0, 0.5, 0, 0]]
    gross, loss = F.drive_power(0, x, p)
    assert gross[1] > 0 and gross[1] - loss[1] < 0
    p["supply"] = dict(shaft_kw=147.0, efficiency=1.0, auxiliary_kw=10.0, reject_shortfall=False)
    assert F.drive_power(0, x, p)[0].sum() == pytest.approx(137000)
