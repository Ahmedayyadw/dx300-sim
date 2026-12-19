"""Opt-in flow-share supply mode: scale actuator flows to the pooled cap instead of rejecting."""

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import j1_hydraulics as H
from tools.j1_retime import share_time_lost, strict_supply


def _case(shortfall=None):
    p = F.params()
    supply = dict(shaft_kw=100, efficiency=0.8, max_lpm=494, reject_shortfall=True)
    if shortfall is not None:
        supply["shortfall"] = shortfall
    p.update(boom_losses=True, supply=supply)
    q = p["q0"]
    lo, hi = F.relief_limits(q, p)
    w = np.array([0.4, 0.3, -0.25, -0.5])
    tau = np.where(w > 0, hi, lo)
    return p, q, w, tau


def test_share_mode_scales_instead_of_rejecting():
    p, q, w, tau = _case(shortfall="share")
    out = H.supply_state(q, w, tau, p)
    demand = np.asarray(out["demand_lpm"])
    served = np.asarray(out["served_lpm"])
    assert np.all(served <= demand + 1e-9)
    assert out["served_ratio"] == pytest.approx(np.min(served / demand))
    assert 0 < out["served_ratio"] < 1.0
    # Uniform proportional scaling: every actuator keeps the same served fraction.
    assert served.sum() == pytest.approx(demand.sum() * out["served_ratio"])
    assert np.allclose(served / demand, out["served_ratio"])


def test_default_reject_unchanged_by_share_key_absence():
    p, q, w, tau = _case(shortfall=None)
    with pytest.raises(ValueError, match="Infeasible inlet flow or shaft power"):
        H.supply_state(q, w, tau, p)


def test_share_time_lost_constant_scale():
    t = np.linspace(0.0, 2.0, 201)
    lost, min_scale = share_time_lost(t, np.full_like(t, 0.5))
    assert lost == pytest.approx(2.0)
    assert min_scale == pytest.approx(0.5)


def test_share_time_lost_zero_when_unscaled():
    t = np.linspace(0.0, 1.0, 11)
    lost, min_scale = share_time_lost(t, np.ones_like(t))
    assert lost == pytest.approx(0.0)
    assert min_scale == pytest.approx(1.0)


def test_strict_supply_share_key_only_when_requested():
    assert "shortfall" not in strict_supply(eff=0.85, aux_kw=10.0)
    s = strict_supply(eff=0.85, aux_kw=10.0, share=True)
    assert s["shortfall"] == "share"
    assert s["shaft_kw"] == strict_supply(eff=0.85, aux_kw=10.0)["shaft_kw"]


def test_share_overshoot_is_not_strict_feasible_but_completes():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_retime import RetimedReference, retime_config, simulate_cycle

    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = simulate_cycle(cfg, ref, cartesian=True, supply=strict_supply(eff=0.2, aux_kw=10.0, share=True))
    assert res["strict_error"] is None
    assert res["strict_feasible"] is False
    assert res["share"]["share_feasible"] is True
    assert res["share"]["max_overshoot_pct"] > 0
    assert res["share"]["min_scale"] < 1 - 1e-9
    assert res["share"]["max_overshoot_pct"] == pytest.approx(100 * (1 / res["share"]["min_scale"] - 1))


def test_default_reject_records_strict_error_unchanged():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_retime import RetimedReference, retime_config, simulate_cycle

    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = simulate_cycle(cfg, ref, cartesian=True, supply=strict_supply(eff=0.2, aux_kw=10.0))
    assert res["strict_feasible"] is False
    assert res["strict_error"].endswith("Infeasible inlet flow or shaft power")
    assert "share" not in res
