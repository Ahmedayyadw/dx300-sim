"""Opt-in strict_error diagnostics: which supply limit trips, requested vs limit, per actuator."""

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import j1_hydraulics as H
from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle, strict_supply


def _shortfall_case():
    p = F.params()
    p.update(
        boom_losses=True,
        supply=dict(shaft_kw=100, efficiency=0.8, max_lpm=494, reject_shortfall=True),
    )
    q = p["q0"]
    lo, hi = F.relief_limits(q, p)
    w = np.array([0.4, 0.3, -0.25, -0.5])
    tau = np.where(w > 0, hi, lo)
    return p, q, w, tau


def test_shortfall_exception_keeps_legacy_message_and_reports_limit():
    p, q, w, tau = _shortfall_case()
    with pytest.raises(H.SupplyInfeasible) as info:
        H.supply_state(q, w, tau, p)
    assert str(info.value) == "Infeasible inlet flow or shaft power"
    d = info.value.diag
    assert d["binding"] in ("flow", "shaft_power")
    # Binding limit is the larger of the two ratios, and both exceed 1 on rejection.
    assert max(d["flow_ratio"], d["shaft_ratio"]) > 1.0
    assert d["binding"] == ("flow" if d["flow_ratio"] >= d["shaft_ratio"] else "shaft_power")
    assert d["flow_cap_lpm"] == pytest.approx(494.0)
    assert d["shaft_cap_kw"] == pytest.approx(100.0)
    assert d["requested_lpm"] == pytest.approx(sum(d["actuator_demand_lpm"]))
    assert d["requested_lpm"] / d["flow_cap_lpm"] == pytest.approx(d["flow_ratio"])
    assert d["requested_kw"] / d["shaft_cap_kw"] == pytest.approx(d["shaft_ratio"])
    assert len(d["actuator_demand_lpm"]) == len(d["actuator_served_lpm"]) == 4
    assert len(d["actuator_bar"]) == 4


def test_strict_diag_off_by_default_and_on_when_requested():
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0)
    supply = strict_supply(eff=0.2, aux_kw=10.0)
    off = simulate_cycle(cfg, ref, cartesian=True, supply=supply)
    assert off["strict_error"] is not None
    assert "strict_diag" not in off
    on = simulate_cycle(cfg, ref, cartesian=True, supply=supply, diagnose_strict=True)
    assert on["strict_error"] == off["strict_error"]
    diag = on["strict_diag"]
    assert diag["binding"] in ("flow", "shaft_power")
    assert diag["segment"] == "dig"
    assert diag["t1"] > diag["t0"] >= 0.0
    assert np.isfinite(diag["tip_height_m"]) and np.isfinite(diag["tip_radius_m"])
    assert diag["payload_kg"] >= 0.0
    assert "soil_surface_z_m" in diag and "tip_above_surface_m" in diag
