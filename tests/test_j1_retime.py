import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim.j1_cycle_env import CycleEnv
from dx300sim.j1_hydraulics import PROVISIONAL_CONFLUENCE, pump_demand
from tools.j1_protocol import config
from tools.j1_retime import RetimedReference


def test_retimed_reference_scales_only_selected_segment():
    base = CycleEnv(config()).ref
    # Dig-only stretch by 1.3
    r_dig = RetimedReference(base, factor=1.3, segments=("dig",))
    assert r_dig.segments[0]["T"] == pytest.approx(base.segments[0]["T"] * 1.3)
    for i in range(1, len(base.segments)):
        assert r_dig.segments[i]["T"] == pytest.approx(base.segments[i]["T"])
    # Waypoints at segment ends must match identically.
    for s_b, s_r in zip(base.segments, r_dig.segments, strict=True):
        qb, vb = base(s_b["t_move"])
        qr, vr = r_dig(s_r["t_move"])
        np.testing.assert_allclose(qr, qb, atol=1e-12)
        np.testing.assert_allclose(vr, 0.0, atol=1e-12)
    # Peak dig velocity scales as 1/1.3.
    td_b = np.linspace(0, base.segments[0]["T"], 501)
    td_r = np.linspace(0, r_dig.segments[0]["T"], 501)
    vb_max = np.max(np.abs([base(t)[1] for t in td_b]), axis=0)
    vr_max = np.max(np.abs([r_dig(t)[1] for t in td_r]), axis=0)
    np.testing.assert_allclose(vr_max, vb_max / 1.3, rtol=1e-3, atol=1e-9)


def test_retimed_reference_rejects_nonpositive_factor():
    base = CycleEnv(config()).ref
    for bad in (0.0, -1.2, np.nan, np.inf):
        with pytest.raises(ValueError):
            RetimedReference(base, factor=bad)


def test_pump_demand_conservation_and_validation():
    p = F.params()
    q = p["q0"]
    # Swing powered (+), boom powered (+), arm overrunning (-), bucket stationary (0).
    w = np.array([0.2, 0.15, -0.1, 0.0])
    tau = np.array([40000.0, 200000.0, 100000.0, 0.0])
    d = pump_demand(q, w, tau, p, engine_rpm=1900.0, bank_weights=PROVISIONAL_CONFLUENCE)
    assert d["total_lpm"] == pytest.approx(d["powered_lpm"] + d["makeup_lpm"])
    assert d["makeup_lpm"] > 0.0  # arm is overrunning
    assert d["branch_bar"][2] == 0.0  # overrunning branch has zero gauge pressure demand
    assert d["bank_lpm"].sum() == pytest.approx(d["total_lpm"])
    # Displacement per pump matches total_lpm * 1000 / rpm / 2
    assert d["disp_per_pump_cc_rev"] == pytest.approx(d["total_lpm"] * 1000.0 / 1900.0 / 2.0)
    # Power hierarchy: independent <= bank_total <= common_manifold
    assert d["independent_kw"] <= d["bank_total_kw"] + 1e-9
    assert d["bank_total_kw"] <= d["common_manifold_kw"] + 1e-9

    with pytest.raises(ValueError):
        pump_demand(q, w, tau, p, engine_rpm=0.0)
    with pytest.raises(ValueError):
        pump_demand(q, w, tau, p, engine_rpm=1900.0, bank_weights=np.ones((4, 2)))


def test_step_edges_monotonic_at_hold_boundaries():
    dt = 0.05
    for parts in (1, 2, 4, 8):
        edges = [float(np.linspace(k * dt, (k + 1) * dt, parts + 1)[-1]) for k in range(400)]
        starts = [float(np.linspace((k + 1) * dt, (k + 2) * dt, parts + 1)[0]) for k in range(400)]
        assert all(s >= e for e, s in zip(edges, starts, strict=True))
