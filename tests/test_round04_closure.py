"""Round 4 engineering closure regression tests (WP01–WP07)."""

import math
from pathlib import Path

import numpy as np
import pytest

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import j1_relief as R
from dx300sim import soil as S
from dx300sim.j1_hydraulics import SWING_PRIORITY_ROUTING
from tools.j1_diesel_baseline import BRACKETS, simulate_shaft

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("method", ["Radau", "BDF", "DOP853"])
def test_wp02_integrate_chamber_cavitation_and_recovery(method):
    # Drain to p=0 at t=0.001 s, hold in cavitation, then refill after t=0.005 s.
    res = R.integrate_chamber(
        (0.0, 0.01),
        1e6,
        port_fn=lambda t: 0.0 if t < 0.005 else 2e-3,
        swept_fn=lambda t: 1e-3,
        compliance_m3_pa=1e-12,
        crack_pa=32e6,
        slope_m3_s_pa=1e-9,
        method=method,
        rtol=1e-6,
        atol=1e-4,
    )
    assert res["cavitated"]
    assert np.all(res["pressure_pa"] >= 0.0)
    assert res["t"][-1] == pytest.approx(0.01)


def test_wp02_strict_chamber_still_rejects_negative_and_nonstrict_clamps():
    with pytest.raises(ValueError):
        R.chamber(-10.0, 0.0, 0.0, 1e-12, 32e6, 1e-9, strict=True)
    bal = R.chamber(-10.0, 0.0, 1e-3, 1e-12, 32e6, 1e-9, strict=False)
    assert bal.rate_pa_s == 0.0
    assert bal.makeup_m3_s == pytest.approx(1e-3)
    assert bal.discharge_m3_s == 0.0


def test_wp03_wp06_kvec_updates_swing_and_dual_boom_vh():
    p = F.params()
    k0_orig = F.kvec(p["q0"], p)[0, 0]
    p_beta = dict(p, beta=1.0e9)
    assert F.kvec(p["q0"], p_beta)[0, 0] == pytest.approx(k0_orig * (1.0 / 1.5), rel=1e-12)
    p_ig = dict(p, ig=133.3771428571)
    assert F.kvec(p["q0"], p_ig)[0, 0] == pytest.approx(
        k0_orig * (133.3771428571 / (1280.0 / 9.9)) ** 2, rel=1e-12
    )
    p_vhs = dict(p, Vh_swing=0.004)
    assert F.kvec(p["q0"], p_vhs)[0, 0] == pytest.approx(0.5 * k0_orig, rel=1e-12)
    # Dual-boom Vh_boom = 0.006 m^3 reduces boom stiffness relative to default 0.003 m^3
    k1_3 = F.kvec(p["q0"], p)[1, 1]
    k1_6 = F.kvec(p["q0"], dict(p, Vh_boom=0.006))[1, 1]
    assert k1_6 < k1_3
    with pytest.raises(ValueError):
        F.kvec(p["q0"], dict(p, Vh_swing=0.0))
    with pytest.raises(ValueError):
        F.kvec(p["q0"], dict(p, Vh_boom=-0.001))


def test_wp04_diesel_stops_cleanly_at_speed_boundary_with_closed_energy():
    t = np.linspace(0.0, 2.0, 801)
    res = simulate_shaft(t, np.full_like(t, 400.0), np.full_like(t, 400.0), BRACKETS["conservative"])
    assert res["speed_boundary_hit"]
    assert res["infeasible_overload"]
    assert res["stopped_at_s"] is not None and res["stopped_at_s"] < 2.0
    assert res["boundary_clamp_J"] == 0.0
    assert abs(res["shaft_residual_J"]) < 1.0  # Closed to < 1 J (was -912.6 kJ!)


def test_wp05_sticky_clay_and_fill_modes():
    sticky = S.Soil("sticky_soft_clay", 1800.0, 10e3, 15.0, 10.0, 10e3)
    res = S.fee_force(0.1, 10.0, sticky)
    assert np.isfinite(res["H"]) and res["H"] > 0.0
    sc = B.SoilContact("sticky", soil=sticky, penetration_pa=1.5e6, fill_mode="mouth_sweep")
    assert np.isfinite(sc.fee(0.1, 10.0))

    # Pure vertical exit gives zero fill in both vertical_gate and mouth_sweep on curled bucket.
    p = F.params()
    q = p["q0"]
    tip, _, J = B.kin(q, p)
    v_up = np.r_[0, np.linalg.lstsq(J, [0, 1], rcond=None)[0]]
    for mode in ("vertical_gate", "mouth_sweep"):
        s = B.SoilContact("clay", fill_mode=mode)
        s.z_surf = tip[1] + 0.2
        s.step(np.r_[q, v_up], v_up, p, 0.05)
        assert s.V == 0.0
    with pytest.raises(ValueError):
        B.SoilContact("clay", fill_mode="invalid")


def test_wp01_swing_priority_routing_row_stochastic():
    for name, mat in SWING_PRIORITY_ROUTING.items():
        assert mat.shape == (4, 2)
        assert np.all(mat >= 0.0)
        np.testing.assert_allclose(mat.sum(axis=1), 1.0, atol=1e-12)


def test_wp09_citation_and_traceability_integrity():
    import re

    trace = (REPO_ROOT / "docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv").read_text()
    bib = (REPO_ROOT / "paper/refs.bib").read_text()
    assert "zenodo.13134110" not in trace
    assert not re.search(r"\.pdf\d+\b", trace)
    assert "anderson_maturation_1975" not in bib
    assert "riedmaier_survey_2020" not in bib
    assert "/home/ahmed/Zotero/" not in bib
