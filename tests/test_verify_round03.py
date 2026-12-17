"""Independent Scientific Verification Round 3 — adversarial regression suite.

Runs strictly against the isolated verify/round-03 worktree without modifying
the active implementation branch (codex/j1-corrections). Open defects are
encoded as strict xfails so they turn XPASS the moment a fix lands.
"""

import math
from pathlib import Path

import numpy as np
import pytest
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import j1_relief as R
from dx300sim import soil as S
from dx300sim.j1_cycle_env import CycleEnv
from dx300sim.j1_hydraulics import PROVISIONAL_CONFLUENCE, pump_demand
from tools.j1_diesel_baseline import BRACKETS, simulate_shaft
from tools.j1_duty import excess
from tools.j1_protocol import config

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.xfail(strict=True, reason="D1: Radau negative trial pressure crashes j1_relief.chamber even with terminal event")
def test_d1_relief_chamber_radau_cavitation_crash():
    ev = lambda t, y: y[0]
    ev.terminal = True
    ev.direction = -1
    sol = solve_ivp(
        lambda t, y: [R.chamber(y[0], 0.0, 1e-3, 1e-12, 32e6, 1e-9).rate_pa_s],
        (0.0, 0.02),
        [1e6],
        method="Radau",
        events=ev,
        rtol=1e-6,
        atol=1e-6,
    )
    assert sol.status == 1


@pytest.mark.xfail(strict=True, reason="D2: flex8dof.kvec() never recomputes cached k[0] when beta or ig changes")
def test_d2_swing_stiffness_stale_on_beta_and_ig_change():
    p = F.params()
    k0_orig = F.kvec(p["q0"], p)[0, 0]
    p["beta"] = 1.0e9
    k0_beta = F.kvec(p["q0"], p)[0, 0]
    assert k0_beta == pytest.approx(k0_orig * (1.0 / 1.5), rel=1e-9)
    p["ig"] = 133.3771428571
    k0_ig = F.kvec(p["q0"], p)[0, 0]
    expected = k0_orig * (1.0 / 1.5) * (133.3771428571 / (1280.0 / 9.9)) ** 2
    assert k0_ig == pytest.approx(expected, rel=1e-9)


@pytest.mark.xfail(strict=True, reason="D3/NEW-02: soil.fee_force rejects P<0 before adding tangential blade adhesion")
def test_d3_sticky_soft_clay_fee_force_crash():
    sticky = S.Soil("sticky_soft_clay", 1800.0, 10e3, 15.0, 10.0, 10e3)
    res = S.fee_force(0.1, 10.0, sticky)
    assert np.isfinite(res["H"]) and res["H"] >= 0.0


def test_d3_upward_submerged_scoop_fraction_characterized():
    env = CycleEnv(config())
    p0 = F.params(bucket_L=1.802)
    seg = env.ref.segments[0]
    ts = np.arange(seg["t_start"], seg["t_end"], 0.01)
    q0, _ = env.ref(0.0)
    z_surf = B.kin(q0, p0)[0][1]
    sub_total = sub_up = 0
    for t in ts:
        q, qd = env.ref(t)
        tip, _, J = B.kin(q, p0)
        v = J @ qd[1:4]
        if z_surf - tip[1] > 0:
            sub_total += 1
            if v[1] > 0:
                sub_up += 1
    assert sub_total > 0
    assert sub_up / sub_total == pytest.approx(0.93 / 2.03, abs=0.02)
    assert (629.469 - 1467.763) / 1467.763 == pytest.approx(-0.5711, abs=1e-3)


def test_d4_trapezoid_sign_crossing_overestimate():
    tt = np.array([0.0, 0.05])
    pp = np.array([100.0, -100.0])
    trap_pos = trapezoid(np.maximum(pp, 0.0), tt)
    exact_pos = excess(tt, pp, 0.0)
    assert trap_pos == pytest.approx(2.0 * exact_pos, rel=1e-12)
    # Asymmetric crossing: [+30, -90] over 0.04 s -> zero at t = 0.01 s -> exact = 0.5*30*0.01 = 0.15
    t2 = np.array([0.0, 0.04])
    p2 = np.array([30.0, -90.0])
    assert excess(t2, p2, 0.0) == pytest.approx(0.15, rel=1e-12)
    assert trapezoid(np.maximum(p2, 0.0), t2) == pytest.approx(0.60, rel=1e-12)


def test_d5_pump_displacement_volumetric_efficiency_bound():
    q_140 = 2 * 0.140 * 1900.0
    q_131 = 2 * 0.131 * 1900.0
    assert 494.0 / q_140 == pytest.approx(0.9286, abs=1e-3)
    # 99.24% exceeds plausible full-load axial-piston volumetric efficiency -> 131 cc is effective/stroke-limited
    assert 494.0 / q_131 > 0.99


def test_d6_swing_ratio_torque_and_reflected_inertia():
    dm = 194.5e-6 / (2 * math.pi)
    ig_mod = 1280.0 / 9.9
    ig_r10 = 21.968 * 85.0 / 14.0
    assert (ig_r10 / ig_mod - 1.0) == pytest.approx(0.0316, abs=1e-3)
    assert ((ig_r10**2) / (ig_mod**2) - 1.0) == pytest.approx(0.0642, abs=1e-3)
    t_rated = 10363.0 * 9.80665
    t_r10 = dm * ig_r10 * 275.0 * 98066.5
    assert t_rated / t_r10 == pytest.approx(0.9127, abs=1e-3)


def test_d7_dual_bank_asymmetry_detected_under_pooled_limit():
    p = F.params()
    q = p["q0"]
    # High bucket speed + moderate arm speed: pooled <= 494 L/min, yet P2 > 247 L/min under PROVISIONAL_CONFLUENCE.
    w = np.array([0.0, 0.0, -0.10, -0.55])
    tau = np.array([0.0, 0.0, -80000.0, -50000.0])
    d = pump_demand(q, w, tau, p, engine_rpm=1900.0, bank_weights=PROVISIONAL_CONFLUENCE)
    assert d["bank_lpm"].sum() == pytest.approx(d["total_lpm"], rel=1e-12)
    assert d["total_lpm"] <= 494.0
    assert d["bank_lpm"][1] > 247.0


def test_d8_dual_boom_dead_volume_stiffness_inflation():
    p = F.params()
    b, r, s, _ = p["cyl"][0]
    aa = math.pi / 4 * b**2
    ab = aa - math.pi / 4 * r**2
    k0_3 = aa**2 / 0.003 + ab**2 / (ab * s + 0.003)
    k0_6 = aa**2 / 0.006 + ab**2 / (ab * s + 0.006)
    assert k0_3 / k0_6 == pytest.approx(1.9510, abs=1e-3)
    km_3 = aa**2 / (aa * s / 2 + 0.003) + ab**2 / (ab * s / 2 + 0.003)
    km_6 = aa**2 / (aa * s / 2 + 0.006) + ab**2 / (ab * s / 2 + 0.006)
    assert km_3 / km_6 == pytest.approx(1.1447, abs=1e-3)


@pytest.mark.xfail(strict=True, reason="D9: simulate_shaft clamps speed at map boundary without accounting for boundary work")
def test_d9_diesel_speed_boundary_clamp_breaks_energy_balance():
    t = np.linspace(0.0, 2.0, 801)
    res = simulate_shaft(t, np.full_like(t, 400.0), np.full_like(t, 400.0), BRACKETS["conservative"])
    assert res["speed_boundary_hit"]
    assert abs(res["shaft_residual_J"]) < 10.0


def test_d9_diesel_in_bounds_closure_and_monotonicity():
    t = np.linspace(0.0, 2.0, 801)
    r_opt = simulate_shaft(t, np.full_like(t, 50.0), np.full_like(t, 250.0), BRACKETS["optimistic"], payload_kg=600.0)
    r_nom = simulate_shaft(t, np.full_like(t, 50.0), np.full_like(t, 250.0), BRACKETS["nominal"], payload_kg=600.0)
    r_con = simulate_shaft(t, np.full_like(t, 50.0), np.full_like(t, 250.0), BRACKETS["conservative"], payload_kg=600.0)
    for r in (r_opt, r_nom, r_con):
        assert not r["speed_boundary_hit"]
        assert abs(r["shaft_residual_J"]) < 0.01
    assert r_opt["fuel_g"] < r_nom["fuel_g"] < r_con["fuel_g"]


@pytest.mark.xfail(strict=True, reason="D10/NEW-05: traceability CSV has insect-trap DOI & glued URLs; refs.bib has V2X/morphine/Zotero leaks")
def test_d10_reference_integrity_audit():
    trace = (REPO_ROOT / "docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv").read_text()
    bib = (REPO_ROOT / "paper/refs.bib").read_text()
    assert "zenodo.13134110" not in trace
    assert "SP001749.pdf4" not in trace
    assert "SP001749.pdf17" not in trace
    assert "anderson_maturation_1975" not in bib
    assert "/home/ahmed/Zotero/" not in bib
