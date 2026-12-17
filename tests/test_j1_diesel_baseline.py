import math

import numpy as np
import pytest

from tools.j1_diesel_baseline import (
    BRACKETS,
    PEAK_TORQUE_NM,
    PEAK_TORQUE_RPM,
    RATED_BSFC_G_KWH,
    RATED_POWER_W,
    RATED_RAD_S,
    RATED_TORQUE_NM,
    SURROGATE_SOURCE,
    build_surrogate_map,
    simulate_shaft,
)


def test_surrogate_map_anchors_brochure_points():
    emap = build_surrogate_map()
    assert "NOT AN OEM MAP" in emap.source
    assert emap.source == SURROGATE_SOURCE
    # Rated point: 147 kW @ 1900 rpm, 165 g/(PS·h) = 224.3376 g/kWh
    pt = emap.point(RATED_RAD_S, RATED_TORQUE_NM * 2, RATED_TORQUE_NM, 0.0, 2.5)
    assert pt.torque_nm == pytest.approx(RATED_TORQUE_NM, rel=1e-6)
    assert pt.brake_w == pytest.approx(RATED_POWER_W, rel=1e-6)
    bsfc = pt.fuel_kg_s * 3.6e9 / pt.brake_w
    assert bsfc == pytest.approx(RATED_BSFC_G_KWH, rel=1e-4)
    # Peak torque point: 86 kgf·m = 843.3719 N·m @ 1300 rpm
    w_peak = PEAK_TORQUE_RPM * math.pi / 30.0
    pt_peak = emap.point(w_peak, 2000.0, 0.0, 0.0, 2.5)
    assert pt_peak.torque_nm == pytest.approx(PEAK_TORQUE_NM, rel=1e-6)


def test_shaft_energy_balance_and_droop():
    t = np.linspace(0.0, 4.0, 1601)
    # Include duplicate boundary timestamp to mimic hold edges.
    t = np.insert(t, 400, t[400])
    hyd = np.where((t >= 1.0) & (t <= 2.5), 95.0, 15.0)
    q = np.where((t >= 1.0) & (t <= 2.5), 380.0, 100.0)
    res = simulate_shaft(t, hyd, q, BRACKETS["nominal"], payload_kg=630.0)
    assert abs(res["shaft_residual_J"]) < 1.0  # < 1 J out of ~300 kJ
    assert res["max_droop_rpm"] > 0.5
    assert not res["speed_boundary_hit"]
    assert res["fuel_g"] > 0.0
    assert res["pump_loss_kJ"] == pytest.approx(res["pump_shaft_kJ"] - res["hyd_kJ"], abs=1e-6)
    # Actual displacement at drooping speed exceeds nominal 1900 rpm value.
    assert res["max_disp_per_pump_cc_rev"] > 380.0 * 1000.0 / 1900.0 / 2.0


def test_idle_and_bracket_monotonicity():
    t = np.linspace(0.0, 2.0, 401)
    hyd_idle = np.zeros_like(t)
    q_idle = np.zeros_like(t)
    r_idle = simulate_shaft(t, hyd_idle, q_idle, BRACKETS["optimistic"])
    assert r_idle["fuel_g"] > 0.0
    assert r_idle["hyd_kJ"] == 0.0
    assert abs(r_idle["shaft_residual_J"]) < 1e-3

    hyd = np.full_like(t, 60.0)
    q = np.full_like(t, 300.0)
    opt = simulate_shaft(t, hyd, q, BRACKETS["optimistic"], payload_kg=600.0)
    nom = simulate_shaft(t, hyd, q, BRACKETS["nominal"], payload_kg=600.0)
    con = simulate_shaft(t, hyd, q, BRACKETS["conservative"], payload_kg=600.0)
    assert opt["fuel_g"] < nom["fuel_g"] < con["fuel_g"]
