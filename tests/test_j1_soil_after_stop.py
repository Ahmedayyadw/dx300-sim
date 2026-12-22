"""Opt-in soil contact after the fill stop (soil_after_stop). Default path must not change."""

import numpy as np
import pytest

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle

# Recorded on commit 3ca9719 (flag absent) for: clay, factor 1.35 dig, target 300 kg, cartesian, no supply.
BASE_PAYLOAD_KG = 321.22809806327916
BASE_GROSS_KJ = 334.2183982834274
BASE_FILL_STOP_S = 1.3


def _short_case(**kw):
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    return simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, **kw)


def test_default_flag_off_identical_to_recorded_baseline():
    res = _short_case()
    assert res["payload_kg"] == pytest.approx(BASE_PAYLOAD_KG, rel=1e-9)
    assert res["gross_kJ"] == pytest.approx(BASE_GROSS_KJ, rel=1e-9)
    assert res["fill_stop_s"] == pytest.approx(BASE_FILL_STOP_S)
    assert res["strict_error"] is None
    assert "post_stop_soil_kJ" not in res
    assert "soil_exit_s" not in res


def test_frozen_fill_contact_gives_force_only_while_engaged():
    p = F.params()
    q = p["q0"]
    tip, _, J = B.kin(q, p)
    # Tip moving forward (radius +) so the un-frozen step would collect soil.
    v = np.r_[0, np.linalg.lstsq(J, [1.0, -1e-6], rcond=None)[0]]  # slightly downward: no exit rule
    xv = np.r_[q, v, np.zeros(4), np.zeros(4)]

    soil = B.SoilContact("sand")
    soil.z_surf = tip[1] + 0.05          # tip below the surface
    tau_free = soil.step(xv, v, p, 0.005)
    v_free = soil.V
    assert v_free > 0 and np.any(tau_free != 0)

    frozen = B.SoilContact("sand")
    frozen.z_surf = tip[1] + 0.05
    tau_frozen = frozen.step(xv, v, p, 0.005, freeze_fill=True)
    assert frozen.V == 0.0
    assert np.any(tau_frozen != 0)           # resistance still acts with fill frozen

    above = B.SoilContact("sand")
    above.z_surf = tip[1] - 0.05         # tip above the surface: no contact
    tau_above = above.step(xv, v, p, 0.005, freeze_fill=True)
    assert np.all(tau_above == 0)


def test_soil_after_stop_reports_frozen_fill_and_post_stop_work():
    # contact_parts changes the dig sub-steps too, so compare with a flag-off run at the same parts.
    off = _short_case(contact_parts=4)
    res = _short_case(soil_after_stop=True, contact_parts=4)
    assert res["fill_stop_s"] == pytest.approx(BASE_FILL_STOP_S)
    assert res["soil_exit_s"] is not None
    assert res["soil_exit_s"] > res["fill_stop_s"]
    assert res["post_stop_soil_kJ"] != 0.0
    assert res["post_stop_payload_change_kg"] == pytest.approx(0.0, abs=1e-12)
    assert res["payload_kg"] == pytest.approx(off["payload_kg"], rel=1e-9)


def test_energy_residual_closes_with_soil_after_stop():
    # Same parts on both sides. Post-stop soil work must enter the energy residual.
    # Flag-off residual at parts 4 is a pre-existing quadrature residual (~tens of J), so the
    # flag-on residual must stay in the same order, not be offset by the post-stop soil work.
    off = _short_case(contact_parts=4)
    on = _short_case(soil_after_stop=True, contact_parts=4)
    assert abs(on["residual_J"]) < max(2.0 * abs(off["residual_J"]), 50.0)
