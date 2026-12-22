"""Opt-in curl-and-exit phase after the fill stop (exit_phase="curl"). Default path must not change."""

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle

# Same recorded default baseline as tests/test_j1_soil_after_stop.py (clay, dig 1.35, target 300 kg, cartesian).
BASE_PAYLOAD_KG = 321.22809806327916
BASE_GROSS_KJ = 334.2183982834274
CLEARANCE_M = 0.3


def _case(**kw):
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    return simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, **kw)


def test_exit_none_identical_to_recorded_baseline():
    res = _case(exit_phase="none")
    assert res["payload_kg"] == pytest.approx(BASE_PAYLOAD_KG, rel=1e-9)
    assert res["gross_kJ"] == pytest.approx(BASE_GROSS_KJ, rel=1e-9)
    assert "curl_exit_window_s" not in res
    assert "exit_phase" not in res
    assert "curl_exit" not in res["segments"]


def test_exit_none_matches_default_call_exactly():
    default = _case()
    explicit = _case(exit_phase="none", exit_s=1.0, exit_clearance_m=CLEARANCE_M)
    assert default.keys() == explicit.keys()
    for key in default:
        assert default[key] == explicit[key] or (
            isinstance(default[key], float) and np.isnan(default[key]) and np.isnan(explicit[key])
        ), key


def test_curl_inserts_exit_segment_and_lifts_tip_above_clearance():
    res = _case(exit_phase="curl", exit_s=1.0, exit_clearance_m=CLEARANCE_M)
    assert res["exit_phase"] == "curl"
    assert res["exit_s"] == 1.0
    assert "curl_exit" in res["segments"]
    t0, t1 = res["curl_exit_window_s"]
    assert res["exit_s_effective"] >= res["exit_s"] - 1e-12
    assert t1 - t0 == pytest.approx(res["exit_s_effective"], abs=1e-9)
    assert t0 == pytest.approx(res["fill_stop_s"], abs=1e-9)  # no ramp in this case
    assert res["curl_exit_end_tip_z_m"] >= res["z_surf_m"] + CLEARANCE_M - 1e-3
    # Bucket curl pose is reachable under strict geometry.
    p = dict(CycleEnv(retime_config()).base, strict_geometry=True)
    F.kvec(np.radians(res["curl_exit_end_pose_deg"]), p)


def test_curl_is_reported_only_when_requested_and_costs_no_payload():
    res = _case(exit_phase="curl", exit_s=1.0, exit_clearance_m=CLEARANCE_M)
    assert res["strict_error"] is None
    assert res["payload_at_exit_kg"] == pytest.approx(res["payload_kg"], rel=1e-12)
    assert res["curl_exit_peak_lpm"] > 0.0


def test_soil_exit_falls_inside_curl_exit_window():
    res = _case(
        exit_phase="curl", exit_s=1.0, exit_clearance_m=CLEARANCE_M, soil_after_stop=True, contact_parts=4
    )
    assert res["soil_exit_s"] is not None
    t0, t1 = res["curl_exit_window_s"]
    assert t0 - 1e-9 <= res["soil_exit_s"] <= t1 + 1e-9


def test_curl_exit_floor_is_the_fastest_move_and_missing_fill_is_rejected():
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    res = simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, exit_phase="curl", exit_s=0.05)
    # Boom/bucket reference limits set the minimum move time; the requested 0.05 s is only a floor.
    assert res["exit_s"] == 0.05
    assert res["exit_s_effective"] > 2.0
    t0, t1 = res["curl_exit_window_s"]
    assert t1 - t0 == pytest.approx(res["exit_s_effective"], abs=1e-9)
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    with pytest.raises(ValueError):
        simulate_cycle(cfg, ref, cartesian=True, exit_phase="curl")
    with pytest.raises(ValueError):
        simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, exit_phase="lift")
