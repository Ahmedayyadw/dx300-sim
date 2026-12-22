"""Opt-in exit_s="auto": curl_exit duration bounded by the pump flow of the reference motion."""

import numpy as np
import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import (
    RetimedReference,
    auto_exit_s,
    reference_peak_lpm,
    retime_config,
    simulate_cycle,
)


def _move():
    env = CycleEnv(retime_config())
    q0 = np.radians([0.0, 0.0, -70.0, -20.0])
    d = np.radians([0.0, 10.0, 0.0, -55.0])
    return env.base, q0, d, env.ref.vmax, env.ref.amax


def test_auto_duration_is_fastest_move_when_flow_allows():
    p, q0, d, vmax, amax = _move()
    T, peak = auto_exit_s(q0, d, vmax, amax, p, limit_lpm=1e6)
    assert peak == pytest.approx(reference_peak_lpm(q0, d, vmax, amax, T, p))
    assert T == pytest.approx(auto_exit_s(q0, d, vmax, amax, p, limit_lpm=2e6)[0])


def test_auto_duration_stretches_until_reference_flow_is_under_the_limit():
    p, q0, d, vmax, amax = _move()
    T_fast, peak_fast = auto_exit_s(q0, d, vmax, amax, p, limit_lpm=1e6)
    limit = 0.5 * peak_fast
    T, peak = auto_exit_s(q0, d, vmax, amax, p, limit_lpm=limit)
    assert T > T_fast
    assert 0.99 * limit <= peak <= limit


def test_auto_exit_in_a_short_cycle_keeps_predicted_peak_under_cap():
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    res = simulate_cycle(
        cfg, ref, cartesian=True, target_payload_kg=300.0,
        exit_phase="curl", exit_s="auto", exit_margin=0.02,
    )
    assert res["exit_s"] == "auto"
    assert res["exit_flow_limit_lpm"] == pytest.approx(0.98 * 494.0, rel=1e-3)
    assert 0.0 < res["exit_ref_peak_lpm"] <= res["exit_flow_limit_lpm"]
    t0, t1 = res["curl_exit_window_s"]
    assert t1 - t0 == pytest.approx(res["exit_s_effective"], abs=1e-9)


@pytest.mark.parametrize("margin", [-0.1, 1.0, float("nan")])
def test_bad_margin_is_rejected(margin):
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    with pytest.raises(ValueError, match="exit_margin"):
        simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, exit_margin=margin)
