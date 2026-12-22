"""Opt-in fill-terminated dig for the retimed cycle (tools/j1_retime.py)."""

import numpy as np
import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_protocol import config
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle, strict_supply
from tools.j1_screen import NET_KW


def test_default_dig_1_35_strict_reproduces_baseline():
    cfg = retime_config()
    assert cfg.target_payload_kg is None
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    res = simulate_cycle(
        cfg, ref, cartesian=True, supply=strict_supply(eff=0.85, aux_kw=10.0)
    )
    assert res["peak_lpm"] == pytest.approx(476.72, abs=0.005)
    assert res["payload_kg"] == pytest.approx(637.89, abs=0.005)
    assert res["gross_kJ"] == pytest.approx(432.23, abs=0.005)
    assert res["strict_feasible"] is True
    assert res["target_payload_kg"] is None
    assert res["fill_stop_s"] is None


def test_strict_supply_matches_cli_defaults():
    s = strict_supply(eff=0.85, aux_kw=10.0)
    assert s == dict(shaft_kw=NET_KW, efficiency=0.85, auxiliary_kw=10.0, reject_shortfall=True)


def test_stop_segment_keeps_pre_stop_dig_and_anchors_lift_at_reached_state():
    base = CycleEnv(config()).ref
    ref = RetimedReference(base, factor=1.0)
    d0 = ref.segments[0]
    t_stop = d0["t_start"] + 0.5 * d0["T"]
    q_stop = np.array([0.1, 0.2, -0.3, 0.4])
    t_probe = np.linspace(0.0, t_stop - 1e-6, 50)
    before = [ref(t)[0] for t in t_probe]
    old_lift_target = ref.wp[2].copy()
    ref.stop_segment(t_stop, q_stop)
    # Pre-stop reference is untouched.
    for t, q in zip(t_probe, before, strict=True):
        np.testing.assert_allclose(ref(t)[0], q, atol=1e-12)
    # The dig ends at the stop; the lift starts at the reached state and keeps its absolute target.
    assert ref.segments[0]["t_end"] == pytest.approx(t_stop)
    lift = ref.segments[1]
    assert lift["name"] == "lift_swing"
    assert lift["t_start"] == pytest.approx(t_stop)
    np.testing.assert_allclose(ref(t_stop)[0], q_stop, atol=1e-12)
    np.testing.assert_allclose(ref(lift["t_end"])[0], old_lift_target, atol=1e-12)
    # Segments stay contiguous and the total length is updated.
    for a, b in zip(ref.segments[:-1], ref.segments[1:], strict=False):
        assert b["t_start"] == pytest.approx(a["t_end"])
    assert ref.T == pytest.approx(ref.segments[-1]["t_end"])


def test_fill_target_stops_dig_within_2_percent():
    cfg = retime_config()
    base = CycleEnv(cfg).ref
    ref = RetimedReference(base, factor=1.0, segments=("dig",))
    res = simulate_cycle(cfg, ref, cartesian=False, supply=None, target_payload_kg=400.0)
    assert res["target_payload_kg"] == 400.0
    assert res["target_reached"] is True
    assert abs(res["payload_kg"] - 400.0) / 400.0 < 0.02
    assert res["fill_stop_s"] is not None
    assert res["dig_s"] == pytest.approx(res["fill_stop_s"])
    assert res["dig_s"] < base.segments[0]["t_end"] - base.segments[0]["t_start"]
    assert res["cycle_s"] > res["dig_s"]
    assert res["strict_feasible"] is None


def test_fill_default_output_unchanged():
    """Golden values from the pre-ramp code: default stop (no ramp) must not change."""
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = simulate_cycle(cfg, ref, cartesian=False, supply=None, target_payload_kg=400.0)
    assert res["stop_ramp_s"] is None
    assert res["fill_stop_s"] == pytest.approx(1.05, abs=1e-12)
    assert res["payload_kg"] == pytest.approx(406.1662400379281, rel=1e-9)
    assert res["gross_kJ"] == pytest.approx(348.1211737400835, rel=1e-9)
    assert res["negative_kJ"] == pytest.approx(268.96799709134314, rel=1e-9)
    assert res["cycle_s"] == pytest.approx(15.3, abs=1e-9)
    assert res["peak_lpm"] == pytest.approx(805.2052540163465, rel=1e-9)


def test_stop_ramp_velocity_continuous_and_reaches_rest():
    base = CycleEnv(config()).ref
    ref = RetimedReference(base, factor=1.0)
    d0 = ref.segments[0]
    t_stop = d0["t_start"] + 0.5 * d0["T"]
    q_stop, v_stop = ref(t_stop)
    assert np.abs(v_stop).max() > 1e-3  # the dig is still moving at the stop
    lift_target = ref.segments[1]["end_q"].copy()
    ramp_s = 0.6
    ref.stop_segment(t_stop, q_stop, ramp_s=ramp_s)
    eps = 1e-9
    # Position and velocity continuous across the stop.
    np.testing.assert_allclose(ref(t_stop - eps)[0], ref(t_stop + eps)[0], atol=1e-7)
    np.testing.assert_allclose(ref(t_stop - eps)[1], ref(t_stop + eps)[1], atol=1e-6)
    np.testing.assert_allclose(ref(t_stop + eps)[1], v_stop, atol=1e-6)
    # Velocity decays to rest at the ramp end; the lift then starts at rest from the ramp end pose.
    ramp = ref.segments[1]
    assert ramp["name"] == "stop_ramp"
    t_end = t_stop + ramp_s
    np.testing.assert_allclose(ref(t_end - eps)[1], 0.0, atol=1e-3 * np.abs(v_stop).max())
    lift = ref.segments[2]
    assert lift["name"] == "lift_swing"
    assert lift["t_start"] == pytest.approx(t_end)
    np.testing.assert_allclose(ref(t_end + eps)[1], 0.0, atol=1e-6)
    np.testing.assert_allclose(ref(lift["t_end"])[0], lift_target, atol=1e-10)
    for a, b in zip(ref.segments[:-1], ref.segments[1:], strict=False):
        assert b["t_start"] == pytest.approx(a["t_end"])


def test_fill_with_ramp_completes_cycle():
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = simulate_cycle(
        cfg, ref, cartesian=False, supply=None, target_payload_kg=400.0, stop_ramp_s=0.6
    )
    assert res["target_reached"] is True
    assert abs(res["payload_kg"] - 400.0) / 400.0 < 0.02
    assert res["stop_ramp_s"] == 0.6
    assert res["strict_error"] is None
    # Cycle = dig to stop + ramp + the unchanged post-dig durations of the base reference (dt rounding).
    base = CycleEnv(cfg).ref
    post_dig = base.T - base.segments[0]["t_end"]
    assert res["cycle_s"] == pytest.approx(res["fill_stop_s"] + 0.6 + post_dig, abs=0.05)
