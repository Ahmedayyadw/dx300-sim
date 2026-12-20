"""Opt-in predictive fill stop (fill_stop='predictive'). Default 'boundary' must not change."""

import inspect
import sys

import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools import j1_retime as R

# Recorded on commit 60b07ca (no fill_stop argument in the code): clay, factor 1.35 dig, target 300 kg,
# cartesian, contact_parts 4, no supply.
HEAD_BOUNDARY = dict(
    payload_kg=330.7825088391239,
    fill_stop_s=1.3,
    cycle_s=15.55,
    gross_kJ=335.55245367192396,
    negative_kJ=268.68618929988463,
    loss_kJ=3.874366905067453,
    residual_J=76.70128618049057,
)
TARGET = 300.0


def _case(**kw):
    cfg = R.retime_config()
    cfg.soil = "clay"
    ref = R.RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    return R.simulate_cycle(cfg, ref, cartesian=True, contact_parts=4, target_payload_kg=TARGET, **kw)


def test_boundary_is_the_default_and_unchanged():
    assert inspect.signature(R.simulate_cycle).parameters["fill_stop"].default == "boundary"
    res = _case()
    for key, value in HEAD_BOUNDARY.items():
        assert res[key] == pytest.approx(value, rel=1e-6), key
    assert "fill_stop" not in res  # default output keys unchanged


def test_predictive_stops_within_half_a_substep_of_the_target():
    res = _case(fill_stop="predictive")
    assert res["fill_stop"] == "predictive"
    assert res["target_reached"] is (res["payload_kg"] >= TARGET)
    assert res["predicted_reached"] is (res["payload_kg"] < TARGET)
    # one 12.5 ms sub-step adds < 20 kg on this dig; nearest sub-step leaves at most half of that
    assert abs(res["payload_kg"] - TARGET) < 10.0
    assert res["fill_stop_s"] < HEAD_BOUNDARY["fill_stop_s"]
    n_sub = res["fill_stop_s"] / 0.0125
    assert n_sub == pytest.approx(round(n_sub), abs=1e-6)  # stop lies on the contact sub-step grid


def test_early_predictive_trigger_does_not_claim_the_target():
    # clay fill saturates near 636.6 kg: the prediction crosses 640, the measured payload never does
    cfg = R.retime_config()
    cfg.soil = "clay"
    ref = R.RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = R.simulate_cycle(
        cfg, ref, cartesian=True, contact_parts=4, target_payload_kg=640.0, fill_stop="predictive"
    )
    assert res["fill_stop_s"] is not None
    assert res["payload_kg"] < 640.0
    assert res["target_reached"] is False
    assert res["predicted_reached"] is True


def test_predictive_off_grid_stop_works_with_ramp_and_curl_exit():
    res = _case(fill_stop="predictive", stop_ramp_s=0.3, exit_phase="curl")
    assert res["strict_error"] is None
    assert res["exit_applied"] is True
    assert res["curl_exit_window_s"][0] == pytest.approx(res["fill_stop_s"] + 0.3)
    assert res["payload_kg"] == res["payload_at_exit_kg"]


def test_predictive_rejects_bad_arguments():
    cfg = R.retime_config()
    ref = CycleEnv(cfg).ref
    with pytest.raises(ValueError, match="fill_stop"):
        R.simulate_cycle(cfg, ref, fill_stop="magic", target_payload_kg=TARGET)
    with pytest.raises(ValueError, match="target_payload_kg"):
        R.simulate_cycle(cfg, ref, fill_stop="predictive")


@pytest.mark.parametrize("flag, expected", [([], "boundary"), (["--fill-stop", "predictive"], "predictive")])
def test_cli_passes_fill_stop(monkeypatch, capsys, flag, expected):
    seen = {}
    monkeypatch.setattr(R, "simulate_cycle", lambda cfg, ref, **kw: seen.update(kw) or {})
    monkeypatch.setattr(sys, "argv", ["j1_retime", "--factors", "1.0", "--target-payload-kg", "300", *flag])
    R.main()
    assert seen["fill_stop"] == expected
