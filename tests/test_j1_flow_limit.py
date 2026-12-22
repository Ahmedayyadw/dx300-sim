"""Opt-in flow_prop supply mode: closed-loop proportional speed ceiling (LUDV-like bound)."""

import importlib.util
from pathlib import Path

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import j1_hydraulics as H
from tools.j1_retime import strict_supply

C = np.array([1500.0, 1000.0, 1000.0, 450.0])  # L/min per rad/s


class _Ref:
    def __init__(self, v):
        self.v = np.asarray(v, float)

    def __call__(self, t):
        return np.zeros(4), self.v


def test_no_ceiling_below_the_cap():
    w = H.flow_ceiling(C, np.array([0.05, 0.1, -0.1, 0.2]), np.zeros(4), cap=494.0)
    assert np.all(np.isinf(w))


def test_saturated_speeds_scale_in_proportion_to_reference_speed():
    speed = np.array([0.0, 0.0, -0.4, -0.8])
    v_ref = np.array([0.0, 0.0, -0.25, -0.5])
    w = H.flow_ceiling(C, speed, v_ref, cap=380.0)
    assert (C * np.minimum(np.abs(speed), w)).sum() == pytest.approx(380.0)
    assert w[2] / w[3] == pytest.approx(0.25 / 0.5)


def test_actuator_below_its_share_keeps_its_speed_and_the_rest_gets_the_surplus():
    speed = np.array([0.0, 0.0, -0.05, -1.5])
    v_ref = np.array([0.0, 0.0, -0.25, -0.5])
    w = H.flow_ceiling(C, speed, v_ref, cap=494.0)
    assert w[2] > 0.05
    assert C[3] * w[3] == pytest.approx(494.0 - C[2] * 0.05)


def test_ceilings_never_let_total_flow_exceed_the_cap():
    rng = np.random.default_rng(0)
    for _ in range(2000):
        speed = rng.uniform(-1.0, 1.0, 4) * rng.integers(0, 2, 4)
        v_ref = rng.uniform(-0.5, 0.5, 4) * rng.integers(0, 2, 4)
        served = (C * np.minimum(np.abs(speed), H.flow_ceiling(C, speed, v_ref, cap=494.0))).sum()
        assert served == pytest.approx(min((C * np.abs(speed)).sum(), 494.0))


def test_uncommanded_actuator_is_not_frozen_when_saturated():
    speed = np.array([0.0, 0.05, -0.4, -0.8])
    w = H.flow_ceiling(C, speed, np.array([0.0, 0.0, -0.25, -0.5]), cap=494.0)
    assert 0.0 < w[1] < 0.05


def _plant(mode, thd, v_ref=(0.0, 0.0, -0.25, -0.5)):
    p = F.params()
    supply = dict(strict_supply(eff=0.85, aux_kw=10.0, share=True), shortfall=mode)
    p.update(boom_losses=True, supply=supply, flow_ref=_Ref(v_ref))
    q = p["q0"]
    th = q + np.linalg.solve(F.kvec(q, p), F.fd.G(q, p["P"]))
    return p, np.r_[q, np.zeros(4), th, thd]


def test_plant_below_the_cap_is_identical_to_share_mode():
    thd = [0.0, 0.0, -0.1, -0.2]
    limited, x = _plant("flow_prop", thd)
    share, _ = _plant("share", thd)
    assert np.array_equal(F.dyn(0.0, x, limited), F.dyn(0.0, x, share))
    assert np.array_equal(F.drive_power(0.0, x, limited)[1], F.drive_power(0.0, x, share)[1])


def test_plant_above_the_cap_brakes_the_motors_and_books_the_loss():
    thd = np.array([0.0, 0.0, -0.6, -1.0])
    limited, x = _plant("flow_prop", thd)
    share, _ = _plant("share", thd)
    tl = H.throttle_torque(0.0, x, limited)
    assert tl[2] < 0 and tl[3] < 0  # opposes negative motor speed after tau - tl
    extra = F.dyn(0.0, x, limited)[12:16] - F.dyn(0.0, x, share)[12:16]
    assert extra == pytest.approx(-tl / np.diag(limited["J"]))
    booked = F.drive_power(0.0, x, limited)[1] - F.drive_power(0.0, x, share)[1]
    assert booked == pytest.approx(tl * thd)
    assert np.all(booked >= 0)


def test_flow_prop_without_a_reference_is_an_error():
    p, x = _plant("flow_prop", [0.0, 0.0, -0.1, -0.2])
    del p["flow_ref"]
    with pytest.raises(ValueError, match="flow_ref"):
        F.dyn(0.0, x, p)


def test_shortfall_key_only_when_requested():
    assert "shortfall" not in strict_supply(eff=0.85, aux_kw=10.0)
    assert strict_supply(eff=0.85, aux_kw=10.0, flow_prop=True)["shortfall"] == "flow_prop"


def test_closed_loop_clay_dig_stays_under_the_pump_cap():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_retime import RetimedReference, retime_config, simulate_cycle

    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res, trace = simulate_cycle(
        cfg,
        ref,
        cartesian=True,
        supply=strict_supply(eff=0.85, aux_kw=10.0, flow_prop=True),
        record_trace=True,
    )
    assert res["strict_error"] is None
    assert res["peak_lpm"] <= 494.0
    assert res["feasible"] is True
    assert res["flow_limit"]["throttle_loss_kJ"] > 0
    assert res["loss_kJ"] > res["flow_limit"]["throttle_loss_kJ"]
    assert abs(res["residual_J"]) < 60.0  # unlimited run of this case: -22 J
    assert trace["q"].shape == (len(trace["t_s"]), 4)


def _summarize():
    path = Path(__file__).parents[1] / "runs" / "j1-flowlim-20261220" / "summarize.py"
    if not path.exists():
        pytest.skip("runs/ is gitignored: summarize.py is a local file")
    spec = importlib.util.spec_from_file_location("flowlim_summarize", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_end_pose_lag_is_the_extra_time_to_reach_the_unlimited_end_angle():
    t = np.linspace(0.0, 2.0, 201)
    fast = -np.clip(t, 0.0, 1.0)
    slow = -np.clip(t / 1.25, 0.0, 1.0)
    assert _summarize().end_pose_lag(t, fast, slow, t_move=1.0, t_end=2.0) == pytest.approx(0.25, abs=0.011)
    short = -np.clip(t, 0.0, 0.5)
    assert _summarize().end_pose_lag(t, fast, short, t_move=1.0, t_end=2.0) is None
