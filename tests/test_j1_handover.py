"""Opt-in handover="bumpless": boom torque stays continuous when the boom control law switches."""

import numpy as np
import pytest

import tools.j1_retime as R

# Recorded default baseline, same case as tests/test_j1_curl_exit.py (clay, dig 1.35, target 300 kg).
BASE_PAYLOAD_KG = 321.22809806327916
BASE_GROSS_KJ = 334.2183982834274


class _Stop(Exception):
    pass


def _case(monkeypatch=None, **kw):
    cfg = R.retime_config()
    ref = R.RetimedReference(R.CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    return R.simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, **kw)


def _boom_torque_at_switch(monkeypatch, switched=None, **kw):
    """Applied boom torque [Nm] on the last dig sample and the first sample after the fill stop.

    Stops the run just after the switch so the test does not simulate the whole cycle."""
    seen = []
    switched = {} if switched is None else switched
    orig_pd, orig_stop = R.pump_demand, R.RetimedReference.stop_segment

    def pump(q, speed, torque, p, *a):
        seen.append(float(torque[1]))
        if "at" in switched and len(seen) > switched["at"]:
            raise _Stop
        return orig_pd(q, speed, torque, p, *a)

    def stop(self, *a, **k):
        switched["at"] = len(seen)
        switched["t_stop"] = a[0]
        return orig_stop(self, *a, **k)

    monkeypatch.setattr(R, "pump_demand", pump)
    monkeypatch.setattr(R.RetimedReference, "stop_segment", stop)
    with pytest.raises(_Stop):
        _case(**kw)
    i = switched["at"]
    return seen[i - 1], seen[i]


def test_default_handover_steps_the_boom_torque(monkeypatch):
    before, after = _boom_torque_at_switch(monkeypatch)
    assert abs(after - before) > 20e3


def test_bumpless_torque_is_continuous_at_the_switch(monkeypatch):
    before, after = _boom_torque_at_switch(monkeypatch, handover="bumpless")
    assert after == pytest.approx(before, abs=500.0)


def test_bumpless_torque_is_continuous_at_a_mid_step_predictive_stop(monkeypatch):
    switched = {}
    before, after = _boom_torque_at_switch(
        monkeypatch, switched, handover="bumpless", fill_stop="predictive", contact_parts=4
    )
    dt = R.CycleEnv(R.retime_config()).dt
    assert abs(switched["t_stop"] / dt - round(switched["t_stop"] / dt)) > 0.1  # inside a control step
    assert after == pytest.approx(before, abs=500.0)


def test_default_handover_is_unchanged():
    res = _case(handover="step")
    assert res["payload_kg"] == pytest.approx(BASE_PAYLOAD_KG, rel=1e-9)
    assert res["gross_kJ"] == pytest.approx(BASE_GROSS_KJ, rel=1e-9)
    assert "handover" not in res


def test_bumpless_run_completes_and_reports_the_switch():
    res = _case(handover="bumpless", handover_s=0.2)
    assert res["strict_error"] is None
    assert res["handover"] == "bumpless"
    assert res["handover_s"] == 0.2
    (switch,) = res["handover_switches"]
    assert switch["t_s"] == pytest.approx(res["fill_stop_s"])
    assert np.isfinite([switch["from_Nm"], switch["to_Nm"]]).all()


@pytest.mark.parametrize(
    "kw", [dict(handover="soft"), dict(handover="bumpless", handover_s=0.0), dict(handover_s=float("nan"))]
)
def test_bad_handover_arguments_are_rejected(kw):
    with pytest.raises(ValueError, match="handover"):
        _case(**kw)


@pytest.mark.parametrize("external", [False, True])
def test_bumpless_raw_commands_at_predictive_stop(monkeypatch, external):
    """Compare both sides at the identical state before relief and supply clipping."""
    cfg = R.retime_config()
    env = R.CycleEnv(cfg)
    ref = R.RetimedReference(env.ref, factor=1.35, segments=("dig", "lift_swing"))
    ctrl = R.J1C.Controller("pd", R.J1C.load_gains(), env.base, env.dt) if external else None
    boundary = {}
    stop = R.RetimedReference.stop_segment
    power = R.F.drive_power

    def remember_stop(self, t_stop, *args, **kwargs):
        boundary["time"] = t_stop
        return stop(self, t_stop, *args, **kwargs)

    def observe(t, x, p):
        raw = p["tau_fn"](t, x, p)
        if "time" in boundary:
            assert t == boundary["time"] == boundary["before_t"]
            assert abs(t / env.dt - round(t / env.dt)) > 0.1
            np.testing.assert_array_equal(x, boundary["state"])
            np.testing.assert_allclose(raw, boundary["raw"], atol=1e-6, rtol=0)
            raise _Stop
        boundary.update(before_t=t, state=x.copy(), raw=raw.copy())
        return power(t, x, p)

    monkeypatch.setattr(R.RetimedReference, "stop_segment", remember_stop)
    monkeypatch.setattr(R.F, "drive_power", observe)
    with pytest.raises(_Stop):
        R.simulate_cycle(
            cfg,
            ref,
            cartesian=True,
            contact_parts=4,
            target_payload_kg=300.0,
            fill_stop="predictive",
            handover="bumpless",
            controller=ctrl,
        )
