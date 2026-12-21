"""controller=, --handover bumpless, --fill-stop predictive, --retime-segments and --supply-mode flow_prop
together on a short case (dig and lift_swing only)."""

import numpy as np
import pytest

import tools.j1_retime as R
from dx300sim import j1_controllers as J


def test_all_options_run_together_with_continuous_torque_at_each_switch(monkeypatch):
    cfg = R.retime_config()
    env = R.CycleEnv(cfg)
    ref = R.RetimedReference(env.ref, factor=1.35, segments=("dig", "lift_swing"))
    ref.segments = ref.segments[:2]
    ref.T = ref.segments[-1]["t_end"]

    seen, at = [], {}
    pump, stop = R.pump_demand, R.RetimedReference.stop_segment

    def spy_pump(q, speed, torque, p, *a):
        seen.append(np.array(torque, float))
        return pump(q, speed, torque, p, *a)

    def spy_stop(self, t_stop, *a, **k):
        at["sample"], at["t"] = len(seen), t_stop
        return stop(self, t_stop, *a, **k)

    monkeypatch.setattr(R, "pump_demand", spy_pump)
    monkeypatch.setattr(R.RetimedReference, "stop_segment", spy_stop)
    res = R.simulate_cycle(
        cfg,
        ref,
        cartesian=True,
        contact_parts=4,
        supply=R.strict_supply(0.85, 10.0, flow_prop=True),
        target_payload_kg=300.0,
        fill_stop="predictive",
        handover="bumpless",
        controller=J.Controller("pd", J.load_gains(), env.base, env.dt),
    )
    assert res["strict_error"] is None
    assert res["target_payload_kg"] == 300.0 and res["fill_stop"] == "predictive"
    assert "flow_limit" in res
    assert abs(at["t"] / env.dt - round(at["t"] / env.dt)) > 0.1  # stop inside a control step

    # two switches: at the stop (the reference jumps) and where the controller takes over, a control tick
    first, takeover = res["handover_switches"]
    assert first["t_s"] == pytest.approx(at["t"])
    assert takeover["t_s"] == pytest.approx(np.ceil(at["t"] / env.dt - 1e-9) * env.dt)
    # sub-step edges hold the same state twice, so a torque difference there is a step of the command
    samples = 6  # per contact sub-step: 12.5 ms at 2.5 ms, both ends
    n_rest = round((takeover["t_s"] - first["t_s"]) / (env.dt / 4))
    for i in (at["sample"], at["sample"] + samples * n_rest):
        assert np.abs(seen[i][:3] - seen[i - 1][:3]).max() < 500.0, i


def test_all_options_with_post_stop_rhs_and_soil_after_stop(monkeypatch):
    """The frozen freeze2 flag set on a short case: rhs soil force after the stop, curl exit, bumpless,
    predictive stop, flow_prop and a controller together, with the Simscape trace recorded."""
    cfg = R.retime_config()
    env = R.CycleEnv(cfg)
    ref = R.RetimedReference(env.ref, factor=1.35, segments=("dig", "lift_swing"))
    ref.segments = ref.segments[:2]
    ref.T = ref.segments[-1]["t_end"]

    seen, at = [], {}
    pump, stop = R.pump_demand, R.RetimedReference.stop_segment

    def spy_pump(q, speed, torque, p, *a):
        seen.append(np.array(torque, float))
        return pump(q, speed, torque, p, *a)

    def spy_stop(self, t_stop, *a, **k):
        at["sample"], at["t"] = len(seen), t_stop
        out = stop(self, t_stop, *a, **k)
        at["after"] = len(seen)  # exit_s="auto" calls pump_demand ~400 times inside stop_segment: skip those
        return out

    monkeypatch.setattr(R, "pump_demand", spy_pump)
    monkeypatch.setattr(R.RetimedReference, "stop_segment", spy_stop)
    res, trace = R.simulate_cycle(
        cfg,
        ref,
        cartesian=True,
        contact_parts=4,
        supply=R.strict_supply(0.85, 10.0, flow_prop=True),
        target_payload_kg=300.0,
        fill_stop="predictive",
        handover="bumpless",
        soil_after_stop=True,
        post_stop_mode="rhs",
        exit_phase="curl",
        exit_s="auto",
        controller=J.Controller("pd", J.load_gains(), env.base, env.dt),
        record_trace=True,
    )
    assert res["strict_error"] is None
    assert res["post_stop_mode"] == "rhs" and res["post_stop_veps"] == pytest.approx(0.05)
    assert res["surface_crossings"] is not None and res["post_stop_soil_kJ"] < 0.0  # dissipative after the stop
    assert res["exit_applied"] is True and res["fill_stop"] == "predictive"
    assert abs(at["t"] / env.dt - round(at["t"] / env.dt)) > 0.1  # stop inside a control step
    first, takeover = res["handover_switches"]
    assert first["t_s"] == pytest.approx(at["t"])
    samples = 6
    n_rest = round((takeover["t_s"] - first["t_s"]) / (env.dt / 4))
    last_before = at["sample"] - 1
    for i, j in ((at["after"], last_before), (at["after"] + samples * n_rest,) * 2):
        j = j if j == last_before else i - 1
        assert np.abs(seen[i][:3] - seen[j][:3]).max() < 500.0, i
    # the soil force reaches the trace after the stop too, inside the ODE (rhs)
    sim = trace["simscape"]
    after = np.asarray(sim["t_s"]) > at["t"]
    assert np.any(np.hypot(np.asarray(sim["soil_Fr_N"])[after], np.asarray(sim["soil_Fz_N"])[after]) > 0.0)
    assert {"curl_exit"} <= set(sim["segment"])
