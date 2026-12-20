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
