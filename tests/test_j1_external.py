import numpy as np
import pytest


def test_power_identity_and_units():
    from tools.j1_external import work

    p = {
        "pP": dict(Unit="Pa", Data=np.array([1e7] * 3)),
        "FlowEstimate": dict(Unit="m3/s", Data=np.array([0.001] * 3)),
        "HydraulicPowerEstimate": dict(Unit="W", Data=np.array([1e4] * 3)),
    }
    t = np.array([0, 0.002, 0.004])
    assert work(t, p, 0.002)["hydraulic_kJ"] == pytest.approx(0.04)
    with pytest.raises(ValueError):
        work(t[::-1], p, 0.002)
    p["pP"]["Unit"] = "bar"
    with pytest.raises(ValueError):
        work(t, p, 0.002)
