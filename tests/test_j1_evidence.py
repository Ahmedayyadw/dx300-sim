import numpy as np
import pytest

from dx300sim import flex8dof as F
from tools.j1_evidence import allocate, branch, pressure_errors


def test_connected_limits():
    p = F.params()
    v = branch(p)
    assert v["q3_lim_deg"][0] > -131 and v["q4_lim_deg"][0] > -78
    assert p["q4_lim_deg"] == (-145, 47)
    for i, fun in enumerate((F.arm_cyl, F.bucket_cyl), 3):
        x = np.deg2rad(np.linspace(*v[f"q{i}_lim_deg"], 501))
        length, lever = np.array([fun(q, p) for q in x]).T
        stroke = length - v["pins_ab"][f"L{i}_closed"]
        assert stroke[0] == pytest.approx(p["cyl"][i - 2, 2])
        assert np.min(stroke) > 0 and np.max(lever) < 1e-7
    assert abs(lever[-1]) < 1e-7


def test_shared_power_without_regeneration():
    q = np.array([[266, 266], [240, 120], [100, 240]], float)
    p = np.array([[0, 0], [300, 200], [-1, 300]], float)
    flows = allocate(q, p, 247, 100)
    np.testing.assert_allclose(flows[0], 247)
    np.testing.assert_allclose(flows[1], [150, 75])
    np.testing.assert_allclose(flows[2, 1], 200)
    assert np.all((flows * np.maximum(p, 0)).sum(axis=1) / 600 <= 100 + 1e-10)


def test_pressure_decimation():
    t = np.arange(21) * 0.001
    assert pressure_errors(t, 1 + t, 10)["rmse_bar"] < 1e-10
    with pytest.raises(ValueError):
        pressure_errors(t[:-1], t[:-1], 10)


def test_v3_geometry():
    from tools.j1_evidence import cad

    result = cad()
    # Recompute archived MATLAB cross-check from the unrounded v3 sheet.
    import pandas as pd

    reference = pd.read_csv("rl/j1_v3.csv")
    np.testing.assert_allclose(result, reference.command_rms_mm, atol=1e-8, rtol=0)
