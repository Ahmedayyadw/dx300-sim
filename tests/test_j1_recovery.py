import pandas as pd
import pytest

from tools.j1_recovery import positions, validate


def test_complete_display_geometry():
    r = pd.read_csv("rl/j1_virtual.csv")
    xyz = positions(r)
    assert xyz.shape == (360, 12, 3)
    validate(r, xyz)
    for i in range(xyz.shape[1]):
        bad = xyz.copy()
        bad[180, i, 2] += 0.001
        with pytest.raises(AssertionError):
            validate(r, bad)


def test_bad_clock():
    r = pd.read_csv("rl/j1_virtual.csv")
    r.loc[20, "t_s"] = r.t_s.iloc[19]
    with pytest.raises(ValueError):
        positions(r)
