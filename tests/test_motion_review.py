import numpy as np
import pytest

from tools.motion_review import force_kN, score


def test_signed_pressure():
    # Arm head and annulus areas differ.
    values = force_kN(np.array([100, -100, 0]), 1)
    assert values[0] == pytest.approx(1e4 * np.pi * 0.150**2 / 4)
    assert values[1] == pytest.approx(-1e4 * np.pi * (0.150**2 - 0.105**2) / 4)
    assert values[2] == 0


def test_screen():
    f = np.array([-2.0, 0.0, 1.0])
    assert score(f, f, f, f)["passed"]
    assert not score(f, -f, f, f)["passed"]
    assert not score(f, f, f, f + 3)["passed"]
    assert not score(f, f + 0.2, f, f)["passed"]
    with pytest.raises(ValueError):
        score(f, f * np.nan, f, f)


def test_partial_and_duplicate_time_grids_are_rejected(tmp_path):
    from tools.motion_review import compare, load

    path = tmp_path / "partial.csv"
    path.write_text("t,boom_roll\n0,0\n1,0\n")
    with pytest.raises(ValueError, match="coverage"):
        compare("preview", path, tmp_path, offset_s=1)
    path.write_text("t,boom_roll\n0,0\n0,0\n")
    with pytest.raises(ValueError, match="time axis"):
        load(path)
