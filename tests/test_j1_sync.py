import numpy as np
import pytest

from tools.j1_sync import command, comparison


def test_spline_preserves_knots():
    t = np.arange(8) * 0.01
    x = t**3
    for dense in [True, False]:
        u, v = command(t, x, dense)
        np.testing.assert_allclose(np.interp(t, u, v), x, atol=1e-15)
    with pytest.raises(ValueError):
        command(t[::-1], x, True)


def test_pilot_eligibility():
    rows = comparison()
    assert rows.eligible.tolist() == [True, False, False, True]
    assert rows.violation_holds.sum() == 0


def test_assembly_and_pressure_round_trip():
    from tools.j1_sync import check_commands
    from tools.motion_review import load

    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    check_commands(py)
    py["bucket_ext_mm"][200] += 0.01
    with pytest.raises(AssertionError):
        check_commands(py)


def test_solver_pair_requires_identical_rows():
    import pandas as pd

    from tools.j1_refinement import delta

    data = pd.read_csv("rl/j1_interpolation.csv")
    case = data[(data.stage_ms == 2.5) & (data.spacing_ms == 1)]
    assert delta(case, case.iloc[::-1]).filter(like="change_").eq(0).all().all()
    with pytest.raises(ValueError):
        delta(case, case.iloc[1:])
