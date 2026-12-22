"""SoilContact.fee_linear: the FEE table linear in rake angle, used on the post-stop rhs path only."""

import math

import numpy as np
import pytest

from dx300sim import bucket_soil as B
from tools import j1_retime as R
from tests.test_j1_post_stop_rhs import _soil, _state


@pytest.fixture(scope="module")
def clay():
    return B.SoilContact("clay")


def test_fee_linear_equals_fee_on_the_table_rows(clay):
    for alpha in (10.0, 11.0, 37.0, 89.0, 90.0):
        for d in (0.05, 0.3, 0.77, 1.0):
            assert clay.fee_linear(d, alpha) == pytest.approx(clay.fee(d, alpha), rel=1e-12)
    # beyond the table depth both fall back to the full FEE solution
    assert clay.fee_linear(1.2, 45.0) == pytest.approx(clay.fee(1.2, 45.0), rel=1e-12)


def test_fee_linear_is_continuous_across_the_row_boundary(clay):
    """fee() jumps at alpha = 10.5 deg (11.4 -> 12.8 kN at d = 0.3 m, the clay post-stop stall of
    20 Dec 2026); fee_linear changes by only the slope times the step."""
    d, eps = 0.3, 1e-6
    assert abs(clay.fee(d, 10.5 + eps) - clay.fee(d, 10.5 - eps)) > 1e3  # the step of the nearest row
    assert abs(clay.fee_linear(d, 10.5 + eps) - clay.fee_linear(d, 10.5 - eps)) < 1.0
    alphas = np.linspace(10.0, 90.0, 8001)  # 0.01 deg
    values = np.array([clay.fee_linear(d, a) for a in alphas])
    assert np.abs(np.diff(values)).max() < 0.02 * np.abs(values).max()
    with pytest.raises(ValueError):
        clay.fee_linear(d, 9.0)


def test_post_stop_substep_at_the_row_boundary_finishes_under_an_eval_cap():
    """A buried clay tip moving slowly (below v_eps) with rake 10.5 deg: the rhs sub-step must finish
    within a bounded number of force evaluations (the stalled case took 339 376)."""
    p, x, tip = _state([-0.01, -0.02])
    _, piv, _ = B.kin(x[:4], p)
    bl = (piv - tip) / np.linalg.norm(piv - tip)
    a = math.radians(10.5)
    rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    p, x, tip = _state(-(rot @ bl) * 0.02)
    soil = _soil(tip[1] + 0.3)
    calls = [0]
    inner = soil.resist_smooth

    def counted(y, pp, v_eps):
        calls[0] += 1
        assert calls[0] <= 5000, "post-stop sub-step stalls"
        return inner(y, pp, v_eps)

    soil.resist_smooth = counted
    grid = np.linspace(0.0, 0.0125, 6)
    sol, work, _ = R.solve_post_stop(soil, p, x, grid, 0.05, "Radau", 1e-6, 1e-8)
    assert sol.success and work < 0.0
