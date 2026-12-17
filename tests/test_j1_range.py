import numpy as np
import pytest

from dx300sim import flex8dof as F
from tools.j1_range import ground


def test_ground_roots_reconstruct():
    p = F.params()
    q, r = ground(p, [-1, 1], 11)
    assert r.size > 1
    for pose, radius in zip(q, r):
        assert F.tip(np.r_[0, pose], p) == pytest.approx((radius, 0), abs=1e-10)
        assert -1 <= pose[0] <= 1


def test_constrained_minimum_improves_or_matches_grid():
    from tools.j1_range import minimum

    p = F.params()
    pose, radius = minimum(p, [-0.8, 1], 41)
    assert radius <= min(ground(p, [-0.8, 1], 41)[1]) + 1e-8
    assert F.tip(np.r_[0, pose], p) == pytest.approx((radius, 0), abs=1e-8)
