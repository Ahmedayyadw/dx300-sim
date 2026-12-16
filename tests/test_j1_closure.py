import numpy as np
import pytest

from tools.j1_closure import matched, metrics


def test_phase_masks_and_velocity_error():
    assert matched(np.array([3.75, 3.8, 9.35, 12.45, 12.5])).tolist() == [
        False,
        True,
        True,
        True,
        False,
    ]
    m = metrics(np.array([0, 3]), np.array([0, -1]))
    assert m["rmse"] == pytest.approx(np.sqrt(8))
    assert m["peak"] == 4 and m["mae"] == 2


def test_display_distances():
    from dx300sim import flex8dof as F
    from tools.j1_checks import CFG
    from tools.j1_movie import aligned

    p = F.params(bucket_L=CFG.bucket_m)
    for q in np.deg2rad([[0, -5, -60, 0], [90, 50, -100, -70]]):
        c = aligned(q, p)
        for j, (a, b, fn) in enumerate(
            [("A2", "B1", F.boom_cyl), ("B2", "C1", F.arm_cyl), ("C2", "E1", F.bucket_cyl)]
        ):
            assert np.linalg.norm(c[a] - c[b]) == pytest.approx(fn(q[j + 1], p)[0], abs=1e-10)
        for j, (a, b) in enumerate([("A", "B3"), ("B3", "C4"), ("C4", "tip")]):
            assert np.linalg.norm(c[a] - c[b]) == pytest.approx(p["L"][j], abs=1e-10)


def test_filter_effect_over_dump():
    from tools.j1_dump import lag

    t = np.arange(0, 2, 0.01)
    mask = t > 1
    assert lag(t, t, t - 0.01, 0.005, mask) < 1e-10
