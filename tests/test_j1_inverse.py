import numpy as np

from tools.j1_inverse import academic, envelope, inverse, j1, stroke_box


def test_eq13_and_branch():
    m = academic()
    np.testing.assert_allclose(m.closed + m.stroke, [3.46, 3.94, 2.86])
    q = np.deg2rad([40, -120, -10])
    x = m.length(q) - m.closed
    assert np.all((0 <= x) & (x <= m.stroke))
    assert m.cross(q[2]) > 0


def test_folded_ground_and_inverse():
    m = j1()
    bounds = stroke_box(m)
    values, q = envelope(m, bounds)
    np.testing.assert_allclose(
        values, [10.9852, 10.82655, 7.62938, 10.27755, 8.73930, 2.576256], atol=2e-5
    )
    assert np.allclose(m.tip(q[-1]), [values[-1], 0])
    assert any(np.allclose(x, q[-1]) for x in inverse(m, values[-1], 0, q[-1, 2], bounds))
    assert not inverse(m, 0.625, 0, q[-1, 2], bounds)


def test_domain_and_overcentre():
    import pytest

    from dx300sim import flex8dof as F

    p = F.params()
    for deg in np.linspace(*p["q4_lim_deg"], 385):
        x = np.deg2rad(deg)
        np.testing.assert_allclose(F.cyl_tab(2, x, p), F.bucket_cyl(x, p), atol=2e-4)
    p["strict_geometry"] = True
    for deg in [-145, 30, 47]:
        with pytest.raises(ValueError):
            F.cyl_tab(2, np.deg2rad(deg), p)


def test_analytic_ground_solutions():
    for m in [academic(), j1()]:
        box = stroke_box(m)
        values, poses = envelope(m, box)
        np.testing.assert_allclose(
            [m.tip(poses[i]) for i in [1, 5]], [[values[1], 0], [values[5], 0]], atol=1e-9
        )


def test_aligned_pin_geometry():
    from dx300sim import flex8dof_pins as pins
    from dx300sim import flex8dof as F
    from tools.j1_checks import CFG

    p = F.params(bucket_L=CFG.bucket_m)
    a = pins.aligned_pins(p["q0"], p)
    for i, (x, y) in enumerate([("A", "B3"), ("B3", "C4"), ("C4", "D2")]):
        np.testing.assert_allclose(np.linalg.norm(a[y] - a[x]), p["L"][i])
