import pytest

from tools.j1_checks import settings


def test_fix2_pressure_pair():
    assert settings() == pytest.approx([275, 269.7])


def test_wedge_equilibrium_with_surcharge():
    from dx300sim.soil import SOILS, fee_force
    from tools.j1_wedge import wedge

    soil = SOILS["clay"]
    r = fee_force(0.23, 50, soil, surcharge_pa=3300)
    force, reaction = wedge(soil, 0.23, 50, r["beta_deg"], 3300)
    assert reaction > 0
    assert force == pytest.approx(r["P"])


def test_energy_gradient_and_mass_transfer():
    import numpy as np

    from dx300sim import flex8dof_dyn as fd
    from tools.j1_checks import setup
    from tools.j1_energy import storage

    p, *_ = setup("24_flex8dof_cycle_fast", 275)
    q = p["q0"]
    zero = np.zeros(4)

    def potential(a):
        return storage(np.r_[a, zero, a, zero], p)

    diff = np.array([(potential(q + d) - potential(q - d)) / 2e-6 for d in np.eye(4) * 1e-6])
    np.testing.assert_allclose(diff, fd.G(q, p["P"]), atol=1e-4)


def test_sand_wrench():
    from tools.j1_sand import wrench

    load = wrench()
    assert load[0, 1] == 0
    assert load[100, 2] == pytest.approx(-1625.31566548 * 9.81 / 1000)
    assert load[100, 1] == load[100, 3] == 0
    assert load[-1, 2] == 0
