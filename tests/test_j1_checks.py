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
