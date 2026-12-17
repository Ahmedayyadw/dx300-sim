"""Synthetic maps verify interpolation and mechanics, not machine performance."""

import numpy as np
import pytest

from dx300sim.j1_engine import DieselMap, fuel_rate_kg_s


def fixture(**overrides):
    cfg = dict(
        speed_rad_s=[100, 200],
        max_torque_nm=[800, 600],
        load_fraction=[0.5, 1.0],
        bsfc_g_kwh=[[300, 250], [260, 230]],
        idle_kg_s=[0.001, 0.002],
        source="synthetic unit test",
    )
    return DieselMap(**(cfg | overrides))


def test_brochure_rated_point_only():
    # DX300LCA brochure, engine panel p5. Both ratings use metric horsepower.
    assert fuel_rate_kg_s(200 * 735.49875, 165 / 0.73549875) * 3600 == pytest.approx(33)
    for p, b in [(0, 200), (-1, 200), (1, 0), (1, np.nan)]:
        with pytest.raises(ValueError):
            fuel_rate_kg_s(p, b)


def test_discharge_and_acceleration():
    m = fixture()
    s = m.point(150, 900, 800, 50, 10)
    assert s.torque_nm == 700
    assert s.unserved_nm == 200
    assert s.alpha_rad_s2 == -15
    assert s.brake_w == 105000
    assert s.fuel_kg_s == pytest.approx(fuel_rate_kg_s(s.brake_w, 240))
    assert s.brake_w - s.pump_w - s.aux_w == pytest.approx(10 * 150 * s.alpha_rad_s2)
    assert m.point(100, 400, 300, 0, 10).alpha_rad_s2 == 10


def test_idle_transition_and_bilinear_interpolation():
    m = fixture()
    idle = m.point(150, 0, 0, 0, 10)
    assert idle.fuel_kg_s == pytest.approx(0.0015)
    first = m.point(150, 350, 0, 0, 10)
    mid = m.point(150, 175, 0, 0, 10)
    assert mid.fuel_kg_s == pytest.approx((first.fuel_kg_s + idle.fuel_kg_s) / 2)
    s = m.point(150, 525, 525, 0, 10)
    assert s.fuel_kg_s == pytest.approx(fuel_rate_kg_s(150 * 525, 260))


@pytest.mark.parametrize(
    "bad",
    [
        {"speed_rad_s": [100, 100]},
        {"speed_rad_s": [np.nan, 100]},
        {"load_fraction": [0, 1]},
        {"load_fraction": [0.2, 0.8]},
        {"max_torque_nm": [100, -10]},
        {"idle_kg_s": [0, 0]},
        {"source": " "},
        {"bsfc_g_kwh": [[300], [200]]},
        {"bsfc_g_kwh": [[300, 0], [210, 240]]},
    ],
)
def test_map_validation(bad):
    with pytest.raises(ValueError):
        fixture(**bad)


@pytest.mark.parametrize(
    "args",
    [
        (99, 0, 0, 0, 1),
        (201, 0, 0, 0, 1),
        (100, -1, 0, 0, 1),
        (100, 0, -1, 0, 1),
        (100, 0, 0, -1, 1),
        (100, 0, 0, 0, 0),
        (100, 0, 0, 0, np.inf),
    ],
)
def test_domain(args):
    with pytest.raises(ValueError):
        fixture().point(*args)
