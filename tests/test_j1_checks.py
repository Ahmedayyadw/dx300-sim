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


def test_virtual_flow_sign_and_units():
    import numpy as np

    from dx300sim.flex8dof import params
    from tools.j1_report import flow

    p = params()
    for velocity in [1, -1]:
        Q = flow(p, np.full(3, velocity), np.array([1, -1, 1]))
        assert Q[0] == pytest.approx(60000 * np.pi / 4 * p["cyl"][0, 0] ** 2 * velocity)
        assert abs(Q[1]) < 60000 * np.pi / 4 * p["cyl"][1, 0] ** 2


def test_inertia_replay():
    import numpy as np

    from tools.j1_inertia import loads

    a = loads()
    assert a.shape == (1801, 7)
    assert np.isfinite(a).all()
    assert np.all(a[-1, 1:] == 0)
    assert np.max(abs(a[:, 1])) > 0


def test_animation_rotates_about_vertical_axis():
    import numpy as np

    from dx300sim.flex8dof import tip
    from tools.j1_checks import setup
    from tools.j1_movie import positions

    p, *_ = setup("24_flex8dof_cycle_fast", 275)
    q = p["q0"].copy()
    q[0] = np.pi / 2
    r, z = tip(q, p)
    np.testing.assert_allclose(positions(q, p)["tip"], [0, r, z], atol=1e-9)


def test_stroke_inverse_rejects_out_of_range():
    import numpy as np

    from tools.j1_geometry import invert

    np.testing.assert_allclose(invert(lambda x: -2 * x, [0, 1], [-1.5, -0.5]), [0.75, 0.25])
    with pytest.raises(ValueError):
        invert(lambda x: x, [0, 1], [1.2])


def test_dropout_is_isolated_and_flagged():
    import numpy as np

    from tools.j1_channels import dropout, quality

    raw = np.genfromtxt("rl/j1_virtual.csv", names=True, delimiter=",", encoding="utf8", dtype=None)
    altered = dropout(raw, "boom_bar", 3)
    assert np.isfinite(raw["boom_bar"]).all()
    assert quality(raw, 0.05) == []
    assert quality(altered, 0.05) == [(3, "boom_bar")]
    altered["t_s"][3] = altered["t_s"][2]
    with pytest.raises(ValueError):
        quality(altered, 0.05)


def test_recorded_adrc_does_not_replay_observer():
    import numpy as np

    from dx300sim.flex8dof_cycle import CycleADRC
    from tools.j1_checks import setup
    from tools.j1_energy import Recorded

    p, ref, *_ = setup("24_flex8dof_cycle_fast", 275)
    base = CycleADRC(p)
    wrapper = Recorded(base)
    x = np.r_[p["q0"], np.zeros(12)]
    cmd = wrapper.boom(x, *ref(0), p)
    state = base.z.copy()
    assert wrapper.commands == [cmd]
    np.testing.assert_array_equal(state, base.z)


def test_matched_controller_ledger():
    import csv

    def rows(name):
        with open(f"rl/j1_{name}.csv", newline="") as f:
            return list(csv.DictReader(f))

    cases = rows("l26")
    baseline = rows("l25")
    assert len(cases) == 18
    for soil in ("sand", "clay", "gravel"):
        cohort = [r for r in cases if r["soil"] == soil]
        assert len({r["payload_kg"] for r in cohort}) == 1
        for dt in ("5.0", "2.5"):
            group = [r for r in cohort if r["output_ms"] == dt]
            assert sorted(r["controller"] for r in group) == ["adrc", "lqr", "pd"]
            pd = next(r for r in group if r["controller"] == "pd")
            assert {k: pd[k] for k in baseline[0]} in baseline
            for r in group:
                assert r["setting_bar"] == "275"
                assert float(r["error_pct"]) < 1
                assert float(r["over_limit_s"]) == float(r["clipping_s"]) == 0


def test_fluids_shaft_reconstruction():
    import csv

    with open("rl/j1_fluids.csv") as f:
        cycle = next(csv.DictReader(f))
    with open("rl/j1_pump.csv") as f:
        pumps = list(csv.DictReader(f))
    assert len(pumps) == 2
    assert sum(float(p["shaft_kJ"]) for p in pumps) == pytest.approx(float(cycle["shaft_net_kJ"]))
    for p in pumps:
        assert 0 < float(p["exported_pQ_kJ"]) <= float(p["shaft_kJ"])
        assert 0 <= float(p["above_setting_s"]) <= float(cycle["duration_s"])


def test_payload_terms_are_separable():
    import numpy as np

    from tools.j1_inertia import loads

    static = loads("gravity")
    translation = loads("translation")
    full = loads()
    np.testing.assert_array_equal(static[:, 4:], translation[:, 4:])
    np.testing.assert_array_equal(full[:, :4], translation[:, :4])
    assert np.max(abs(full[:, 4:] - translation[:, 4:])) > 0
    assert np.max(abs(translation[:, 1:4] - static[:, 1:4])) > 0
    with pytest.raises(ValueError):
        loads("unknown")


def test_b1_common_stress_selection():
    from tools.j1_b1 import stress_moves

    assert stress_moves() == [60, 70]
