import numpy as np
import pytest

from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from tools.j1_link import estimate, feedback, sense


def test_static_mass_and_no_actuator_loss_subtraction():
    p = C.setup(500, boom_losses=True)
    q = p["q0"]
    x = np.tile(np.r_[q, np.zeros(12)], (2, 1))
    torque = np.full(2, D.G(q, p["P"])[1])
    assert estimate(x, [0, 0.05], torque, p) == pytest.approx(500)
    x[:, 13] = 1
    assert estimate(x, [0, 0.05], torque, p) == pytest.approx(500)


def test_coupled_impulse():
    p = C.setup(875)
    q = p["q0"]
    v = np.array([0.1, 0.2, -0.5, 0.6])
    x = np.array([np.r_[q, -v, np.zeros(8)], np.r_[q, v, np.zeros(8)]])
    torque = (D.M(q, p["P"]) @ (2 * v / 0.05) + D.G(q, p["P"]) + D.h(q, v, p["P"]))[1]
    assert estimate(x, [0, 0.05], [torque, torque], p) == pytest.approx(875)


def test_saturation_separates_command_and_measurement():
    p = C.setup()
    p["relief_cap"] = True
    q = p["q0"]
    x = np.r_[q, np.zeros(4), q + 1, np.zeros(4)]
    raw, link, applied = sense(x, -1e9, p)
    assert raw > link > 0 > applied
    assert feedback(0.4, 10, 8, 20) == pytest.approx(0.3)
    assert feedback(0.4, 10, 10, 20) == pytest.approx(0.4)


def test_weighted_fit_has_no_update_for_zero_leverage():
    from tools.j1_link import fit

    assert fit(100, 4, 0, 99, 0.2) == pytest.approx((100, 3.2))
    assert fit(100, 4, 2, 400, 0.2) == pytest.approx((120, 4))


def test_lift_segment_excludes_mass_switch():
    from tools.j1_attached import window
    from tools.motion_review import load

    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    times = py["t"][window(py["t"])]
    assert np.all(np.diff(times) > 0)
    assert times[0] == 3.8 and len(times) == 555
    assert times[-1] < 9.35


def test_work_channels_separate_simultaneous_axes():
    from tools.j1_energy_movie import ledger

    x = ledger(np.array([0.0, 1.0, 2.0]), np.array([[3.0, -2.0], [3.0, -2.0], [3.0, -2.0]]))
    np.testing.assert_allclose(x[-1], [6.0, 4.0, 4.0])


def test_sustained_band_and_late_exit():
    from tools.j1_matrix import settled

    assert settled(np.array([1.0, 0.0, 1.0, 0.0]), 0.1, 0.05) == pytest.approx(0.15)
    assert np.isnan(settled(np.array([1.0, 0.0, 1.0]), 0.1, 0.05))


def test_newton_euler_about_boom_pivot():
    from tools.j1_moment import impulse

    p = C.setup(510)
    t = np.array([0.0, 0.02, 0.05])
    x = np.random.default_rng(0).normal(size=(3, 16))
    v = x[:, 4:8]
    m = np.array([D.M(q, p["P"])[1] for q in x[:, :4]])
    bias = np.array([(D.h(q, w, p["P"]) + D.G(q, p["P"]))[1] for q, w in zip(x[:, :4], v)])
    expected = np.sum((m[1:] + m[:-1]) * np.diff(v, axis=0) / 2) + np.trapezoid(bias, t)
    assert impulse(x, t, p, 510) == pytest.approx(expected, rel=1e-11)


def test_matrix_pairing_and_control_replay():
    import csv

    with open("rl/j1_matrix.csv") as f:
        records = list(csv.DictReader(f))
    keys = ["controller", "move", "mode", "variant", "noise_sd", "lc_factor"]
    assert len(records) == len({tuple(r[k] for k in keys) for r in records}) == 84
    for row in records:
        assert all(
            np.isfinite(float(row[k]))
            for k in ["tip_error_cm", "absolute_boom_work_kJ", "rms_estimate_error_kg"]
        )
        if row["mode"] == "raw" and float(row["noise_sd"]) == 0 and float(row["lc_factor"]) == 1:
            assert abs(float(row["delta_historical_kJ"])) < 1e-6
            assert abs(float(row["delta_historical_cm"])) < 1e-6


def test_bucket_tare_and_payload_are_indistinguishable():
    from tools.j1_matrix import tare_plant

    p = C.setup(500)
    shifted = tare_plant(p, 500, 1.2)
    equivalent = C.setup(500 + 0.2 * C.setup()["m"][2])
    np.testing.assert_allclose(shifted["P"], equivalent["P"])
    assert p["m"][2] != shifted["m"][2]
