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
