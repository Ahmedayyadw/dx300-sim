import numpy as np
import pytest

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from tools.j1_contact_hold import applied, soil_work


def test_moving_tip_work():
    p = F.params()
    a = p["q0"]
    b = a + [0, 0.05, -0.03, 0.09]
    force = np.array([-12000.0, 5000.0])
    p.update(F_tip_ext=force, tau_ext=np.r_[0, B.kin(a, p)[2].T @ force])
    assert applied(a, p, False) is p
    assert not np.allclose(applied(b, p, True)["tau_ext"], p["tau_ext"])
    path = np.linspace(a, b, 101)
    torque = [applied(q, p, True)["tau_ext"] for q in path]
    integral = np.trapezoid(np.asarray(torque) @ (b - a), dx=0.01)
    assert soil_work(a, b, p, True) == pytest.approx(integral, abs=0.001)
    assert soil_work(a, b, p, False) == pytest.approx(p["tau_ext"] @ (b - a))
    assert abs(soil_work(a, b, p, False) - integral) > 1


def test_fixed_controller_horizon():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_contact_hold import dig_steps
    from tools.j1_protocol import config

    env = CycleEnv(config())
    for parts in [1, 2, 4, 8]:
        assert dig_steps(env, parts) == 76 * parts
