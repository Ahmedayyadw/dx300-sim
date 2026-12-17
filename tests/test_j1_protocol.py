import numpy as np
import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_protocol import config, plateau, score


def test_protocol_units():
    c = config()
    assert score(c, c.angle_rad, c.drive_kJ / c.holds) == pytest.approx(-2)
    assert score(c, 0, 0) == 0
    assert not plateau(c, [(1, True)] * 4)
    assert plateau(c, [(1, True)] * 5)
    assert not plateau(c, [(1, True)] * 4 + [(1, False)])
    assert not plateau(c, [(1, True)] * 4 + [(1.04, True)])
    env = CycleEnv(c)
    env.reset(seed=c.seed)
    obs, _, _, _, info = env.step(np.zeros(1))
    assert np.isfinite(obs).all() and 0 < info["pressure_ratio"] < 1
