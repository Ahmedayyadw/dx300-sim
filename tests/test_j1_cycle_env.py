import numpy as np
import pytest
from omegaconf import OmegaConf

from dx300sim.j1_cycle_env import CycleEnv


def test_shared_dig_reset_and_bad_actions():
    env = CycleEnv(OmegaConf.load("configs/27_j1_cycle.yaml"))
    a, _ = env.reset(seed=0)
    x, *_, info = env.step([1])
    assert info["phase"] == "dig" and not info["controlled"]
    np.testing.assert_array_equal(env.reset(seed=0)[0], a)
    np.testing.assert_array_equal(env.step([-1])[0], x)
    for bad in ([np.nan], [2], [0, 0]):
        with pytest.raises(ValueError):
            env.step(bad)


def test_signed_residual_bounds():
    from dx300sim.j1_cycle_env import residual

    assert residual(4, 0, -10, 20) == 4
    assert residual(4, -1, -10, 20) == -10
    assert residual(-4, 1, -10, 20) == 20
