import numpy as np
import pytest

from dx300sim.flex8dof_env import FlexBoomResidualEnv
from tools.j1_residual import Policy


def test_two_steps_against_residual_env():
    env = FlexBoomResidualEnv()
    env.base["relief_cap"] = True
    obs, _ = env.reset(seed=2)
    p = env.p
    action = np.array([-0.15], np.float32)

    def predict(state):
        np.testing.assert_allclose(state, obs)
        return action

    ctrl = Policy(p, predict, seed=2)
    for _ in range(2):
        tau = ctrl(env.x, env.target, p)
        obs, _, _, _, info = env.step(action)
        ctrl.measured(info["tau_cyl"])
        assert tau == pytest.approx(info["tau_cmd"], rel=1e-9)
