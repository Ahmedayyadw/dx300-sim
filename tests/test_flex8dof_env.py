"""FlexBoomEnv: Gymnasium API check, and the economical PD reaches the target through the env."""
import time

import numpy as np
from gymnasium.utils.env_checker import check_env

from dx300sim.flex8dof_env import FlexBoomEnv


def test_gym_api():
    check_env(FlexBoomEnv(), skip_render_check=True)


def test_pd_through_env_reaches_target():
    """The economical PD torque law, sent through the env's action, reaches the target."""
    from dx300sim import flex8dof as F
    from dx300sim import flex8dof_ctrl as C
    env = FlexBoomEnv()
    obs, _ = env.reset(seed=0, options={"start": 0.1, "target": 0.6})
    pd = C.EconomicalPD(env.p)
    t0 = time.perf_counter()
    for _ in range(env.max_steps):
        tau = pd(env.x, env.target, env.p)
        tmin, tmax = F.relief_limits(env.x[:4], env.p)
        u = tau/tmax[1] if tau >= 0 else -tau/tmin[1]
        obs, r, term, trunc, info = env.step(np.array([np.clip(u, -1, 1)], dtype=np.float32))
    print(f"\n200 steps: {time.perf_counter()-t0:.1f} s, final error {np.degrees(obs[2]):.4f} deg")
    assert abs(obs[2])*6.245 < 0.01                 # within 1 cm at the boom tip
    assert trunc


def test_residual_env_api_and_zero_action_is_base_pd():
    from dx300sim.flex8dof_env import FlexBoomResidualEnv
    check_env(FlexBoomResidualEnv(), skip_render_check=True)
    env = FlexBoomResidualEnv()
    obs, _ = env.reset(seed=0, options={"start": 0.1, "target": 0.6})
    for _ in range(env.max_steps):
        obs, r, term, trunc, info = env.step(np.zeros(1, dtype=np.float32))
    assert abs(obs[2])*6.245 < 0.02 and info["u"] == info["u_base"]
