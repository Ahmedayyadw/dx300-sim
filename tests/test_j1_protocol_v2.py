import numpy as np
import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools import j1_protocol as J


def test_observation_and_randomization():
    c = J.config()
    c.initial_boom_span_rad = 0.002
    e = CycleEnv(c)
    a, _ = e.reset(seed=1)
    assert a.shape == (16,) and e.observation_space.contains(a)
    e.payload += 999
    e.x[8:] += 1
    np.testing.assert_array_equal(a, e.obs())
    np.testing.assert_array_equal(a, e.reset(seed=1)[0])
    assert not np.array_equal(a, e.reset(seed=2)[0])


def test_full_hold():
    c = J.config()
    c.full = True
    with pytest.raises(RuntimeError, match="HOLD"):
        J.train(c)


def test_dig_prefix_and_runtime():
    c = J.config()
    env = J.Protocol(c)
    obs, info = env.reset(seed=1)
    assert info["shared_holds"] == 76 and env.decisions == 284
    assert env.trace[-1]["drive_kJ"] > 0
    assert env.scale == 1
    assert env.step([0])[-1]["controlled"]
    model = J.build_sac(c, env)
    assert model.gamma == c.sac.gamma and model.batch_size == c.sac.batch_size
    assert J.runtime(model)["train_freq"] == c.sac.train_freq
    assert model.predict(obs, deterministic=True)[0].shape == (1,)


def test_boundary_restore(tmp_path):
    # Two short blocks with real SAC updates, no simulated digging or production training.
    import torch
    from gymnasium import Env, spaces

    class Tiny(Env):
        observation_space = spaces.Box(-1, 1, (1,), np.float32)
        action_space = spaces.Box(-1, 1, (1,), np.float32)

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            self.reset_rng = self.np_random.bit_generator.state
            return np.array([self.np_random.uniform(-1, 1)], np.float32), {}

        def step(self, action):
            return np.zeros(1, np.float32), -float(action[0] ** 2), True, False, {}

    torch.set_num_threads(1)
    c = J.config()
    c.sac.learning_starts = 0
    c.sac.batch_size = 2
    c.train.buffer_size = 10
    env = Tiny()
    model = J.build_sac(c, env)
    model.learn(2)
    J.save_boundary(tmp_path, model, env, c)
    model.learn(2, reset_num_timesteps=False)
    other = J.restore(tmp_path, Tiny(), c)
    other.learn(2, reset_num_timesteps=False)
    assert model.num_timesteps == other.num_timesteps == 4
    for k, v in model.policy.state_dict().items():
        assert torch.equal(v, other.policy.state_dict()[k]), k
    for k in ("actions", "observations", "rewards"):
        np.testing.assert_array_equal(
            getattr(model.replay_buffer, k), getattr(other.replay_buffer, k)
        )
