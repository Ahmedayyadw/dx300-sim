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


def test_residual_summary_has_all_paired_stresses():
    import pandas as pd

    rows = pd.read_csv("rl/j1_residual.csv")
    matrix = pd.read_csv("rl/j1_matrix.csv").assign(tare_factor=1.0)
    tare = pd.read_csv("rl/j1_tare.csv")
    key = ["move", "variant", "noise_sd", "lc_factor", "tare_factor"]
    expected = (
        pd.concat([matrix, tare]).query("controller=='pd' and mode=='raw'").set_index(key).index
    )
    assert set(rows.policy_seed) == {0, 1, 2}
    for _, block in rows.groupby("policy_seed"):
        assert block.set_index(key).index.sort_values().equals(expected.sort_values())
        assert np.isfinite(block.drop(columns="settled_s").select_dtypes("number")).all().all()


def test_terminal_offset_decomposition():
    from tools.j1_offset import terminal

    env = FlexBoomResidualEnv()
    env.reset(seed=2)
    p = env.p
    tau = env.pd_base(env.x, env.target, p)
    values = terminal(env.x, env.target, p, env.pd_base.m_hat, tau)
    assert values["residual_kNm"] == pytest.approx(0, abs=1e-10)
