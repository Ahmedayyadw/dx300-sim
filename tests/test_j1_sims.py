"""Trace -> Simscape inputs -> joint-torque comparison, checked against the old sand cycle."""

import numpy as np
import pandas as pd
import pytest

from tools import j1_sims as S


@pytest.fixture(scope="module")
def trace():
    return S.legacy_trace()


def test_trace_round_trip_and_validation(trace, tmp_path):
    path = tmp_path / "trace.csv"
    trace.to_csv(path, index=False, float_format="%.17g")
    back = S.read_trace(path)
    assert len(back) == 1801 and set(S.REQUIRED) <= set(back.columns)
    trace.drop(columns="tau_arm_Nm").to_csv(path, index=False)
    with pytest.raises(ValueError, match="tau_arm_Nm"):
        S.read_trace(path)
    pd.concat([trace.iloc[:3], trace.iloc[2:]]).to_csv(path, index=False)
    with pytest.raises(ValueError, match="increasing"):
        S.read_trace(path)


def test_commands_match_committed_simscape_input(trace):
    old = pd.read_csv("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    new = S.commands(trace)
    for col in ("t", "swing_deg", "boom_ext_mm", "stick_ext_mm", "bucket_ext_mm"):
        np.testing.assert_allclose(new[col], old[col], rtol=0, atol=6e-4)


def test_wrench_matches_old_inertia_wrench(trace):
    from tools.j1_inertia import loads

    np.testing.assert_allclose(S.wrench(trace).to_numpy(), loads("inertia"), rtol=0, atol=1e-6)


def test_cylinder_forces_convert_back_to_joint_torques(trace):
    t = trace.t_s.to_numpy()
    q = trace[S.Q].to_numpy()
    arms = S.v3_arms(q)
    tau = trace[S.TAU].to_numpy()
    log = pd.DataFrame(
        dict(
            t=t + 1,
            swing_T_Nm=tau[:, 0],
            boom_F_N=tau[:, 1] / arms[:, 0] / 2,  # the log holds one of two boom cylinders
            stick_F_N=tau[:, 2] / arms[:, 1],
            bucket_F_N=tau[:, 3] / arms[:, 2],
        )
    )
    np.testing.assert_allclose(S.sim_torques(log, t, q), tau, rtol=1e-9, atol=1e-6)


def test_log_shorter_than_trace_is_rejected(trace):
    t = trace.t_s.to_numpy()
    log = pd.DataFrame({k: np.zeros(2) for k in S.LOG_COLUMNS})
    log["t"] = [0.0, 2.0]
    with pytest.raises(ValueError, match="cover"):
        S.sim_torques(log, t, trace[S.Q].to_numpy())
