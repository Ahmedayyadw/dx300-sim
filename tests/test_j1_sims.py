"""Trace -> Simscape inputs -> joint-torque comparison, checked against the old sand cycle."""

from pathlib import Path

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

    np.testing.assert_allclose(S.held_wrench(trace).to_numpy(), loads("inertia"), rtol=0, atol=1e-6)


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


def held_trace(segments):
    """Rows 0..n-1 with every soil column equal to its row number."""
    d = pd.DataFrame({c: np.arange(len(segments), dtype=float) for c in S.SOIL})
    d["payload_kg"] = np.arange(len(segments), dtype=float)
    d["segment"] = segments
    return d


def test_dig_rows_take_the_next_row_and_rhs_rows_do_not():
    d = held_trace(["dig", "dig", "dig", "curl_exit", "curl_exit", "lift_swing"])
    out = S.interval_soil(d)
    for col in S.SOIL:
        # row 2 is the dig/curl_exit boundary: from there on the post-stop force acts
        assert out[col].tolist() == [1, 2, 3, 3, 4, 5]
    pd.testing.assert_series_equal(out.payload_kg, d.payload_kg)
    assert d[S.SOIL[0]].tolist() == [0, 1, 2, 3, 4, 5]  # input untouched


def test_last_row_of_a_trace_ending_in_the_dig_keeps_its_force():
    assert S.interval_soil(held_trace(["dig", "dig", "dig"]))["soil_Fr_N"].tolist() == [1, 2, 2]


def test_rows_already_holding_the_coming_force_are_not_shifted(trace):
    assert trace.force_at_start.all()  # legacy rows take the step that starts at them
    pd.testing.assert_frame_equal(S.interval_soil(trace), trace)


def test_lowpass_is_the_exact_held_input_response():
    tau = S.FILTER_S
    t = np.array([0.0, 0.01, 0.0125, 0.05])
    u = np.array([[2.0], [5.0], [5.0], [5.0]])  # step 2 -> 5 at 10 ms
    out = np.array([0.0, 0.01, 0.0111, 0.02, 0.05])
    s = np.maximum(out - 0.01, 0) / tau
    expected = 2 + 3 * (1 - (1 + s) * np.exp(-s))
    np.testing.assert_allclose(S.lowpass(t, u, out)[:, 0], expected, rtol=0, atol=1e-12)


def test_filter_constant_matches_the_motion_filter_of_the_replay():
    script = Path("matlab/excavator3d/dx300_excavator/Scripts_Data/j1_sims_replay.m").read_text()
    assert f"'InputFilterTimeConstant','{S.FILTER_S:g}'" in script


def test_wrench_is_the_filtered_held_wrench_on_the_solver_grid(trace):
    raw, w = S.held_wrench(trace), S.wrench(trace)
    assert list(w.columns) == list(raw.columns)
    assert w.t.iloc[0] == raw.t.iloc[0] and w.t.iloc[-1] == raw.t.iloc[-1]
    assert np.all(np.diff(w.t) > 0) and np.diff(w.t).max() <= S.WRENCH_STEP_S + 1e-8
    # each value is held for one step, so it is taken at the middle of that step
    mid = np.minimum(w.t + S.WRENCH_STEP_S / 2, raw.t.iloc[-1])
    expected = S.lowpass(raw.t.to_numpy(), raw.to_numpy()[:, 1:], mid.to_numpy())
    np.testing.assert_allclose(w.to_numpy()[:, 1:], expected, rtol=0, atol=1e-9)
