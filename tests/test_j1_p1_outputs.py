"""P1 outputs on a short case: per-actuator hydraulic work, payload lift work, Simscape trace."""

import numpy as np
import pandas as pd
import pytest

import tools.j1_retime as R
from tools import j1_sims


@pytest.fixture(scope="module")
def short_case():
    cfg = R.retime_config()
    env = R.CycleEnv(cfg)
    ref = R.RetimedReference(env.ref, factor=1.35, segments=("dig", "lift_swing"))
    ref.segments = ref.segments[:2]
    ref.T = ref.segments[-1]["t_end"]
    kw = dict(cartesian=True, contact_parts=4, supply=R.strict_supply(0.85, 10.0, share=True), target_payload_kg=300.0)
    plain = R.simulate_cycle(cfg, ref, **kw)
    ref2 = R.RetimedReference(env.ref, factor=1.35, segments=("dig", "lift_swing"))
    ref2.segments = ref2.segments[:2]
    ref2.T = ref2.segments[-1]["t_end"]
    res, trace = R.simulate_cycle(cfg, ref2, record_trace=True, **kw)
    return plain, res, trace


def test_actuator_work_sums_to_gross_and_negative(short_case):
    _, res, _ = short_case
    assert set(res["actuator_work_kJ"]) == {"swing", "boom", "arm", "bucket"}
    assert sum(res["actuator_work_kJ"].values()) == pytest.approx(res["gross_kJ"], rel=1e-9)
    assert sum(res["actuator_negative_kJ"].values()) == pytest.approx(res["negative_kJ"], rel=1e-9)
    assert all(v >= 0 for v in res["actuator_work_kJ"].values())
    assert all(v >= 0 for v in res["actuator_negative_kJ"].values())
    assert res["payload_lift_kJ"]["positive"] >= res["payload_lift_kJ"]["net"]
    assert res["strict_error"] is None
    assert res["payload_lift_kJ"]["positive"] > 0.0  # the payload is lifted in lift_swing


def test_existing_keys_and_numbers_unchanged_by_recording(short_case):
    plain, res, _ = short_case
    for key, value in plain.items():
        assert res[key] == value, key


def test_trace_follows_the_spec_and_the_exporter_reads_it(short_case, tmp_path):
    _, res, trace = short_case
    path = R.write_trace_csv(trace, tmp_path / "t.csv")
    df = j1_sims.read_trace(path)  # validate: columns, finite, time from 0 and strictly increasing
    assert list(df.columns) == R.TRACE_COLUMNS
    assert set(df.segment) == {"dig", "lift_swing"}
    assert df.payload_kg.max() == pytest.approx(res["payload_kg"], rel=1e-9)
    assert df.t_s.iloc[-1] == pytest.approx(res["cycle_s"], abs=0.01)
    assert np.diff(df.t_s).max() <= 0.0025 + 1e-9  # resolves the accelerations (<= 10 ms)
    assert (np.hypot(df.soil_Fr_N, df.soil_Fz_N) > 0).any()  # soil force in the dig
    # the exporter chain runs on it
    cmd = j1_sims.commands(df)
    assert len(cmd) == len(df) and np.isfinite(cmd.to_numpy()).all()
    w = j1_sims.wrench(df)
    assert len(w) >= len(df)
