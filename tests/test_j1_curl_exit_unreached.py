"""curl exit with a fill target that is never reached: no crash, exit reported as not applied."""

import pytest

from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle


def test_curl_with_unreached_target_reports_exit_not_applied():
    cfg = retime_config()
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    res = simulate_cycle(
        cfg, ref, cartesian=False, supply=None, target_payload_kg=5000.0, exit_phase="curl", exit_s=1.0
    )
    assert res["target_reached"] is False
    assert res["fill_stop_s"] is None
    assert res["exit_phase"] == "curl"
    assert res["exit_applied"] is False
    for key in (
        "exit_s_effective",
        "curl_exit_peak_lpm",
        "soil_exit_s",
        "payload_at_exit_kg",
        "z_surf_m",
        "curl_exit_window_s",
        "curl_exit_end_pose_deg",
        "curl_exit_end_tip_z_m",
        "curl_bucket_limit_deg",
    ):
        assert res[key] is None, key
    assert "curl_exit" not in res["segments"]
