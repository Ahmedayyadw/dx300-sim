import runpy

import pytest


def test_replay_names(tmp_path):
    path = runpy.run_path("rl/16_flex8dof_sac.py")["buffer_path"]
    for name, expected in [
        ("model.zip", "replay_buffer.pkl"),
        ("sac_123_steps.zip", "sac_replay_buffer_123_steps.pkl"),
    ]:
        with pytest.raises(FileNotFoundError):
            path(tmp_path / name)
        (tmp_path / expected).touch()
        assert path(tmp_path / name) == tmp_path / expected


def test_explicit_weight(tmp_path):
    load = runpy.run_path("rl/20b_seed_stats.py")["load_sac"]
    p = tmp_path / "sac.csv"
    p.write_text("run,residual,seed,w_energy,total_steps\nnew,True,1,0.2,100000\n")
    assert load(p)[0]["controller"] == "sac_residual_w0.2"


def test_pinned_bc():
    module = runpy.run_path("rl/20_p1_summary.py")
    select = module["select_bc"]
    row = {"run_id": module["BC_RUN"]}
    assert select([row, {"run_id": "future_17_flex8dof_bc_eval_s0"}]) == row
    with pytest.raises(ValueError):
        select([row, row])
