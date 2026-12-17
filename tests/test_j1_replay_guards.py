from contextlib import nullcontext

import numpy as np
import pytest


def test_animation_draws_annotation(tmp_path, monkeypatch):
    from tools import animate_cycle_2d as view

    frames = []

    class Writer:
        def saving(self, fig, *args, **kwargs):
            self.fig = fig
            return nullcontext()

        def grab_frame(self):
            frames.append(self.fig.axes[0].texts[-1].get_text())

    monkeypatch.setattr(view, "ROOT", str(tmp_path))
    monkeypatch.setattr(view, "FFMpegWriter", lambda **kwargs: Writer())
    (tmp_path / "rl").mkdir()
    np.savez(tmp_path / "rl/25_cycle_test.npz", t=[0, 0.05], q=[view.PLANT["q0"]] * 2)
    view.main("test")
    assert "swing" in frames[0]


def test_off_grid_event():
    from dx300sim import flex8dof_ctrl as C

    p = C.setup()
    for when in [0.015, -0.05, 0.1, np.nan]:
        with pytest.raises(ValueError, match="payload"):
            C.run_move(p, lambda *_: 0, 0, 0, T=0.1, payload_step=(when, 1))


def test_pressure_without_protocol():
    from omegaconf import OmegaConf

    from dx300sim.j1_cycle_env import CycleEnv

    env = CycleEnv(OmegaConf.load("configs/27_j1_cycle.yaml"))
    env.reset(seed=0)
    assert env.step([0])[-1]["pressure_ratio"] > 0
