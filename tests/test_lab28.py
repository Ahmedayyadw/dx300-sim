import importlib

import numpy as np
import pytest
from omegaconf import OmegaConf

from dx300sim import soil

lab = importlib.import_module("rl.28_soil_sensitivity")


def test_isolated_contact():
    base = soil.SOILS["clay"]
    obj = lab.contact("clay", 10, 35, 0)
    assert obj.soil.c == 10000 and obj.soil.phi_deg == 35
    assert obj.soil.delta_deg == base.delta_deg and obj.soil.ca == 0
    assert base.c == 30000 and base.ca == 15000
    assert obj.fee(0.24, 60) == pytest.approx(soil.fee_force(0.24, 60, obj.soil)["P"])


def test_grid():
    cfg = OmegaConf.load("configs/28_soil_sensitivity.yaml")
    jobs = list(lab.cases(cfg))
    assert len(set(jobs)) == len(jobs) == 42
    assert ("grid", 30, 40, 0, 0.025) in jobs
    assert ("reference", 30, 20, 15, 0.05) in jobs


def test_work_separates_axes_and_clips_at_boundary():
    t = np.array([0.0, 1.0, 2.0])
    power = np.array([[1.0, -1.0], [3.0, -3.0], [5.0, -5.0]])
    assert lab.work(t, power, 1.5) == pytest.approx((3.75, 3.75))
    with pytest.raises(ValueError):
        lab.work(t, power, 3)
