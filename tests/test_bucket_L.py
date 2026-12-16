"""Bucket link length setting (3D-1, 16 Dec 2026): default stays 1.60 m, J1 configs use 1.802 m."""
import os
import numpy as np
from omegaconf import OmegaConf
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_default_bucket_L_unchanged():
    assert F.params()['L'][2] == 1.60
    assert C.setup()['L'][2] == 1.60


def test_bucket_L_option():
    p = C.setup(bucket_L=1.802)
    assert p['L'][2] == 1.802
    assert np.isclose(p['Ic'][2], p['m'][2]*1.802**2/12)


def test_j1_configs_use_identified_bucket_L():
    for name in ("21_flex8dof_cycle", "24_flex8dof_cycle_fast"):
        cfg = OmegaConf.load(os.path.join(ROOT, "configs", f"{name}.yaml"))
        assert cfg.plant.bucket_L == 1.802
