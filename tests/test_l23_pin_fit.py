"""Tests for tools/l23_pin_fit.py (identified-not-measured arm/bucket mount pins)."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from dx300sim import flex8dof as F  # noqa: E402
from tools import l23_pin_fit as L  # noqa: E402


def test_pack_unpack_roundtrip():
    g = F.params()["pins_ab"]
    x = L.pack(g)
    back = L.unpack(x)
    for k in L.ARM_KEYS + L.BKT_KEYS:
        assert np.allclose(back[k], g[k])
    assert x.shape == (2 * (len(L.ARM_KEYS) + len(L.BKT_KEYS)),)


def test_default_pins_unchanged():
    # the fit must never change the plant default: Design-A pins stay as committed
    g = F.params()["pins_ab"]
    assert np.allclose(g["B3"], (5.7103, 3.2293))
    assert np.allclose(g["D1"], (8.14673051743287, 1.33929256596639))


def test_identified_pins_close_cylinder_ends():
    # with the fitted pins the arm and bucket cylinders must span the OEM closed..extended lengths
    # (residual < 5 mm) and the bucket must close over the full 175 deg window
    res = L.fit(max_nfev=200)
    assert res["bucket_closes"]
    assert abs(res["arm_min"] - L.ARM_CLOSED) < 0.005
    assert abs(res["arm_max"] - L.ARM_EXT) < 0.005
    assert abs(res["bkt_min"] - L.BKT_CLOSED) < 0.005
    assert abs(res["bkt_max"] - L.BKT_EXT) < 0.005


def test_fit_improves_on_design_a():
    res = L.fit(max_nfev=200)
    assert res["cost"] < res["start_cost"]
