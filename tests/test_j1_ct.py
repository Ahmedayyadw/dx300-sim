import numpy as np
import pytest

from dx300sim import flex8dof_dyn as D
from tools.j1_checks import setup
from tools.j1_ct import ComputedBoom


def test_legacy_preview_inverse_dynamics():
    p, ref, pd, sim = setup("24_flex8dof_cycle_fast", 275)
    ctrl = ComputedBoom(pd, ref, sim.dt, legacy_preview=True)
    t = ctrl.times[0]
    q, v = ref(t)
    x = np.r_[q, v, q, v]
    torque = ctrl.boom(x, q, v, p)
    a = (ref(t + sim.dt)[1] - v) / sim.dt
    assert torque == pytest.approx((D.M(q, p["P"]) @ a + D.h(q, v, p["P"]) + D.G(q, p["P"]))[1])
    with pytest.raises(ValueError):
        ctrl.boom(x, q + 1, v, p)


def test_dig_ledger_uses_shared_pd_metadata():
    from dx300sim.flex8dof_cycle import CyclePD

    p, ref, pd, sim = setup("24_flex8dof_cycle_fast", 275)
    ctrl = ComputedBoom(pd, ref, sim.dt)
    q, v = ref(0)
    x = np.r_[q, v, q, v]
    assert CyclePD.boom(ctrl, x, q, v, p) == pd.boom(x, q, v, p)
    assert ctrl.index == 0
