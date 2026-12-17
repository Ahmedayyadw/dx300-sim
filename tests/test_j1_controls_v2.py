from types import SimpleNamespace

import numpy as np
import pytest

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import flex8dof_env as E
from tools.j1_checks import setup


def test_discrete_observer_poles_and_reset():
    p = C.setup()
    c = Y.CycleADRC(p, dt=0.08, wc=10, wo_ratio=5, n_sub=1)
    q = p["q0"]
    x = np.r_[q, np.zeros(12)]
    a = c.boom(x, q + 1, np.zeros(4), p)
    c.applied(a, a - 1000)
    assert c.u_prev == pytest.approx((a - p["tau0"][1] - 1000) / c.k_ref)
    for _ in range(100):
        c.boom(x, q, np.zeros(4), p)
        c.u_prev = 0
    assert np.linalg.norm(c.z - [q[1], 0, 0]) < 1e-8
    c.reset()
    assert c.z is None and c.u_prev == 0
    assert Y.CycleLQR(p, dt=0.08).K == pytest.approx(C.LQRBoom(p, dt=0.08, q_e=3).K)


def test_saturated_observer_actual_hold():
    p = C.setup()
    c = C.ADRCBoom(p, wc=10)
    _, (t, x) = C.run_move(p, c, 0.2, 1.5, T=0.05)
    applied = [F.relief_limits(y[:4], p)[1][1] for y in x]
    gravity = F.fd.G(x[0, :4], p["P"])[1]
    assert c.u_prev == pytest.approx((np.trapezoid(applied, t) / 0.05 - gravity) / c.k_ref)


def test_ct_no_preview():
    from tools.j1_ct import ComputedBoom

    p, ref, pd, sim = setup("24_flex8dof_cycle_fast", 275)
    c = ComputedBoom(pd, ref, sim.dt)
    t = c.times[0]
    q, v = ref(t)

    def guarded(s):
        assert s <= t
        return ref(s)

    c.ref = guarded
    c.boom(np.r_[q, v, q, v], q, v, p)
    c.reset()
    assert c.index == 0


@pytest.mark.parametrize("bad", ["failed", "short", "nan"])
def test_solver_guards(monkeypatch, bad):
    def fail(*args, **kw):
        t = kw["t_eval"]
        if bad == "short":
            t = t[:-1]
        y = np.zeros((16, len(t)))
        if bad == "nan":
            y[0, 0] = np.nan
        return SimpleNamespace(success=bad != "failed", message=bad, t=t, y=y)

    p, ref, c, sim = setup("24_flex8dof_cycle_fast", 275)
    env = E.FlexBoomEnv()
    env.reset(seed=0)
    for module, run in [
        (C, lambda: C.run_move(p, C.EconomicalPD(p), 0, 0.5, T=0.05)),
        (Y, lambda: Y.run_cycle(p, ref, c)),
        (E, lambda: env.step([0])),
    ]:
        monkeypatch.setattr(module, "solve_ivp", fail)
        with pytest.raises(RuntimeError):
            run()


def test_payload_seconds_and_pressure_signs():
    env = E.FlexBoomEnv(payload_kg=0, payload_step=(0.1, 100))
    env.reset(seed=7)
    for i in range(3):
        *_, info = env.step([-1])
        assert env.p["payload_kg"] == (100 if i == 2 else 0)
        assert info["p_boom_abs_bar"] == max(abs(info["p_boom_min_bar"]), abs(info["p_boom_bar"]))
    assert info["p_boom_min_bar"] < 0


def test_unobservable_vertical_payload_freezes():
    p = C.setup()
    c = C.EconomicalPD(p, estimator=True)
    q = np.array([0, np.pi / 2, 0, 0])
    c.prev = (q, 0, 0)
    c(np.r_[q, np.zeros(12)], 0, p)
    assert c.m_hat == C.PAYLOAD_FULL_KG
