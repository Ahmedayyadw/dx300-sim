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


def test_env_quadrature_matches_move():
    p = C.setup(payload_kg=0, boom_losses=True)
    env = E.FlexBoomEnv(payload_kg=0)
    env.reset(seed=1, options={"start": 0.2, "target": 0.2})
    u = 0.4
    *_, info = env.step([u])
    metrics, (t, states) = C.run_move(p, lambda *_: info["tau_cmd"], 0.2, 0.2, T=0.05)
    assert env.energy_J == pytest.approx(1000 * metrics["E_mech_kJ"], rel=1e-9)
    s = [F.spring_torque(*x.reshape(4, 4), p)[1] for x in states]
    assert info["tau_cyl"] == pytest.approx(np.trapezoid(s, t) / 0.05)


def test_custom_empty_bucket_and_unclipped_history():
    p, ref, c, sim = setup("24_flex8dof_cycle_fast", 275)
    p["m"][2] = 900.0
    p.pop("bucket_empty_kg")
    p = C.with_payload(C.with_payload(p, 150), 200)
    assert p["m"][2] == 1100
    p.update(sat=False, boom_losses=False)
    x = np.r_[p["q0"], np.zeros(4), p["th0"], [0, 0.1, 0, 0]]
    h = Y._history(np.array([0.0, 0.01]), np.array([x, x]), [2e6] * 2, [p, p], ref, c, 1)
    np.testing.assert_allclose(h["power_kW"][:, 1], 200)
    np.testing.assert_allclose(h["payload"], 200)


def test_cycle_reset_and_dt_guard():
    p = C.setup()
    waypoints = [dict(name=k, q_deg=[0, 30, -80, -60], payload=0.0) for k in ("a", "b")]
    ref = Y.Reference(waypoints, [1] * 4, [1] * 4, dwell=0.1)
    c = Y.CycleADRC(p)
    before = Y.run_cycle(p, ref, c)
    c.z += 1
    after = Y.run_cycle(p, ref, c)
    np.testing.assert_array_equal(before["q"], after["q"])
    with pytest.raises(ValueError, match="dt"):
        Y.run_cycle(p, ref, Y.CycleLQR(p), dt=0.1)
