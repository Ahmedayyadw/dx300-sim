"""Per-joint PD / LQR / ADRC controllers and their hook into tools/j1_retime.simulate_cycle."""

import numpy as np
import pytest
from omegaconf import OmegaConf
from scipy.linalg import solve_continuous_are
from threadpoolctl import threadpool_limits

from dx300sim import flex8dof as F
from dx300sim import flex8dof_cycle as Y
from dx300sim import j1_controllers as J
from dx300sim.j1_cycle_env import CycleEnv
from tests import test_j1_simulate_cycle_golden as G
from tools import j1_ctrl_tune as T
from tools.j1_retime import retime_config, simulate_cycle


def make(kind):
    cfg = retime_config()
    return J.Controller(kind, J.load_gains(), CycleEnv(cfg).base, CycleEnv(cfg).dt)


def bandwidth(k_e, k_w):
    """-3 dB frequency of q/q_ref for J qdd = J (k_e e + k_w edot), by dense search."""
    w = np.linspace(0.01, 100.0, 200000)
    h = np.abs((k_w * 1j * w + k_e) / (-(w**2) + k_w * 1j * w + k_e))
    return float(w[np.argmax(h < 1 / np.sqrt(2))])


def test_frozen_gain_config_loads_and_follows_the_fairness_rule():
    g = J.load_gains()
    for key in ("bandwidth", "inertia"):
        assert g[key].shape == (4,) and np.all(g[key] > 0)
    rule = J.design(g["bandwidth"])
    for law in J.LAWS:
        for name, values in rule[law].items():
            np.testing.assert_allclose(g[law][name], values, rtol=1e-4, err_msg=f"{law} {name}")
    for j, target in enumerate(g["bandwidth"]):
        wc = g["adrc"]["wc"][j]
        for k_e, k_w in (
            (g["pd"]["k_e"][j], g["pd"]["k_w"][j]),
            (g["lqr"]["k_e"][j], g["lqr"]["k_w"][j]),
            (wc**2, 2 * wc),  # ADRC with a converged observer
        ):
            assert bandwidth(k_e, k_w) == pytest.approx(target, rel=2e-3)


def test_lqr_gains_solve_a_riccati_equation_with_the_b1_damping():
    k_e, k_w = (J.design(np.full(4, 3.0))["lqr"][n][0] for n in ("k_e", "k_w"))
    # R = 1, Q chosen so that the optimal gain is (k_e, k_w)
    a, b = np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]])
    q = np.diag([k_e**2, k_w**2 - 2 * k_e])
    p = solve_continuous_are(a, b, q, np.eye(1))
    np.testing.assert_allclose((b.T @ p).ravel(), [k_e, k_w], rtol=1e-8)
    assert k_w / (2 * np.sqrt(k_e)) == pytest.approx(J.LQR_ZETA)
    assert J.LQR_ZETA == pytest.approx(1.01, abs=0.005)


def test_adrc_observer_uses_the_delivered_torque():
    c = make("adrc")
    q = np.array([0.0, 0.3, -1.4, -1.0])
    x = np.r_[q, np.zeros(4), q, np.zeros(4)]
    requested = c.step(x, q + 0.1, np.zeros(4))
    u_requested = c.u_prev.copy()
    c._impulse, c._time = 0.5 * requested * 0.05, 0.05  # only half was delivered
    c.step(x, q + 0.1, np.zeros(4))
    expected = J.C.observe(
        np.array([q[1], 0.0, 0.0]),
        q[1],
        u_requested[1] - 0.5 * requested[1] / c.J[1],
        0.05,
        c.gains["adrc"]["wo"][1],
        1.0,
    )
    np.testing.assert_allclose(c.z[:, 1], expected)


def free_space_reference():
    """Every joint moves a few degrees in one non-dig segment with an empty bucket."""
    pose = [0.0, 20.0, -90.0, -60.0]
    goal = [8.0, 28.0, -80.0, -50.0]
    waypoints = [
        dict(name="start", q_deg=pose, payload=0.0),
        dict(name="lift_swing", q_deg=goal, payload=0.0),
    ]
    return Y.Reference(waypoints, [0.4, 0.3, 0.25, 0.5], [0.25, 0.5, 0.6, 1.0], dwell=3.0)


@pytest.mark.parametrize("kind", J.LAWS)
def test_controller_tracks_a_free_space_segment(kind):
    controller = make(kind)
    with threadpool_limits(limits=1):
        summary = simulate_cycle(
            retime_config(), free_space_reference(), cartesian=True, controller=controller
        )
    m = controller.metrics()
    assert summary["strict_error"] is None
    assert max(m["max_deg"].values()) < 5.0, m["max_deg"]
    assert max(m["final_deg"].values()) < 0.5, m["final_deg"]
    assert set(m["segments"]) == {"lift_swing"}
    assert all(v >= 0 for v in m["saturation_s"].values())
    assert max(m["peak_torque_kNm"].values()) > 0


@pytest.mark.parametrize("name", ["plain", "after_stop_zoh"])
def test_baseline_observer_leaves_the_golden_output_unchanged(name, monkeypatch):
    """The hook itself (with a controller that keeps the default law) must not perturb anything."""
    real = G.simulate_cycle
    watcher = make("baseline")
    monkeypatch.setattr(G, "simulate_cycle", lambda *a, **k: real(*a, controller=watcher, **k))
    G.test_default_summary_matches_golden(name)
    assert watcher.metrics()["rms_deg"]["boom"] > 0


def test_common_dig_gives_every_controller_the_same_post_stop_reference():
    runs = []
    for kind in ("pd", "adrc"):
        cfg = retime_config()
        with threadpool_limits(limits=1):
            runs.append(
                simulate_cycle(
                    cfg,
                    G.short_reference(cfg, after_dig_s=None),
                    cartesian=True,
                    target_payload_kg=400.0,
                    controller=make(kind),
                )
            )
    a, b = runs
    for key in ("fill_stop_s", "cycle_s", "payload_kg", "dig_s"):
        assert a[key] == b[key], key
    assert a["gross_kJ"] != b["gross_kJ"]  # the controllers did act after the dig


def test_run_flags_mark_preliminary_results_and_share_overshoot():
    over = dict(share=dict(max_overshoot_pct=2.0))
    assert J.run_flags(over, preliminary=True) == dict(
        status="preliminary (cycle not frozen)",
        share_overshoot_exceeded=True,
        max_overshoot_threshold_pct=1.5,
    )
    assert J.run_flags(over, preliminary=False, threshold_pct=3.0) == dict(
        status="final",
        share_overshoot_exceeded=False,
        max_overshoot_threshold_pct=3.0,
    )
    assert J.run_flags({}, preliminary=True)["share_overshoot_exceeded"] is None
    assert OmegaConf.load("configs/j1_ctrl_cycle.yaml").preliminary is True


def screen_row(completed=True, error=(4.0, 4.0, 4.0, 4.0), saturation=(0, 0, 0, 0)):
    return dict(
        completed=completed,
        max_deg=dict(zip(J.JOINTS, error, strict=True)),
        saturation_s=dict(zip(J.JOINTS, saturation, strict=True)),
    )


def test_gain_selection_takes_best_common_rung_then_raises_joints_cumulatively():
    rows = {}
    for law in J.LAWS:
        rows[(0, 0, 0, 0), law] = screen_row(completed=law != "adrc")  # too soft for one law
        rows[(1, 1, 1, 1), law] = screen_row()
        rows[(2, 2, 2, 2), law] = screen_row(completed=law != "adrc")
    assert T.base_rung(rows) == 1
    # smallest inertia first: bucket, arm, boom, swing
    with pytest.raises(T.NeedRuns) as need:
        T.raised(rows, 1)
    assert need.value.rungs == (1, 1, 1, 2)
    for law in J.LAWS:
        rows[(1, 1, 1, 2), law] = screen_row(error=(4.0, 4.0, 4.0, 1.0))  # bucket improves
        rows[(1, 1, 2, 2), law] = screen_row(error=(4.0, 4.0, 2.0, 1.0))  # then arm
        rows[(1, 2, 2, 2), law] = screen_row(completed=law != "adrc")  # boom breaks the set
        rows[(2, 1, 2, 2), law] = screen_row(error=(4.0, 4.0, 2.0, 1.0))  # swing gains nothing
    assert T.raised(rows, 1) == (1, 1, 2, 2)


@pytest.mark.parametrize("kind", J.LAWS)
def test_bucket_stays_on_the_common_actuator_loop(kind):
    env = CycleEnv(retime_config())
    controller = make(kind)
    real, gaps = controller.observe, []

    def spy(segment, grid, states, p, ref):
        for s, y in zip(grid, states, strict=True):
            lo, hi = F.relief_limits(y[:4], p)
            common = np.clip(env.pd.actuator_loop(s, y, env.base, ref), lo, hi)
            gaps.append(np.abs(F.actuator_torque(s, y, p) - common))
        real(segment, grid, states, p, ref)

    controller.observe = spy
    with threadpool_limits(limits=1):
        simulate_cycle(
            retime_config(), free_space_reference(), cartesian=True, controller=controller
        )
    gap = np.max(gaps, axis=0)
    assert gap[3] < 1e-6  # bucket: the common loop
    assert np.all(gap[:3] > 1.0)  # swing, boom, arm: the controller
