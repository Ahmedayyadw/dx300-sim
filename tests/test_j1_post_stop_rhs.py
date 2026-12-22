"""Post-stop soil inside the ODE (post_stop_mode='rhs'). Default 'zoh' must not change."""

import inspect
import sys

import numpy as np
import pytest
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim.j1_cycle_env import CycleEnv
from tools import j1_retime as R

# Recorded on commit c03a5d2 (no post-stop mode in the code): clay, factor 1.35 dig, target 300 kg,
# cartesian, soil_after_stop, contact_parts 1, no supply.
HEAD_ZOH = dict(
    payload_kg=321.22809806330145,
    gross_kJ=336.27830319886493,
    negative_kJ=283.04938704086953,
    loss_kJ=3.9068832270056544,
    residual_J=83.09897487764829,
    post_stop_soil_kJ=13.745485176494437,
    soil_exit_s=2.1,
)
V_EPS = 0.1


def _short_case(**kw):
    cfg = R.retime_config()
    ref = R.RetimedReference(CycleEnv(cfg).ref, factor=1.35, segments=("dig",))
    return R.simulate_cycle(cfg, ref, cartesian=True, target_payload_kg=300.0, soil_after_stop=True, **kw)


def _state(tip_velocity):
    """Elastic-equilibrium posture with a given planar tip velocity (r, z) [m/s]."""
    p = F.params()
    p["cartesian_tip_force"] = True
    p["tau_fn"] = lambda t, y, pp: np.zeros(4)
    q = p["q0"]
    tip, _, J = B.kin(q, p)
    qd = np.r_[0.0, np.linalg.lstsq(J, np.asarray(tip_velocity, float), rcond=None)[0]]
    u = q + np.linalg.solve(F.kvec(q, p), F.fd.G(q, p["P"]))
    return p, np.r_[q, qd, u, np.zeros(4)], tip


def _soil(z_surf):
    soil = B.SoilContact("clay")
    soil.z_surf = z_surf
    soil.V = 0.2
    return soil


def test_zoh_output_unchanged_from_head():
    res = _short_case()
    for key, value in HEAD_ZOH.items():
        # rel 1e-6: BLAS thread count alone moves residual_J by 3e-7 (same numbers at HEAD)
        assert res[key] == pytest.approx(value, rel=1e-6), key
    assert res["post_stop_mode"] == "zoh"
    assert res["surface_crossings"] is None
    assert res["surface_jump_max_kN"] is None
    assert res["post_stop_reversals"] >= 0


def test_augmented_work_matches_finely_sampled_integral():
    p, x, tip = _state([-1.0, -0.3])
    soil = _soil(tip[1] + 0.3)
    grid = np.linspace(0.0, 0.02, 5)
    sol, work, crossings = R.solve_post_stop(soil, p, x, grid, V_EPS, "Radau", 1e-8, 1e-10)
    C.check_solution(sol, grid[1:])  # W is stripped: 16 states again

    fine = np.linspace(0.0, 0.02, 4001)
    ref = solve_ivp(
        lambda s, y: F.dyn(s, y, {**p, "F_tip_ext": soil.resist_smooth(y, p, V_EPS)}),
        (0.0, 0.02), x, t_eval=fine, method="Radau", rtol=1e-10, atol=1e-12,
    )
    power = [float(soil.resist_smooth(y, p, V_EPS) @ (B.kin(y[:4], p)[2] @ y[5:8])) for y in ref.y.T]
    assert work < 0.0  # resistance takes energy out
    assert work == pytest.approx(float(trapezoid(power, fine)), rel=1e-4)
    assert crossings == []
    assert soil.log == []  # force law is pure inside the ODE


def test_surface_crossing_is_reported_with_its_state():
    p, x, tip = _state([-0.2, 0.5])
    soil = _soil(tip[1] + 0.001)
    grid = np.linspace(0.0, 0.01, 3)
    _, _, crossings = R.solve_post_stop(soil, p, x, grid, V_EPS, "Radau", 1e-8, 1e-10)
    assert len(crossings) == 1
    assert B.kin(crossings[0][:4], p)[0][1] == pytest.approx(soil.z_surf, abs=1e-6)
    assert R.surface_jump_N(soil, p, crossings[0], V_EPS) > 1000.0
    assert soil.z_surf == pytest.approx(tip[1] + 0.001)  # the probe does not move the real surface


def test_count_reversals_ignores_the_dead_band():
    assert R.count_reversals([1.0, 0.5, -0.5, -0.0001, 0.0001, -0.2, 0.3]) == 2
    assert R.count_reversals([]) == 0


def test_resist_smooth_zero_above_surface_and_at_zero_tip_speed():
    p, x, tip = _state([-1.0, -0.3])
    assert np.all(_soil(tip[1] - 0.01).resist_smooth(x, p, V_EPS) == 0.0)
    still = x.copy()
    still[4:8] = 0.0
    assert np.all(_soil(tip[1] + 0.3).resist_smooth(still, p, V_EPS) == 0.0)


@pytest.mark.parametrize(
    "kw",
    [
        dict(post_stop_mode="rhs"),
        dict(post_stop_mode="rhs", cartesian=True, post_stop_veps=0.0),
        dict(post_stop_mode="rhs", cartesian=True, post_stop_veps=-0.1),
        dict(post_stop_mode="cap", cartesian=True),
    ],
)
def test_invalid_post_stop_settings_rejected(kw):
    cfg = R.retime_config()
    with pytest.raises(ValueError, match="post_stop"):
        R.simulate_cycle(cfg, CycleEnv(cfg).ref, **kw)


def test_rhs_post_stop_case_closes_energy():
    # fine_s 0.5 ms: at the default 2.5 ms the energy trapezoid alone leaves +79 J on this case with no
    # post-stop soil at all (v_eps 0.1: soil off 78.5 J, rhs 81.1 J; at 0.5 ms: soil off -11.3 J, rhs -11.2 J).
    res = _short_case(post_stop_mode="rhs", fine_s=0.0005)
    assert res["strict_error"] is None
    assert res["post_stop_mode"] == "rhs"
    assert res["post_stop_soil_kJ"] < 0.0  # resistance can only take energy out
    assert res["surface_crossings"] >= 1
    assert res["surface_jump_max_kN"] > 0.0
    assert abs(res["residual_J"]) <= 30.0


def test_solver_stops_at_the_surface_and_soil_force_is_zero_after_it():
    p, x, tip = _state([-0.2, 0.5])
    soil = _soil(tip[1] + 0.001)
    grid = np.linspace(0.0, 0.01, 5)
    sol, work, crossings = R.solve_post_stop(soil, p, x, grid, V_EPS, "Radau", 1e-10, 1e-12)
    C.check_solution(sol, grid[1:])  # both legs together still cover the whole output grid
    assert grid[0] < sol.t_stop < grid[-1]
    assert B.kin(crossings[0][:4], p)[0][1] == pytest.approx(soil.z_surf, abs=1e-6)

    # work: soil force integrated up to the event only
    fine = np.linspace(0.0, sol.t_stop, 2001)
    inside = solve_ivp(
        lambda s, y: F.dyn(s, y, {**p, "F_tip_ext": soil.resist_smooth(y, p, V_EPS)}),
        (0.0, sol.t_stop), x, t_eval=fine, method="Radau", rtol=1e-10, atol=1e-12,
    )
    power = [float(soil.resist_smooth(y, p, V_EPS) @ (B.kin(y[:4], p)[2] @ y[5:8])) for y in inside.y.T]
    assert work == pytest.approx(float(trapezoid(power, fine)), rel=1e-4)

    # after the event: same motion as with no tip force at all
    free = solve_ivp(
        lambda s, y: F.dyn(s, y, {**p, "F_tip_ext": np.zeros(2)}),
        (sol.t_stop, grid[-1]), crossings[0], t_eval=[grid[-1]], method="Radau", rtol=1e-10, atol=1e-12,
    )
    np.testing.assert_allclose(sol.y[:, -1], free.y[:, -1], rtol=1e-7, atol=1e-9)


def test_no_crossing_leaves_t_stop_empty():
    p, x, tip = _state([-1.0, -0.3])
    sol, _, _ = R.solve_post_stop(_soil(tip[1] + 0.3), p, x, np.linspace(0.0, 0.01, 3), V_EPS, "Radau", 1e-8, 1e-10)
    assert sol.t_stop is None


def test_default_v_eps_is_0p05_and_help_states_the_convergence(monkeypatch, capsys):
    assert inspect.signature(R.simulate_cycle).parameters["post_stop_veps"].default == 0.05
    monkeypatch.setattr(sys, "argv", ["j1_retime", "--help"])
    with pytest.raises(SystemExit) as exit_info:
        R.main()
    assert exit_info.value.code == 0
    text = " ".join(capsys.readouterr().out.split())
    assert "convergence: <0.5 % post-stop work change vs 0.005-0.01 on gravel 1.0" in text
    assert "values <=0.005 may fail with step-size errors" in text
    assert "(default: 0.05)" in text
