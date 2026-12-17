import numpy as np
import pytest
from scipy.integrate import solve_ivp

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim.j1_hydraulics import supply_state
from tools import j1_energy as E


def test_clay_rejection():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_protocol import config
    from tools.j1_screen import demand

    c = config()
    observed = []
    env = CycleEnv(c, sample_observer=lambda t, x, p: observed.append((t, *demand(t, x, p))))
    env.reset(seed=c.seed)
    for _ in range(20):
        env.step([0])
    t, q, w = np.array(observed).T
    assert t[q > 494][0] == pytest.approx(0.900)
    assert max(w) < 147
    c.supply = dict(shaft_kw=147.0, efficiency=1.0)
    env = CycleEnv(c)
    env.reset(seed=c.seed)
    with pytest.raises(ValueError, match="Infeasible"):
        for _ in range(20):
            env.step([0])
    assert env.i == 17


def test_switch():
    p = F.params()
    p["supply"] = dict(shaft_kw=147.1, efficiency=0.85, reject_shortfall=False)

    def drive(w):
        return supply_state(
            np.deg2rad([0, 10, -90, -60]),
            np.array([0, w, 1.0, 0]),
            np.array([0, 500e3, 200e3, 0]),
            p,
        )["torque"][1]

    assert abs(drive(1e-9) - drive(-1e-9)) < 0.01


def test_ledger_supply():
    p = F.params()
    p["legacy_table"] = True  # reproduce the exact 70163d6 geometry
    p["supply"] = dict(shaft_kw=100, efficiency=0.85, auxiliary_kw=10, reject_shortfall=False)
    q = p["q0"]
    lo, hi = F.relief_limits(q, p)
    w = np.array([0.4, 0.3, -0.25, -0.5])
    tau = np.where(w > 0, hi, lo)
    x = np.r_[q, np.zeros(4), p["th0"], w]
    assert tau @ w == pytest.approx(546940.32, abs=0.01)
    print("bypass kW", tau @ x[12:] / 1000)
    gross, loss, applied = E.ledger_drive(0, x, p, tau)
    assert gross.sum() == pytest.approx(76500)
    assert loss == 0


def test_exit():
    p = F.params()
    q = p["q0"]
    tip, _, J = B.kin(q, p)
    soil = B.SoilContact("sand")
    soil.z_surf = tip[1] + 0.2
    v = np.r_[0, np.linalg.lstsq(J, [0, 1], rcond=None)[0]]
    soil.step(np.r_[q, v], v, p, 0.05)
    assert soil.V == 0


def test_guards():
    with pytest.raises(ValueError):
        C.setup(-1)
    p = F.params()
    with pytest.raises(ValueError):
        F.kvec(p["q0"], dict(p, beta=-1))
    with pytest.raises(ValueError):
        F.boom_losses(p["q0"], 0.1, dict(p, v_eps=0))


def test_cap_release():
    p = F.params(bucket_L=1.802)
    q = np.deg2rad([0, 20, -85, -55])
    a = q + np.linalg.solve(F.kvec(q, p), 1.3 * F.relief_limits(q, p)[1])
    x = np.r_[q, [0, 0.2, -0.2, -0.2], a, np.zeros(4)]
    p.update(B=np.zeros((4, 4)), D=np.zeros((4, 4)), tau_fn=lambda *_: np.zeros(4), relief_cap=True)
    sol = solve_ivp(
        lambda t, y: F.dyn(t, y, p),
        (0, 0.25),
        x,
        method="Radau",
        rtol=1e-9,
        atol=1e-11,
        t_eval=np.linspace(0, 0.25, 251),
    )
    assert sol.success
    peak = max(
        abs(E.storage(y, p, conservative=False) - E.storage(x, p, conservative=False))
        for y in sol.y.T
    )
    print("legacy clipped peak drift J", peak)
    assert peak > 8000
    with pytest.raises(ValueError):
        E.storage(x, p, conservative=True)


def test_gradient_at_interior_stroke():
    p = C.setup()
    q = p["q0"].copy()
    p.update(strict_geometry=True, Lclosed=F.boom_cyl(q[1] - 1e-8, p)[0])
    assert np.isfinite(F.stiffness_gradient(q, q + 0.01, p)).all()
    q[1] -= 1e-4
    with pytest.raises(ValueError):
        F.stiffness_gradient(q, q + 0.01, p)


def test_lever_is_length_derivative_at_knot():
    p = C.setup()
    p["elastic_gradient"] = True
    for j in (1, 2):
        q = p["pins_ab"][f"q{j+2}_ref"]
        h = 1e-6
        length, lever = F.cyl_tab(j, q, p)
        left = F.cyl_tab(j, q - h, p)
        right = F.cyl_tab(j, q + h, p)
        assert (right[0] - left[0]) / (2 * h) == pytest.approx(lever, abs=1e-8, rel=0)
        assert (right[1] + left[1] - 2 * lever) / h == pytest.approx(0, abs=1e-5)


def test_finite_observation_space():
    from dx300sim.flex8dof_env import FlexBoomEnv, FlexBoomResidualEnv

    for env in (FlexBoomEnv(), FlexBoomResidualEnv()):
        assert np.isfinite([env.observation_space.low, env.observation_space.high]).all()


@pytest.mark.parametrize("soil", ["clay", "sand"])
def test_face_adhesion(soil):
    from dx300sim import soil as S

    s = S.SOILS[soil]
    a = np.deg2rad(45)
    r = S.fee_force(0.2, 45, s)
    angle = a + np.deg2rad(s.delta_deg)
    extra = np.array([r["H"], r["V"]]) - r["P"] * np.array([np.sin(angle), np.cos(angle)])
    assert extra == pytest.approx(s.ca * 0.2 * S.BUCKET_WIDTH_M * np.array([1.0, -1.0]), abs=1e-8)


def test_corrected_defaults_and_matching():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_protocol import config, matches_shared_load

    c = config()
    p = CycleEnv(c).base
    assert p["strict_geometry"] and p["elastic_gradient"]
    assert matches_shared_load(c, 650, 650)
    assert not matches_shared_load(c, 650, 651)
