import numpy as np
import pandas as pd
import pytest

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P
from dx300sim import soil as S


def test_pose_by_name():
    from tools.j1_calibrate import ground_nodes, saved_cases

    rows = pd.read_csv("rl/j1_inverse.csv").iloc[::-1, ::-1]
    for key, model in saved_cases().items():
        nodes = ground_nodes(rows, key, model)
        row = rows[(rows.case == key) & (rows.dimension == "L")]
        assert nodes[-1] == pytest.approx(complex(row.model_m.item(), 0), abs=1e-8)
        with pytest.raises(ValueError):
            ground_nodes(pd.concat([rows, row]), key, model)


def test_pins_and_viewers():
    from tools.animate_cycle_2d import pose
    from tools.j1_movie import aligned

    p = F.params(bucket_L=1.802)
    for q in np.load("rl/25_cycle_sand_stiffdig.npz")["q"][::25]:
        a, b = pose(q), aligned(q, p)
        np.testing.assert_allclose(a["TIP"], F.tip(q, p), atol=1e-10)
        for key in ("B3", "C1", "C2", "C3", "C4", "D1", "E1"):
            r, z = a[key]
            np.testing.assert_allclose(b[key], [r * np.cos(q[0]), r * np.sin(q[0]), z], atol=1e-9)
    with pytest.raises(ValueError):
        P._u(np.zeros(2), np.zeros(2))


def test_table_pin_edit_and_resultant():
    p = F.params()
    q = p["q0"]
    p["pins_ab"]["C2"] = (6.0, 3.0)
    np.testing.assert_allclose(F.cyl_tab(2, q[3], p), F.bucket_cyl(q[3], p))
    f = np.array([-2000.0, 300.0])
    p.update(tau_ext=np.r_[0, P.tip_jacobian(q, p).T @ f])
    x = np.r_[q, np.zeros(4), p["th0"], np.zeros(4)]
    a = P.pin_forces(0, x, p)
    np.testing.assert_allclose(a["A"] + a["boom_cyl"], a["resultant"][0], atol=1e-6)


def test_soil_domain():
    clay = S.SOILS["clay"]
    for angle in [0, 100, np.nan]:
        with pytest.raises(ValueError):
            S.fee_force(1, angle, clay)
    b = B.SoilContact("clay")
    assert b.fee(1.5, 45) == pytest.approx(S.fee_force(1.5, 45, clay)["P"])
    with pytest.raises(ValueError):
        B.SoilContact("custom", soil=clay)


def test_no_reverse_fill_or_propulsion():
    p = F.params()
    q = p["q0"]
    b = B.SoilContact("clay")
    tip, _, J = B.kin(q, p)
    b.z_surf = tip[1] + 0.2
    for v in ([0.3, 0.4], [0.003, -0.004], [-0.3, 0.4]):
        qd = np.r_[0, np.linalg.lstsq(J, v, rcond=None)[0]]
        tau = b.step(np.r_[q, qd], -qd, p, 0.05)
        assert tau @ qd <= 0
        assert b.V == 0
    u = np.array([-0.6, 0.8])
    f = B.cutting_vector(u, 3, 4)
    assert np.linalg.norm(f) == pytest.approx(5)
    assert f @ u == pytest.approx(-3)


def test_valve_grid():
    from pathlib import Path

    s = Path("matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m").read_text()
    assert "stickValve.AtoTOrificeAreaVector = [1e-3; 3.0.^spoolPos(2:end)]" in s
