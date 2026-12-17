"""Independent balance checks, without changing historical benchmark settings."""

import numpy as np
import pytest

from dx300sim import bucket_soil, flex8dof, flex8dof_ctrl, flex8dof_cycle, flex8dof_dyn


def test_penetration_opposes_motion_and_requires_positive_actuator_work():
    ref = flex8dof_cycle.Reference(
        [{"q_deg": [0, 0, -60, 0]}, {"name": "dig", "q_deg": [0, -1, -60, 0], "payload": 0}],
        [1] * 4,
        [1] * 4,
    )
    p = flex8dof.params()
    # Zero width isolates teeth from cutting, collection and payload.
    out = bucket_soil.dig_forces(ref, p, "sand", width=0)
    i = len(out["t"]) // 2
    q, v = ref(out["t"][i])
    speed = np.linalg.norm(bucket_soil.kin(q, p)[2] @ v[1:])
    power = (out["tau_boom"][i] - flex8dof_dyn.G(q, p["P"])[1]) * v[1]
    assert power == pytest.approx(speed * out["F_pen"][i])
    assert power > 0


@pytest.mark.parametrize("sign", [-1, 1])
def test_signed_relief_cap_including_negative_moment_arms(sign):
    p = dict(flex8dof.params(), relief_cap=True)
    q = p["q0"]
    lo, hi = flex8dof.relief_limits(q, p)
    limit = hi if sign > 0 else lo
    th = q + np.linalg.solve(flex8dof.kvec(q, p), 1.2 * limit)
    x = np.r_[q, np.zeros(4), th, np.zeros(4)]
    s, _, pressures, swing, _ = flex8dof.forces(0, x, p)
    np.testing.assert_allclose(s, limit)
    np.testing.assert_allclose(abs(pressures), p["relief"])
    assert abs(swing) == pytest.approx(p["relief_swing"])
    p["relief_cap"] = False
    np.testing.assert_allclose(flex8dof.forces(0, x, p)[0], 1.2 * limit)


def test_discrete_lqr_against_control():
    control = pytest.importorskip("control")
    ctrl = flex8dof_ctrl.LQRBoom(flex8dof_ctrl.setup(), q_e=3, q_w=1)
    sys = control.ss([[0, 1], [0, 0]], [[0], [ctrl.k_ref / ctrl.J]], np.eye(2), np.zeros((2, 1)))
    disc = control.c2d(sys, ctrl.dt, "zoh")
    gain, _, poles = control.dlqr(disc, np.diag([3.0, 1.0]), np.eye(1))
    np.testing.assert_allclose(ctrl.K, gain.ravel())
    assert max(abs(poles)) < 1


def test_b1_paired_cases_and_both_pressure_directions():
    import csv
    from pathlib import Path

    reference = None
    relief = flex8dof.params()["relief"] / 1e5
    for name, violations in [("pd", 42), ("lqr", 157), ("adrc", 42)]:
        for suffix in ("", "_cap"):
            with Path(f"rl/b1_{name}_new100_variants{suffix}.csv").open() as f:
                rows = list(csv.DictReader(f))
            keys = [(r["variant"], r["move"], r["start_deg"], r["target_deg"]) for r in rows]
            assert len(set(keys)) == len(rows) == 400
            if reference is None:
                reference = sorted(keys)
            assert sorted(keys) == reference
            peaks = [
                max(abs(float(r[k])) for k in ("p_boom_max_bar", "p_boom_min_bar")) for r in rows
            ]
            assert np.count_nonzero(np.array(peaks) > relief + 1e-6) == (
                0 if suffix else violations
            )
