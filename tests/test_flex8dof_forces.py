"""Fast forces() == verified numerical forces (check_forces_python), and the static check."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'matlab', 'flex8dof'))
import check_forces_python as ref   # noqa: E402
from dx300sim import flex8dof as F  # noqa: E402


def test_static_boom_foot_force_equals_weight():
    p = F.params(relief=False)
    x0 = np.concatenate([p['q0'], np.zeros(4), p['th0'], np.zeros(4)])
    R = F.forces(0.0, x0, p)[4]
    assert abs(R[0, 2] - p['m'].sum()*p['g']) < 1e-6*R[0, 2]


def test_forces_match_reference_at_random_states():
    p = F.params(relief=False); pr = ref.params()
    rng = np.random.default_rng(1)
    for _ in range(20):
        x = np.concatenate([np.deg2rad(rng.uniform([-90, -40, -120, -100], [90, 55, -40, 10])),
                            rng.uniform(-1, 1, 4), np.zeros(4), rng.uniform(-1, 1, 4)])
        x[8:12] = x[:4] + rng.uniform(-0.01, 0.01, 4)
        a = F.forces(0.0, x, p); b = ref.forces(0.0, x, ref.dyn(0.0, x, pr), pr)
        for u, v in zip(a, b):
            np.testing.assert_allclose(u, v, rtol=1e-4, atol=1e-3)


def test_boom_losses_off_by_default_and_flow_limit_active():
    p = F.params()
    assert p['boom_losses'] is False
    b, r, _, _ = p['cyl'][0]; AA = np.pi/4*b**2
    w_hi = p['Q']/AA/abs(F.boom_cyl(p['q0'][1], p)[1])
    assert F.boom_losses(p['q0'], 0.9*w_hi, p) < F.boom_losses(p['q0'], 1.1*w_hi, p) - 1e5


def test_payload_estimator_converges():
    from dx300sim import flex8dof_ctrl as C
    for payload in (0.0, 2286.0):
        p = C.setup(payload, boom_losses=True)
        c = C.EconomicalPD(p, estimator=True)
        s, tg = C.scenarios(7, 20)[0]
        m, _ = C.run_move(p, c, s, tg)
        assert abs(m['m_hat_end_kg'] - payload) < 50
