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
    p = F.params(relief=False, foot=(0.60, 2.00)); p['arm_bucket_pins'] = False; pr = ref.params()   # reference port: old foot
    rng = np.random.default_rng(1)
    for _ in range(20):
        x = np.concatenate([np.deg2rad(rng.uniform([-90, -40, -120, -100], [90, 55, -40, 10])),
                            rng.uniform(-1, 1, 4), np.zeros(4), rng.uniform(-1, 1, 4)])
        x[8:12] = x[:4] + rng.uniform(-0.01, 0.01, 4)
        a = F.forces(0.0, x, p); b = ref.forces(0.0, x, ref.dyn(0.0, x, pr), pr)
        for u, v in zip(a, b):
            np.testing.assert_allclose(u, v, rtol=1e-4, atol=1e-3)


def test_boom_losses_off_by_default_and_flow_limit_active():
    p = F.params(); assert p['arm_bucket_pins'] is True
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


def test_arm_bucket_pins_geometry():
    """Step 5 geometry: reference pose gives the Simscape cylinder lengths, mid-stroke there,
    and the relief limits put head-side pushing on the right torque sign."""
    p = F.params(); p['arm_bucket_pins'] = True
    g = p['pins_ab']
    L3, a3 = F.arm_cyl(g['q3_ref'], p); L4, a4 = F.bucket_cyl(g['q4_ref'], p)
    assert abs(L3 - 3.862) < 1e-3 and abs(L4 - 2.240) < 1e-3
    assert abs(L3 - g['L3_closed'] - p['cyl'][1, 2]/2) < 1e-9
    q = p['q0']; tmin, tmax = F.relief_limits(q, p); arms = F.cyl_arms(q, p)
    b, r = p['cyl'][1, :2]; AA = np.pi/4*b**2; AB = AA - np.pi/4*r**2
    assert arms[1] < 0 and abs(tmax[2] - p['relief']*AB*abs(arms[1])) < 1e-6
    assert abs(tmin[2] + p['relief']*AA*abs(arms[1])) < 1e-6


def test_tabulated_geometry_matches_exact():
    p = F.params()
    rng = np.random.default_rng(2)
    for _ in range(200):
        q3 = p['pins_ab']['q3_ref'] + np.radians(rng.uniform(-60, 60))
        q4 = p['pins_ab']['q4_ref'] + np.radians(rng.uniform(-60, 40))
        for j, fn, qj in ((1, F.arm_cyl, q3), (2, F.bucket_cyl, q4)):
            L, a = fn(qj, p); Lt, at = F.cyl_tab(j, qj, p)
            assert abs(Lt - L) < 1e-6 and abs(at - a) < 2e-4
