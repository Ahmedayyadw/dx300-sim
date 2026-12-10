"""Pin reaction split: main pin + cylinder = joint resultant of forces(), and geometry checks."""
import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P


def states(n=20):
    rng = np.random.default_rng(3); p = F.params()
    for _ in range(n):
        x = np.concatenate([np.deg2rad(rng.uniform([-30, -40, -110, -90], [30, 55, -50, 0])),
                            rng.uniform(-0.5, 0.5, 4), np.zeros(4), rng.uniform(-0.5, 0.5, 4)])
        x[8:12] = x[:4] + rng.uniform(-0.01, 0.01, 4)
        yield p, x


def test_design_pose_reproduces_simscape_pins():
    q = np.array([0.0, P.REF['boom'], P.REF['arm'] - P.REF['boom'], P.REF['bucket'] - P.REF['arm']])
    pos = P.pin_positions(q)
    for k in ('B1', 'B2', 'B3', 'C1', 'C2', 'C3', 'C4', 'D1', 'E1'):
        np.testing.assert_allclose(pos[k], P._P[k] - P._P['A1'], atol=1e-9)


def test_split_adds_up_to_joint_resultants():
    for p, x in states():
        f = P.pin_forces(0.0, x, p)
        np.testing.assert_allclose(f['A'] + f['boom_cyl'], f['resultant'][0], rtol=1e-9, atol=1e-6)
        np.testing.assert_allclose(f['B3'] + f['arm_cyl'], f['resultant'][1], rtol=1e-9, atol=1e-6)
        np.testing.assert_allclose(f['C4'] + f['link_D1'], f['resultant'][2], rtol=1e-9, atol=1e-6)


def test_cylinder_force_magnitudes():
    for p, x in states(5):
        f = P.pin_forces(0.0, x, p)
        for k, i in (('boom_cyl', 0), ('arm_cyl', 1), ('bkt_cyl', 2)):
            assert abs(np.linalg.norm(f[k]) - abs(f['cyl_force'][i])) < 1e-6*max(1.0, abs(f['cyl_force'][i]))


def test_static_moment_balance_boom_and_bucket():
    """At rest, moments about the boom foot (boom) and the bucket pin (bucket) close. The arm keeps a
    ~1 kN m residual: Simscape arm pins span 2.970 m, the model arm is the official 3.10 m."""
    import math
    from dx300sim import flex8dof_dyn as fd
    p = F.params(); q = p['q0']
    th = q + np.linalg.solve(F.kvec(q, p), fd.G(q, p['P']))
    x = np.concatenate([q, np.zeros(4), th, np.zeros(4)])
    f = P.pin_forces(0.0, x, p); pos = P.pin_positions(q)
    cr = lambda r, v: r[0]*v[1] - r[1]*v[0]
    ph = np.cumsum(q[1:]); g = np.array([0.0, -p['g']])
    G1 = p['lc'][0]*np.array([math.cos(ph[0]), math.sin(ph[0])])
    Mb = cr(pos['B1'], f['boom_cyl']) + cr(pos['B2'], -f['arm_cyl']) + cr(pos['B3'], -f['B3']) + cr(G1, p['m'][0]*g)
    G3 = pos['C4'] + p['lc'][2]*np.array([math.cos(ph[2]), math.sin(ph[2])])
    Mk = cr(pos['D1'] - pos['C4'], f['link_D1']) + cr(G3 - pos['C4'], p['m'][2]*g)
    assert abs(Mb) < 50 and abs(Mk) < 1
