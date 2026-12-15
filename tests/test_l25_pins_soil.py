"""Lab 25: the soil force on the bucket tip enters the pin loads (dx300sim/flex8dof_pins.py)."""
import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_dyn as fd
from dx300sim import flex8dof_pins as P


def _static_state(p, tau_ext):
    """Equilibrium state: springs carry gravity minus the external torques, no motion (qdd = 0)."""
    q = np.radians([0.0, -5.0, -90.0, -40.0])
    th = q + np.linalg.solve(F.kvec(q, p), fd.G(q, p['P']) - tau_ext)
    return np.concatenate([q, np.zeros(4), th, np.zeros(4)])


def test_no_soil_unchanged():
    p = F.params(); x = _static_state(p, np.zeros(4))
    a = P.pin_forces(0.0, x, p); assert np.allclose(a['soil_tip'], 0.0)
    pz = dict(p, tau_ext=np.zeros(4)); b = P.pin_forces(0.0, x, pz)
    for k in ('A', 'B3', 'C4', 'boom_cyl', 'arm_cyl', 'bkt_cyl'):
        np.testing.assert_allclose(a[k], b[k], rtol=0, atol=1e-9)


def test_static_tip_force_balance():
    """Whole front, static: R_A + F_boomcyl + F_soil = sum m (a - g)  ->  adding F_soil changes R_A + F_B1 by -F."""
    p = F.params(); Fs = np.array([-60e3, 25e3])               # soil pushes the tip back and up
    x0 = _static_state(p, np.zeros(4)); a = P.pin_forces(0.0, x0, p)
    q = x0[:4]; tau = np.concatenate([[0.0], P.tip_jacobian(q, p).T @ Fs])
    p1 = dict(p, tau_ext=tau); x1 = _static_state(p1, tau)
    np.testing.assert_allclose(F.dyn(0.0, x1, p1)[4:8], 0.0, atol=1e-8)     # really static
    b = P.pin_forces(0.0, x1, p1)
    np.testing.assert_allclose(b['soil_tip'], Fs, rtol=1e-9)                # recovered from tau_ext
    np.testing.assert_allclose((b['A'] + b['boom_cyl']) - (a['A'] + a['boom_cyl']), -Fs, atol=1e-6)
    p2 = dict(p1, F_tip_ext=Fs); c = P.pin_forces(0.0, x1, p2)              # explicit force: same result
    np.testing.assert_allclose(c['A'], b['A'], atol=1e-6)
