"""Lab B1: sanity checks of the model-based baselines (LQR, ADRC) in dx300sim/flex8dof_ctrl.py."""
import math

import numpy as np

from dx300sim import flex8dof_ctrl as C


def test_lqr_stable_and_close_to_pd_for_identity_weights():
    p = C.setup(payload_kg=C.PAYLOAD_FULL_KG)
    c = C.LQRBoom(p, q_e=1.0, q_w=1.0)
    assert np.all(np.abs(c.cl_poles) < 1.0)               # discrete closed loop is stable
    assert 0.5 < c.K[0] < 1.5 and 0.5 < c.K[1] < 1.5      # same order as the economical PD (0.8, 0.8)


def test_adrc_eso_tracks_constant_disturbance():
    """Ideal plant thdd = b0 u + f with constant f: the ESO's z3 must converge to f and the
    boom must settle on the target with zero steady-state error."""
    p = C.setup(payload_kg=C.PAYLOAD_FULL_KG)
    c = C.ADRCBoom(p, wc=1.7, wo_ratio=4.0)
    c.reset()
    f, dt, n_sub = -0.8, 0.05, 50
    th, w, target = 0.2, 0.0, 0.5
    for _ in range(int(20/dt)):
        u = c.feedback(np.array([0.0, th, 0.0, 0.0]), np.zeros(4), target - th, target)
        for _ in range(n_sub):                              # fine integration of the true plant
            a = c.b0*u + f; w += a*dt/n_sub; th += w*dt/n_sub
    assert abs(c.z[2] - f) < 0.05*abs(f)
    assert abs(th - target) < math.radians(0.1)
