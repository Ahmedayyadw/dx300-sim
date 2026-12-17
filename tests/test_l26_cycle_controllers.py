"""Lab 26: the cycle tracking forms of the B1 LQR / ADRC (dx300sim/flex8dof_cycle.CycleLQR / CycleADRC)."""
import numpy as np

from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import flex8dof_dyn as fd


def _state(q):
    return np.concatenate([q, np.zeros(4), q, np.zeros(4)])


def test_on_reference_at_rest_commands_only_gravity():
    p = C.setup(payload_kg=0.0, relief=True, boom_losses=True)
    q = np.radians([0.0, -5.0, -60.0, 0.0]); x = _state(q); G = fd.G(q, p['P'])[1]
    for ctrl in (Y.CycleLQR(p), Y.CycleADRC(p)):
        for _ in range(5):                                  # ADRC: ESO stays at rest, z3 = 0
            tau = ctrl.boom(x, q, np.zeros(4), p)
        assert abs(tau - G) < 1e-6*abs(G)


def test_lqr_gains_match_b1_design():
    p = C.setup(payload_kg=0.0)
    assert np.allclose(Y.CycleLQR(p, q_e=3.0, q_w=1.0).K, C.LQRBoom(p, q_e=3.0, q_w=1.0).K)


def test_tracking_error_pushes_boom_towards_reference():
    p = C.setup(payload_kg=0.0)
    q = np.radians([0.0, 10.0, -60.0, 0.0]); x = _state(q); G = fd.G(q, p['P'])[1]
    up = q.copy(); up[1] += np.radians(2.0)
    for ctrl in (Y.CycleLQR(p), Y.CycleADRC(p)):
        assert ctrl.boom(x, up, np.zeros(4), p) > G           # reference above -> more lifting torque
