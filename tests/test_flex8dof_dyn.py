"""Closed-form 8-DOF dynamics (dx300sim/flex8dof_dyn.py) == the verified numerical model."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'matlab', 'flex8dof'))
import check_forces_python as ref          # noqa: E402  numerical model, verified against MATLAB
from dx300sim import flex8dof_dyn as fd    # noqa: E402

P_DICT = ref.params()
P = fd.params_vector(P_DICT)
RNG = np.random.default_rng(0)


def states(n=50):
    for _ in range(n):
        q = np.deg2rad(RNG.uniform([-180, -47, -150, -150], [180, 59, -20, 30]))
        qd = RNG.uniform(-1.5, 1.5, 4)
        yield q, qd


def test_mass_matrix_matches():
    for q, _ in states():
        np.testing.assert_allclose(fd.M(q, P), ref.M(q, P_DICT), rtol=1e-12, atol=1e-6)


def test_gravity_matches():
    for q, _ in states():
        np.testing.assert_allclose(fd.G(q, P), ref.G(q, P_DICT), rtol=1e-12, atol=1e-6)


def test_coriolis_matches_finite_differences():
    for q, qd in states():
        np.testing.assert_allclose(fd.h(q, qd, P), ref.h(q, qd, P_DICT), rtol=1e-5, atol=1e-2)


def test_energy_identity():
    """Mdot - 2C skew-symmetry: qd . h == 0.5 qd . Mdot qd (power of Coriolis terms)."""
    for q, qd in states(20):
        e = 1e-7
        Mdot = (fd.M(q + e*qd, P) - fd.M(q - e*qd, P)) / (2*e)
        assert abs(qd @ fd.h(q, qd, P) - 0.5*qd @ Mdot @ qd) < 1e-3
