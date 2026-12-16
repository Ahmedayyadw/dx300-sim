import numpy as np
import pytest

from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from tools.j1_ablation import replay


def test_static_equilibrium_and_corrupt_history():
    p = C.setup(C.PAYLOAD_FULL_KG)
    x = np.zeros((2, 2, 16))
    s = np.full((2, 2), D.G(x[0, 0, :4], p["P"])[1])
    t = np.array([[0, 0.05], [0.05, 0.1]])
    m = replay(t, x, s, p, False)
    np.testing.assert_allclose(m, C.PAYLOAD_FULL_KG)
    with pytest.raises(ValueError):
        replay(t * 2, x, s, p, False)
