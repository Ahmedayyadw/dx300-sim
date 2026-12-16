import numpy as np
import pytest

from tools.j1_hydraulic import envelope, power


def test_units_and_shared_power():
    assert power(300, 100, 1500) == pytest.approx(75)
    np.testing.assert_allclose(
        envelope(np.array([0.0, 100.0, 300.0]), 1500, 140, 150), [210, 210, 150]
    )


def test_nonphysical_reference():
    with pytest.raises(ValueError):
        envelope(np.array([10.0]), -1, 140, 150)
