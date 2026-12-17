import numpy as np
import pytest

from tools.j1_duty import excess


def test_integrate_crossings_without_cancelling_deficits():
    assert excess([0, 1, 3], [0, 2, 0], 1) == pytest.approx(0.75)
    assert excess([0, 1, 1, 3], [1, 1, 3, 3], 1) == pytest.approx(4)
    for t in ([0, 2, 1], [0, np.nan, 2]):
        with pytest.raises(ValueError):
            excess(t, [1, 2, 3], 1)
