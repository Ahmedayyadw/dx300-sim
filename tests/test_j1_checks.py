import pytest

from tools.j1_checks import settings


def test_fix2_pressure_pair():
    assert settings() == pytest.approx([275, 269.7])
