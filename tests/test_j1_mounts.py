import numpy as np
import pytest

from dx300sim import flex8dof as F


def test_mount_exchange(tmp_path):
    from tools.j1_mounts import export

    path = tmp_path / "pins.csv"
    p, q = export(path)
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8")
    pos = {key: np.array([r, z]) for key, r, z in data}
    np.testing.assert_allclose(pos["D2"], F.tip(q, p))
    for a, b, i in [("B3", "A1", 0), ("C4", "B3", 1), ("D2", "C4", 2)]:
        assert np.linalg.norm(pos[a] - pos[b]) == pytest.approx(p["L"][i])
    for a, b, i, fn in [
        ("B1", "A2", 1, F.boom_cyl),
        ("C1", "B2", 2, F.arm_cyl),
        ("E1", "C2", 3, F.bucket_cyl),
    ]:
        assert np.linalg.norm(pos[a] - pos[b]) == pytest.approx(fn(q[i], p)[0])
    with pytest.raises(FileExistsError):
        export(path)
