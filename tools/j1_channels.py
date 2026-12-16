"""Offline channel QA and ideal link-work limits. No hydraulic or battery efficiency assumed."""

import numpy as np
from scipy.integrate import trapezoid

from dx300sim import flex8dof as F
from tools.j1_checks import setup, write


def quality(rows, dt):
    if not np.allclose(np.diff(rows["t_s"]), dt, atol=1e-9, rtol=0):
        raise ValueError("Nonuniform or nonmonotone clock")
    return [
        (int(i), key)
        for key in rows.dtype.names
        if rows[key].dtype.kind in "fiu"
        for i in np.flatnonzero(~np.isfinite(rows[key]))
    ]


def dropout(rows, channel, index):
    if set(rows["source"]) != {"simulation"}:
        raise ValueError("Only inject into simulated inputs")
    copied = rows.copy()
    copied[channel][index] = np.nan
    return copied


if __name__ == "__main__":
    p, _, _, sim = setup("24_flex8dof_cycle_fast", 275)
    channels = np.genfromtxt(
        "rl/j1_virtual.csv", delimiter=",", names=True, dtype=None, encoding="utf8"
    )
    assert not quality(channels, sim.dt)
    z = np.load("runs/j1_clay.npz")
    t = z["t"]
    power = np.array([F.spring_torque(*x.reshape(4, 4), p) * x[4:8] / 1000 for x in z["X"]])
    pos = np.maximum(power, 0)
    neg = np.maximum(-power, 0)
    rows = []
    for key, P, N in zip(
        ["swing", "boom", "arm", "bucket", "sum"],
        [*pos.T, pos.sum(axis=1)],
        [*neg.T, neg.sum(axis=1)],
    ):
        rows.append(
            dict(
                axis=key,
                positive_kJ=trapezoid(P, t),
                negative_kJ=trapezoid(N, t),
                peak_negative_kW=max(N),
                simultaneous_kJ=trapezoid(np.minimum(N, pos.sum(axis=1)), t),
            )
        )
    write("link_work", rows)
