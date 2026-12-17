"""Offline equivalent wrench of a carried slender payload, world XYZ in CAD axes."""

import numpy as np

from tools.j1_checks import setup
from tools.j1_sand import wrench


def loads(mode="inertia"):
    if mode not in {"gravity", "translation", "inertia"}:
        raise ValueError(mode)
    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    p, _, _, sim = setup("24_flex8dof_cycle_fast", 275)
    t = z["t"]
    s = z["q"][:, 0]
    angle = z["q"][:, 1:].sum(axis=1)
    direction = np.column_stack((-np.sin(s), np.cos(s), np.zeros_like(s)))
    axis = np.column_stack((np.cos(s), np.sin(s), np.zeros_like(s)))
    n = direction * np.cos(angle)[:, None]
    n[:, 2] = np.sin(angle)
    tip = z["tip"][:, [1, 0, 2]].copy()
    tip[:, 0] *= -1
    length = p["L"][2]
    com = tip - (length - p["lc"][2]) * n
    k = np.floor(t / sim.dt + 1e-8).astype(int)
    held = wrench()[k]
    mass = -held[:, 2] * 1000 / p["g"]
    dig = k < len(z["m_s"])
    mass[dig] = z["m_s"][k[dig]]

    def acc(y):
        return np.gradient(np.gradient(y, t, axis=0), t, axis=0)

    if mode == "gravity":
        mass[:] = 0
    force = direction * held[:, 1, None] - mass[:, None] * acc(com) / 1000
    force[:, 2] += held[:, 2]
    if mode == "translation":
        mass[:] = 0
    moment = axis * held[:, 3, None] - mass[:, None] * length**2 / 12000 * np.cross(n, acc(n))
    return np.column_stack((t + 1, force, moment))


if __name__ == "__main__":
    import sys

    for case in sys.argv[1:] or ["inertia"]:
        np.savetxt(
            f"runs/j1_{case}.csv",
            loads(case),
            delimiter=",",
            header="t,Fx,Fy,Fz,Tx,Ty,Tz",
            comments="",
        )
