"""Use the actual Lab 25 sampled forces and retain gravity through dumping."""

import numpy as np

from tools.j1_checks import setup


def wrench():
    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    p, ref, _, sim = setup("24_flex8dof_cycle_fast", 275)
    t = np.arange(round(z["t"][-1] / sim.dt) + 1) * sim.dt
    n = len(z["Fr"])
    assert ref.segment_at(t[n - 1])["name"] == "dig" and ref.segment_at(t[n])["name"] != "dig"
    mass = np.where([ref.segment_at(s + 1e-9)["payload"] > 0 for s in t], z["m_s"][-1], 0.0)
    mass[:n] = z["m_s"]
    dl = np.array([z["tip_r"] - z["piv_r"], z["tip_z"] - z["piv_z"]]) * (1 - p["lc"][2] / p["L"][2])
    torque = dl[0] * z["Fz"] - dl[1] * z["Fr"]
    out = np.zeros((len(t), 4))
    out[:, 0] = t + 1
    out[:n, 1:] = np.column_stack((z["Fr"], z["Fz"], torque)) / 1000
    out[:, 2] -= mass * p["g"] / 1000
    return out


if __name__ == "__main__":
    np.savetxt("runs/j1_sand.csv", wrench(), delimiter=",", header="t,Fy,Fz,Tx", comments="")
