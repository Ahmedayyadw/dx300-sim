"""Unshifted lift and swing check with a fixed sand mass in the CAD body."""

import matplotlib.pyplot as plt
import numpy as np

from tools.j1_checks import setup, write
from tools.motion_review import force_kN, load, score
from tools.motion_timing import cylinder_work


def window(t):
    _, ref, _, sim = setup("24_flex8dof_cycle_fast", 275)
    samples = np.floor(t / sim.dt + 1e-8) * sim.dt
    return np.array([ref.segment_at(s + 1e-9)["name"] == "lift_swing" for s in samples])


def compare():
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    ss = load("rl/j1_attached_motion.csv")
    selected = window(py["t"])
    t = py["t"][selected]
    assert ss["t"][0] == 0 and ss["t"][-1] >= t[-1] + 1
    rows = []
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(7, 6), layout="constrained")
    for i, (label, key) in enumerate(zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])):
        a = py[key + "_ext_mm"][selected]
        b = np.interp(t + 1, ss["t"], ss[key + "_ext_m"]) * 1000
        f = force_kN(py["py_p_" + label + "_bar"][selected], i)
        g = np.interp(t + 1, ss["t"], ss[key + "_F_N"]) * (2 if i == 0 else 1) / 1000
        wp, wn = cylinder_work(a, f)
        sp, sn = cylinder_work(b, g)
        rows.append(
            dict(
                axis=label,
                n=len(t),
                start_s=t[0],
                end_s=t[-1],
                **score(f, g, a, b),
                py_pos_kJ=wp,
                ss_pos_kJ=sp,
                py_neg_kJ=wn,
                ss_neg_kJ=sn
            )
        )
        ax = axes[i]
        ax.plot(t, f, color="#005575", label="Python")
        ax.plot(t, g, color="#be481c", ls="--", lw=1, label="Simscape")
        ax.set_ylabel(label.capitalize() + " (kN)")
        ax.grid(alpha=0.2)
    axes[0].legend(ncol=2, frameon=False)
    axes[-1].set_xlabel("Cycle time (s)")
    fig.suptitle("Sand lift and swing   /   Prescribed motion, fixed CAD payload")
    fig.savefig("rl/j1_attached.pdf", metadata={"CreationDate": None})
    write("attached", rows)


if __name__ == "__main__":
    compare()
