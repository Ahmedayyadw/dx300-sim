"""Unshifted MATLAB linkage check and fixed-mass Simscape dump window."""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from dx300sim import flex8dof as F
from tools.j1_checks import CFG, setup, write
from tools.motion_review import force_kN, load, score
from tools.motion_timing import cylinder_work


def matched(t):
    _, ref, _, sim = setup("24_flex8dof_cycle_fast", CFG.swing_bar[0])
    return np.array(
        [ref.segment_at(s + 1e-9)["payload"] > 0 for s in np.floor(t / sim.dt + 1e-8) * sim.dt]
    )


def metrics(x, y):
    diff = np.abs(y - x)
    if not np.isfinite(diff).all():
        raise ValueError("Nonfinite error")
    return dict(rmse=np.sqrt(np.mean(diff**2)), mae=np.mean(diff), peak=diff.max())


def main():
    z = np.load("runs/j1_clay.npz")
    m = pd.read_csv("runs/j1_closure.csv")
    indexes = np.searchsorted(z["t"], m.t - 1e-9)
    np.testing.assert_allclose(z["t"][indexes], m.t, rtol=0, atol=1e-9)
    p = F.params(bucket_L=CFG.bucket_m)
    x = z["X"][indexes]
    rows = []
    fig, axes = plt.subplots(2, 3, figsize=(10, 5), layout="constrained")
    for i, (key, fn, closed) in enumerate(
        zip(
            ["boom", "arm", "bucket"],
            [F.boom_cyl, F.arm_cyl, F.bucket_cyl],
            [p["Lclosed"], p["pins_ab"]["L3_closed"], p["pins_ab"]["L4_closed"]],
        ),
        1,
    ):
        length, arm = np.array([fn(q, p) for q in x[:, i]]).T
        vel = arm * x[:, 4 + i]
        for name, ref, value in [
            ("old_mm", length, m[f"old{i}"]),
            ("aligned_mm", length, m[f"L{i}"]),
            ("speed_mm_s", vel, m[f"v{i}"]),
        ]:
            rows.append(dict(axis=key, quantity=name, **metrics(ref * 1000, value.values * 1000)))
        a, b = axes[:, i - 1]
        a.plot(np.rad2deg(x[:, i]), 1000 * (length - closed), color="#005674")
        a.axhline(1000 * p["cyl"][i - 1, 2], ls=":", color="grey")
        a.set(title=key.capitalize(), xlabel="Joint angle (deg)", ylabel="Extension (mm)")
        for prefix, label in [("old", "Previous"), ("L", "Aligned")]:
            b.plot(m.t, 1000 * (m[f"{prefix}{i}"] - length), label=label)
        b.set(xlabel="Clay cycle (s)", ylabel="Length error (mm)")
        b.legend(frameon=False, fontsize=8)
    for j, k in enumerate("xyz"):
        rows.append(
            dict(
                axis=k,
                quantity="tip_mm",
                **metrics(1000 * z["tip"][indexes, j], 1000 * m[k].values),
            )
        )
    fig.savefig("rl/j1_closure.pdf", metadata={"CreationDate": None})
    write("closure", rows)
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    ss = load("rl/j1_attached_motion.csv")
    _, ref, _, sim = setup("24_flex8dof_cycle_fast", CFG.swing_bar[0])
    sel = matched(py["t"]) & np.array(
        [
            ref.segment_at(np.floor(t / sim.dt + 1e-8) * sim.dt + 1e-9)["name"] == "dump"
            for t in py["t"]
        ]
    )
    t = py["t"][sel]
    assert t[-1] + 1 <= ss["t"][-1]
    out = []
    for i, (label, key) in enumerate(zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])):
        a = py[key + "_ext_mm"][sel]
        b = np.interp(t + 1, ss["t"], ss[key + "_ext_m"]) * 1000
        f = force_kN(py["py_p_" + label + "_bar"][sel], i)
        g = np.interp(t + 1, ss["t"], ss[key + "_F_N"]) * (2 if i == 0 else 1) / 1000
        wp, wn = cylinder_work(a, f)
        sp, sn = cylinder_work(b, g)
        out.append(
            dict(
                axis=label,
                n=len(t),
                start=t[0],
                end=t[-1],
                **score(f, g, a, b),
                speed_rmse_mm_s=metrics(np.gradient(a, t), np.gradient(b, t))["rmse"],
                force_mae_kN=metrics(f, g)["mae"],
                peak_error_kN=metrics(f, g)["peak"],
                py_net_kJ=wp - wn,
                ss_net_kJ=sp - sn,
            )
        )
    write("dump", out)


if __name__ == "__main__":
    main()
