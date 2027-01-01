"""README assets for the boom study: benchmark chart and a GIF of the balanced PID.

Run from the repo root: python tools/readme_boom_assets.py
Chart values come from rl/13_benchmark.csv. The GIF runs the balanced PID
(residual = 0) on the boom plant with a full bucket, no randomisation.
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.animation import FuncAnimation, PillowWriter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "rl"))
import boom_env_real as R  # noqa: E402
import boom_env_real_robust as B  # noqa: E402

OUT = os.path.join(ROOT, "docs", "figures")
BLUE, GREY, ORANGE = "#1f5fbf", "#8a8a8a", "#d9730d"


def chart():
    d = pd.read_csv(os.path.join(ROOT, "rl", "13_benchmark.csv")).set_index("controller")
    rows = [  # key, label, colour, label offset in points
        ("economical", "PID, economical", BLUE, (6, -12)),
        ("balanced", "PID, balanced", BLUE, (-8, 8)),
        ("bc_1M", "BC", GREY, (-20, 6)),
        ("iql_1M", "IQL", GREY, (8, 6)),
        ("res_bal_w0.03", "SAC", ORANGE, (8, 4)),
        ("cql_1M", "CQL", GREY, (8, 4)),
        ("td3_100k", "TD3", ORANGE, (8, -4)),
        ("ppo_100k", "PPO", ORANGE, (-34, -4)),
    ]
    fig, ax = plt.subplots(figsize=(8, 4.8), dpi=150)
    near = {"economical", "balanced", "bc_1M", "iql_1M"}
    inset = ax.inset_axes([0.12, 0.34, 0.38, 0.42])
    for key, label, colour, off in rows:
        r = d.loc[key]
        x, y = r["mean_cm_mean"], r["E_mech_mean"]
        xe, ye = (None if np.isnan(r[c]) else r[c] for c in ("mean_cm_std", "E_mech_std"))
        for a in (ax, inset) if key in near else (ax,):
            a.errorbar(x, y, xerr=xe, yerr=ye, fmt="o", ms=7, color=colour, capsize=2, lw=1)
        (inset if key in near else ax).annotate(
            label, (x, y), textcoords="offset points", xytext=off, fontsize=9)
    inset.set_xlim(1.0, 3.6)
    inset.set_ylim(156, 171)
    inset.set_title("zoom: the four closest", fontsize=9)
    inset.tick_params(labelsize=7)
    inset.grid(alpha=0.25)
    ax.indicate_inset_zoom(inset, edgecolor="#999999")
    ax.set_xlabel("Mean boom-tip error [cm]  (lower is better)")
    ax.set_ylabel("Mechanical work per move [kJ]  (lower is better)")
    ax.set_title("DX300 boom: no learned controller beats the PID on both", loc="left")
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    fig.text(0.01, 0.01, "Simulation, 7,200 moves per controller and seed; bars: std over 3 seeds. "
             "All learners correct the balanced PID.\n"
             "SAC, TD3, PPO: 100k steps. BC, CQL, IQL: offline, 1M transitions.",
             fontsize=7, color="#555555")
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(OUT, "boom_benchmark.png"))


def simulate():
    env = B.BoomEnvRealRobust(w_energy=0.03, residual=True, randomize=False)
    theta, log = np.radians(-20.0), []
    for target in np.radians([35.0, -10.0, 20.0, -20.0]):
        env.reset(seed=0, options={"th0": theta, "target": target})
        for _ in range(80):  # 4 s per target
            env.step(np.array([0.0]))
            log.append((env.th, target))
        theta = env.th
    return np.degrees(np.array(log)), env.dt


def gif():
    log, dt = simulate()
    th, ref = log[:, 0], log[:, 1]
    t = np.arange(1, len(th) + 1) * dt
    length = R.L_BOOM_M
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(8, 3.4), dpi=100,
                                 gridspec_kw={"width_ratios": [1, 1.5]})
    a1.set_xlim(-0.8, 7.2)
    a1.set_ylim(-5.2, 5.8)
    a1.set_aspect("equal")
    a1.axis("off")
    a1.plot(0, 0, "ks", ms=9)
    (goal,) = a1.plot([], [], "--", color=ORANGE, lw=1.5)
    (boom,) = a1.plot([], [], "-o", color=BLUE, lw=6, ms=7)
    a2.plot(t, ref, "--", color=ORANGE, label="target")
    (line,) = a2.plot([], [], color=BLUE, lw=2, label="boom angle")
    a2.set_xlim(0, t[-1])
    a2.set_ylim(-30, 45)
    a2.set_xlabel("time [s]")
    a2.set_ylabel("angle [deg]")
    a2.legend(loc="upper right", frameon=False, fontsize=8)
    a2.spines[["top", "right"]].set_visible(False)
    fig.suptitle("DX300 boom under a PID controller (simulation, full bucket)", fontsize=11)
    fig.tight_layout()

    def frame(i):
        for artist, angle in ((goal, ref[i]), (boom, th[i])):
            a = np.radians(angle)
            artist.set_data([0, length * np.cos(a)], [0, length * np.sin(a)])
        line.set_data(t[: i + 1], th[: i + 1])
        return goal, boom, line

    anim = FuncAnimation(fig, frame, frames=range(0, len(th), 2))
    anim.save(os.path.join(OUT, "boom_pid.gif"), writer=PillowWriter(fps=10))
    frame(len(th) - 1)
    fig.savefig("/tmp/gif_last.png")
    err = length * np.radians(np.abs(th - ref)) * 100
    print("tip error at end of each move [cm]:", np.round(err[79::80], 2))


if __name__ == "__main__":
    chart()
    gif()
