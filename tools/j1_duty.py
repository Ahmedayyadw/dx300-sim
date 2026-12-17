"""Compare simulated cylinder travel and shaft demand under the same command schedule."""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from omegaconf import OmegaConf

from tools.j1_checks import write


def excess(t, shaft, limit):
    """Positive area above a reference using linear interpolation on each segment."""
    t = np.asarray(t, float)
    y = np.asarray(shaft, float) - limit
    if t.ndim != 1 or t.shape != y.shape or not np.isfinite([t, y]).all() or np.any(np.diff(t) < 0):
        raise ValueError("Invalid power series")
    a, b = np.minimum(y[:-1], y[1:]), np.maximum(y[:-1], y[1:])
    mean = np.maximum(a + b, 0) / 2
    cross = (a < 0) & (b > 0)
    mean[cross] = b[cross] ** 2 / (2 * (b[cross] - a[cross]))
    return np.dot(mean, np.diff(t))


def main():
    cfg = OmegaConf.load("configs/j1_pump.yaml")
    trace = pd.read_csv("runs/j1_displacement.csv")
    for side in ("left_rpm", "right_rpm"):
        np.testing.assert_allclose(trace[side], cfg.graph_rpm)
    rows = []
    for ps in cfg.graph_PS:
        limit = ps * 0.73549875
        rows.append(
            dict(
                rpm=cfg.graph_rpm,
                assumed_PS=ps,
                kW=limit,
                excess_kJ=excess(trace.t_s, trace.shaft_kW, limit),
            )
        )
    write("graph", rows)
    demo = pd.read_csv("rl/j1_fluids.csv").iloc[0]
    peaks = [demo.shaft_peak_kW]
    energy = [demo.shaft_net_kJ]
    cases = ["fluids_backup", "displacement", "rated", "bound"]
    for case in cases[1:]:
        row = pd.read_csv(f"rl/j1_{case}.csv").iloc[0]
        peaks.append(row.peak_kW)
        energy.append(row.net_kJ)
    travel = (
        pd.read_csv("rl/j1_port_work.csv")
        .pivot(index="scenario", columns="axis", values="travel_mm")
        .loc[cases]
    )
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(9, 3.1), layout="constrained", sharey=True)
    y = np.arange(len(cases))
    for ax, values, title in [
        (a, peaks, "Peak shaft power (kW)"),
        (b, np.array(energy) / 1000, "Net shaft work (MJ)"),
    ]:
        ax.barh(y, values, color="#245e76", height=0.48)
        ax.set_title(title, fontsize=10)
    a.axvline(cfg.rated_PS * 0.73549875, color="#a94117", ls="--", label="Rated at 1900 rpm")
    a.legend(frameon=False, fontsize=8, loc="lower right")
    a.set_yticks(y, ["Demo · 1500", "140 cc · 1500", "140 cc · 1900", "Bound · 1900"])
    a.invert_yaxis()
    a.set_ylabel("Pump setting · rpm")
    for i, (axis, color) in enumerate(
        zip(["Boom", "Stick", "Bucket"], ["#245e76", "#ad471d", "#658238"])
    ):
        c.barh(y + (i - 1) * 0.22, travel[axis] / 1000, height=0.20, color=color, label=axis)
    c.legend(frameon=False, fontsize=7, loc="lower right")
    c.set_title("Total cylinder travel (m)", fontsize=10)
    for ax in (a, b, c):
        ax.grid(axis="x", alpha=0.2)
        ax.set_axisbelow(True)
    fig.savefig("rl/j1_duty.pdf", metadata={"CreationDate": None})


if __name__ == "__main__":
    main()
