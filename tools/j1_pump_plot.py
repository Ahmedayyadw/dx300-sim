"""Plot the complete plant scenario on its native solver grid after j1_pump_log."""

import csv

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import trapezoid


def main():
    data = np.genfromtxt("runs/j1_pump_trace.csv", names=True, delimiter=",")
    with open("rl/j1_fluids.csv") as f:
        metrics = next(csv.DictReader(f))
    t = data["t_s"]
    shaft = data["shaft_kW"]
    # 950106-00075E, SP002026 p.17. Metric horsepower, gross reference only.
    rated = 200 * 0.73549875
    setting = float(metrics["pump_setting_bar"])
    assert np.all(np.diff(t) >= 0) and np.isclose(t[-1], float(metrics["duration_s"]))
    np.testing.assert_allclose(trapezoid(shaft, t), float(metrics["shaft_net_kJ"]))
    excess = trapezoid(np.maximum(shaft - rated, 0), t)
    blue, orange, ink = "#006990", "#bb4922", "#1b2b39"
    plt.rcParams.update(
        {
            "pdf.fonttype": 42,
            "font.size": 9,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "path.simplify": False,
        }
    )
    fig, (a, b) = plt.subplots(2, 1, figsize=(7.2, 4.8), sharex=True, layout="constrained")
    for key, color in [("left", blue), ("right", orange)]:
        a.plot(t, data[key + "_bar"], lw=1, color=color, label=key.capitalize())
    a.axhline(setting, lw=1, ls="--", color=ink, label=f"Setting {setting:.1f} bar")
    a.set(ylabel="Pump Δp (bar)", xlim=(0, t[-1]))
    a.set_title("a   Pump pressure rise", loc="left", weight="bold", fontsize=10, pad=12)
    b.fill_between(
        t, rated, np.maximum(rated, shaft), color="#f3bf9e", label=f"Excess {excess:.0f} kJ"
    )
    b.plot(t, shaft, lw=1, color=blue, label="Both shafts")
    b.axhline(rated, lw=1, color=ink, ls="--", label=f"Rated {rated:.1f} kW")
    b.set(ylabel="Power (kW)", xlabel="Simulation time (s)")
    b.set_title("b   Shaft demand", loc="left", weight="bold", fontsize=10, pad=12)
    for ax in (a, b):
        ax.legend(
            loc="lower right",
            bbox_to_anchor=(1.02, 1),
            ncol=3,
            frameon=False,
            fontsize=8,
            columnspacing=1,
        )
        ax.grid(axis="y", alpha=0.24)
    fig.suptitle(
        "Simscape Fluids   /   Built-in digging cycle   /   Uncalibrated plant", fontsize=11
    )
    fig.savefig("rl/j1_pump.pdf")


if __name__ == "__main__":
    main()
