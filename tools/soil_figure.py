"""Plot measured simulation samples only. No surface fits, smoothing or extrapolation."""

import csv
from itertools import product
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402


def read_grid(path):
    data = {}
    with path.open() as f:
        for row in csv.DictReader(f):
            if row.pop("case") != "grid":
                continue
            key = tuple(float(row[k]) for k in ("c_kPa", "phi_deg", "dt_s"))
            if key in data:
                raise ValueError("Duplicate grid cell")
            data[key] = row
    axes = [sorted(set(x)) for x in zip(*data)]
    if not data or set(product(*axes)) != set(data):
        raise ValueError("Missing grid cell")
    return data, axes


def main():
    prefix = Path("rl/28_soil_sensitivity")
    data, (cohesions, angles, periods) = read_grid(prefix.with_suffix(".csv"))
    colors = ["#33658a", "#00876c", "#c44f00", "#743885"]
    markers = ["o", "s", "^", "D"]
    panels = [
        ("contact_kN", "Peak contact force (kN)"),
        ("dig_arm_bar", "Peak arm pressure (bar)"),
        ("dig_B3_kN", "Peak B3 reaction (kN)"),
        ("dig_arm_max_deg", "Peak arm error (°)"),
        ("mass_kg", "Collected mass (kg)"),
        ("cycle_drive_kJ", "Cycle drive work (kJ)"),
    ]
    plt.rcParams.update(
        {
            "font.size": 8,
            "pdf.fonttype": 42,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#58626c",
        }
    )
    fig, axs = plt.subplots(2, 3, figsize=(7.4, 4.6), sharex=True)
    for i, (ax, (key, title)) in enumerate(zip(axs.flat, panels, strict=True)):
        ax.set_title(f"({chr(97+i)})  {title}", loc="left", fontsize=8.5, pad=7)
        ax.grid(axis="y", lw=0.45, color="#dfe4e9")
        ax.set_axisbelow(True)
        ax.set_xticks(angles)
        ax.margins(x=0.06, y=0.12)
        if i >= 3:
            ax.set_xlabel("Internal friction angle (°)")
        for c, color, m in zip(cohesions, colors, markers, strict=True):
            for dt, ls in zip(periods, ["-", "--"], strict=True):
                y = [float(data[c, angle, dt][key]) for angle in angles]
                ax.plot(
                    angles,
                    y,
                    ls,
                    color=color,
                    lw=1.1,
                    marker=m if ls == "-" else None,
                    ms=3.8,
                    mfc="white",
                    mew=1,
                )
    legend = [
        Line2D([], [], color=color, marker=m, ms=4, mfc="white", label=f"c = {c:g} kPa")
        for c, color, m in zip(cohesions, colors, markers, strict=True)
    ]
    legend += [
        Line2D([], [], color="#303840", ls=ls, label=f"{dt*1000:g} ms")
        for dt, ls in zip(periods, ["-", "--"], strict=True)
    ]
    fig.legend(
        handles=legend, ncol=len(legend), loc="upper center", frameon=False, columnspacing=1.25
    )
    fig.tight_layout(rect=(0, 0, 1, 0.93), w_pad=1.25, h_pad=1.6)
    fig.savefig(prefix.with_suffix(".pdf"), metadata={"CreationDate": None})
    fig.savefig(prefix.with_suffix(".png"), dpi=450)
    plt.close(fig)


if __name__ == "__main__":
    main()
