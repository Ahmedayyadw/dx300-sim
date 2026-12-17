"""Paired changes. Descriptive stress tests, no independent population inference."""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from tools.j1_checks import write


def main():
    d = pd.read_csv("rl/j1_matrix.csv")
    keys = ["controller", "move", "variant", "noise_sd", "lc_factor"]
    a = d.query("mode=='raw'").set_index(keys).sort_index()
    b = d.query("mode=='weighted'").set_index(keys).sort_index()
    assert a.index.is_unique and a.index.equals(b.index) and len(a) == 42
    fields = [
        "rms_estimate_error_kg",
        "post_rms_kg",
        "tip_error_cm",
        "absolute_boom_work_kJ",
        "overshoot_deg",
        "settled_s",
        "command_rms_kNm",
        "command_clip_s",
    ]
    delta = b[fields] - a[fields]
    assert np.isfinite(delta.values).all()
    rows = []
    for k in fields:
        rows.append(
            dict(
                metric=k,
                raw_mean=a[k].mean(),
                weighted_mean=b[k].mean(),
                lower=int((delta[k] < 0).sum()),
                equal=int((delta[k] == 0).sum()),
                higher=int((delta[k] > 0).sum()),
                min_delta=delta[k].min(),
                max_delta=delta[k].max(),
            )
        )
    write("paired", rows)
    fig, axes = plt.subplots(2, 2, figsize=(8, 6.5), layout="constrained")
    for ax, k, title in zip(
        axes.flat,
        fields,
        [
            "Mass RMSE (kg)",
            "Mass RMSE from 5 s (kg)",
            "Final boom-tip error (cm)",
            "Absolute boom work (kJ)",
        ],
    ):
        bound = max(a[k].max(), b[k].max()) * 1.05
        ax.plot([0, bound], [0, bound], ls="--", lw=0.8, color="#516471")
        for c, marker, color in zip(
            ("pd", "lqr", "adrc"), ("o", "^", "s"), ("#00675e", "#bc5123", "#2c58a4")
        ):
            ax.scatter(
                a.loc[c, k],
                b.loc[c, k],
                s=23,
                facecolors="none",
                edgecolors=color,
                marker=marker,
                label=c.upper(),
            )
        ax.set(xlim=(0, bound), ylim=(0, bound), xlabel="Historical", ylabel="Weighted")
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=0.15)
    axes[0, 0].legend(frameon=False, fontsize=8, loc="upper left")
    fig.suptitle("Two B1 moves   /   42 paired stress cases", fontsize=12)
    fig.savefig("rl/j1_paired.pdf", metadata={"CreationDate": None})


if __name__ == "__main__":
    main()
