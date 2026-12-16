"""Screen the deterministic mechanical subset before L28. No SAC or pump estimates."""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from tools.j1_checks import CFG

KINDS = ["pd", "lqr", "adrc", "ct"]


def compare(rows):
    keys = ["soil", "controller", "output_ms"]
    grid = pd.MultiIndex.from_product([CFG.soils, KINDS, np.array(CFG.fine_s) * 1000], names=keys)
    actual = rows.set_index(keys)
    if not actual.index.is_unique or not actual.index.sort_values().equals(grid.sort_values()):
        raise ValueError("Missing, extra or duplicate controller cases")
    if not np.isfinite(rows.select_dtypes("number")).all().all():
        raise ValueError("Missing or nonfinite cycle metric")
    if not (rows.setting_bar.eq(CFG.swing_bar[0]) & rows.objective.eq("total")).all():
        raise ValueError("Inconsistent relief setting or soil objective")
    if not (rows.error_pct.between(0, 1) & rows.passed.eq(True)).all():
        raise ValueError("Check the 1% mechanical balance first")
    if rows.groupby("soil")[["payload_kg", "peak_soil_kN"]].nunique().ne(1).any().any():
        raise ValueError("Different digging conditions")
    fine = actual.loc[grid].xs(grid.levels[2].min(), level="output_ms").reset_index()
    for col in ["drive_kJ", "peak_boom_deg", "peak_B3_kN", "peak_A_kN"]:
        pd_ref = fine[fine.controller.eq("pd")].set_index("soil")[col]
        fine["delta_" + col] = fine[col] - fine.soil.map(pd_ref)
    return fine


def main():
    frame = compare(pd.concat([pd.read_csv(f"rl/j1_{k}.csv") for k in ("l26", "ct")]))
    fig, axes = plt.subplots(1, 3, figsize=(8.3, 3.3), layout="constrained")
    for ax, (soil, group) in zip(axes, frame.groupby("soil", sort=False)):
        for row, color, marker in zip(
            group.itertuples(), ["#314e66", "#bc491b", "#6d7726", "#584499"], ["o", "^", "s", "D"]
        ):
            ax.scatter(row.peak_boom_deg, row.delta_drive_kJ, color=color, marker=marker)
            ax.annotate(
                row.controller.upper(),
                (row.peak_boom_deg, row.delta_drive_kJ),
                xytext=(-3, 7),
                textcoords="offset points",
                ha="right",
                fontsize=8,
            )
        ax.set_title(f"{soil.capitalize()} · {group.payload_kg.iloc[0]:.0f} kg")
        ax.set_xlim(0, 1.1 * frame.peak_boom_deg.max())
        ax.set_ylim(frame.delta_drive_kJ.min() - 2, frame.delta_drive_kJ.max() + 4)
        ax.axhline(0, color="grey", ls="--", lw=0.7)
        ax.grid(alpha=0.2)
    axes[0].set_ylabel("Drive work minus PD (kJ)")
    fig.supxlabel("Peak absolute boom error (degrees)", fontsize=10)
    fig.savefig("rl/j1_common.pdf", metadata={"CreationDate": None})
    frame.to_csv("rl/j1_common.csv", index=False)


if __name__ == "__main__":
    main()
