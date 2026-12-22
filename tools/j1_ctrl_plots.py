"""Generate Round 6 controller benchmark comparison plots."""

import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

DEFAULT_CSV = Path("docs/archive/round-06/CONTROLLER_BENCHMARK_RESULTS.csv")


def main():
    csv_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_CSV
    out_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("plots")
    out_dir.mkdir(parents=True, exist_ok=True)
    df = pd.read_csv(csv_path)
    ctrls = ["PD", "PID", "LQR", "ADRC"]
    colors = {"PD": "#4e79a7", "PID": "#f28e2b", "LQR": "#59a14f", "ADRC": "#e15759"}

    # Plot 1: Nominal 3-soil tracking RMSE, exact energy, and nominal surrogate fuel
    nom = df[df["scenario"].isin(["nom_clay", "nom_sand", "nom_gravel"])]
    soils = ["nom_clay", "nom_sand", "nom_gravel"]
    labels = ["Clay", "Sand", "Gravel"]
    x = np.arange(len(soils))
    w = 0.19
    fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.6), layout="constrained")
    for ax, col, scale, ylabel, title in [
        (axes[0], "pos_rmse_rad", 1000.0, "Boom RMSE (mrad)", "Tracking Error"),
        (axes[1], "gross_exact_kJ", 1.0, "Exact gross work (kJ)", "Mechanical Energy"),
        (axes[2], "fuel_nom_g", 1.0, "Surrogate fuel (g/cycle)", "Provisional Diesel (NOT OEM)"),
    ]:
        for i, c in enumerate(ctrls):
            vals = [nom[(nom["scenario"] == s) & (nom["controller"] == c)][col].values[0] * scale for s in soils]
            ax.bar(x + (i - 1.5) * w, vals, w, label=c, color=colors[c])
        ax.set_xticks(x, labels)
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.25)
    axes[0].legend(frameon=False, fontsize=8)
    fig.savefig(out_dir / "ctrl_nominal_comparison.png", dpi=150)
    plt.close(fig)

    # Plot 2: Robustness across all clay perturbation scenarios
    rob_scens = [
        "nom_clay",
        "clay_proj_fill",
        "clay_beta_0p8",
        "clay_vh_0p006",
        "clay_pay_p300",
        "clay_dist_15kNm",
        "clay_noise_s42",
        "clay_bdf",
    ]
    rlabels = ["Nom", "Proj fill", "β=0.8", "Vh=6L", "+300kg", "Dist 15kNm", "Noise", "BDF"]
    rob = df[df["scenario"].isin(rob_scens)]
    xr = np.arange(len(rob_scens))
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.0), layout="constrained", sharex=True)
    for i, c in enumerate(ctrls):
        v_rmse = [rob[(rob["scenario"] == s) & (rob["controller"] == c)]["pos_rmse_rad"].values[0] * 1000.0 for s in rob_scens]
        v_pk = [rob[(rob["scenario"] == s) & (rob["controller"] == c)]["peak_err_deg"].values[0] for s in rob_scens]
        axes[0].bar(xr + (i - 1.5) * w, v_rmse, w, label=c, color=colors[c])
        axes[1].bar(xr + (i - 1.5) * w, v_pk, w, label=c, color=colors[c])
    axes[0].set_ylabel("Boom RMSE (mrad)")
    axes[0].set_title("Clay Robustness Sweep (f_dig = 1.50, Strict Supply)")
    axes[0].legend(frameon=False, ncol=4, fontsize=8)
    axes[0].grid(axis="y", alpha=0.25)
    axes[1].set_ylabel("Peak Error (deg)")
    axes[1].set_xticks(xr, rlabels)
    axes[1].grid(axis="y", alpha=0.25)
    fig.savefig(out_dir / "ctrl_robustness_summary.png", dpi=150)
    plt.close(fig)
    print(f"Saved plots to {out_dir}")


if __name__ == "__main__":
    main()
