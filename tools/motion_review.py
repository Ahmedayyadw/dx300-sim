"""Evaluate 3D-4 at the exported Python timestamps, without fitting lag or force scale."""

import argparse
import csv
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dx300sim import flex8dof  # noqa: E402

TAG = "py_nopayload_noswing_dx300geom"


def force_kN(p_bar, i):
    bore, rod = flex8dof.params()["cyl"][i, :2]
    area = np.pi / 4 * (bore**2 - (p_bar < 0) * rod**2)
    return p_bar * 100 * area


def score(ref, sim, travel, actual):
    if not np.isfinite([ref, sim, travel, actual]).all() or min(np.std(sim), np.std(ref)) == 0:
        raise ValueError("Non-finite or constant force data")
    rmse = np.sqrt(np.mean((sim - ref) ** 2))
    relative = rmse / np.sqrt(np.mean(ref**2))
    corr = np.corrcoef(ref, sim)[0, 1]
    mm = np.sqrt(np.mean((actual - travel) ** 2))
    return dict(
        travel_rmse_mm=mm,
        force_rmse_kN=rmse,
        force_bias_kN=np.mean(sim - ref),
        force_nrmse_pct=100 * relative,
        correlation=corr,
        passed=bool(mm <= 2 and relative <= 0.10 and corr >= 0.95),
    )


def load(path):
    a = np.genfromtxt(path, delimiter=",", names=True)
    if not np.all(np.diff(a["t"]) > 0) or not np.isfinite(a["t"]).all():
        raise ValueError(f"Bad time axis: {path}")
    return a


def compare(label, path, dest, offset_s=0):
    py = load(f"rl/3d4_cycle_{TAG}.csv")
    ss = load(path)
    t = py["t"]
    ss["t"] -= offset_s  # remove only the declared pre-roll
    if ss["t"][0] > t[0] or ss["t"][-1] < t[-1]:
        raise ValueError("Incomplete coverage")
    fig, axes = plt.subplots(3, 2, figsize=(8, 5.5), sharex=True, layout="constrained")
    rows = []
    for i, (axis, key) in enumerate(zip(("boom", "arm", "bucket"), ("boom", "stick", "bucket"))):
        travel = py[key + "_ext_mm"]
        actual = np.interp(t, ss["t"], ss[key + "_ext_m"]) * 1000
        ref = force_kN(py["py_p_" + axis + "_bar"], i)
        # One boom cylinder is motion-driven. Compare its equivalent load per pair.
        force = np.interp(t, ss["t"], ss[key + "_F_N"]) * (2 if i == 0 else 1) / 1000
        metrics = score(ref, force, travel, actual)
        rows.append(
            dict(run=label, axis=axis, n=len(t), initial_roll_deg=ss["boom_roll"][0], **metrics)
        )
        for ax in axes[i]:
            ax.grid(color="0.9", lw=0.5)
            ax.spines[["top", "right"]].set_visible(False)
        axes[i, 0].plot(t, ref, color="#165679", lw=1.4, label="Python")
        axes[i, 0].plot(t, force, color="#ba4712", ls="--", lw=1, label="Simscape")
        axes[i, 0].set_ylabel(axis.title() + " (kN)")
        axes[i, 1].plot(t, actual - travel, color="#18644f", lw=1)
        axes[i, 1].set_ylabel("Residual (mm)")
    axes[0, 0].legend(ncols=2, fontsize=8, frameon=False)
    axes[0, 0].set_title("Signed cylinder force")
    axes[0, 1].set_title("Simscape travel − Python input")
    for ax in axes[-1]:
        ax.set_xlabel("Time (s)")
    fig.savefig(dest / f"3d4_{label}.png", dpi=300)
    plt.close(fig)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeded", type=Path, default=Path("rl/3d4_simscape_review_seeded.csv"))
    parser.add_argument("--preview", type=Path, default=Path("rl/3d4_simscape_review_preview.csv"))
    parser.add_argument("--out", type=Path, default=Path("rl"))
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    rows = compare("original", f"rl/3d4_simscape_{TAG}.csv", args.out)
    rows += compare("seeded", args.seeded, args.out)
    rows += compare("preview", args.preview, args.out, offset_s=1)
    with open(args.out / "3d4_motion_metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r["run"], r["axis"], "PASS" if r["passed"] else "FAIL")
    if not all(r["passed"] for r in rows if r["run"] == "seeded"):
        raise SystemExit("Seeded motion failed screening. Review metrics before use.")


if __name__ == "__main__":
    main()
