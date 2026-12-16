"""3D-4 timing diagnostics on the complete unshifted, unloaded Python motion grid."""

import csv
import sys
from pathlib import Path

import numpy as np
from scipy.signal import lsim

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.motion_review import TAG, compare, force_kN, load, score  # noqa: E402

# Seconds of recorded stationary lead-in and time constant per converter stage.
CASES = {
    "seeded": (0.0, 0.05),
    "hold": (1.0, 0.05),
    "fast": (1.0, 0.005),
    "refined": (1.0, 0.005),
    "halfstep": (1.0, 0.005),
}


def filter_response(t, position, tau):
    """Independent linear-input reference for two lag stages initially at rest."""
    if tau <= 0 or not np.isclose(t[0], 0) or not np.allclose(np.diff(t), np.diff(t)[0]):
        raise ValueError("Expected positive time constant and uniform grid starting at zero")
    _, response, _ = lsim(([1], [tau * tau, 2 * tau, 1]), position - position[0], t)
    return response + position[0]


def cylinder_work(x_mm, force_kN):
    increments = np.diff(x_mm) * 0.5 * (force_kN[1:] + force_kN[:-1]) / 1000
    return np.maximum(increments, 0).sum(), np.maximum(-increments, 0).sum()


def timing_metrics(t, x, y, f, g, tau):
    result = score(f, g, x, y)
    prediction = filter_response(t, x, tau)
    result["filter_residual_mm"] = np.sqrt(np.mean((prediction - y) ** 2))
    result["py_positive_kJ"], result["py_negative_kJ"] = cylinder_work(x, f)
    result["ss_positive_kJ"], result["ss_negative_kJ"] = cylinder_work(y, g)
    return result


def integrated_error_pct(t, force, logged, signal):
    """L2 error of piecewise linear traces over the full command interval."""
    knots = np.union1d(t, logged[(logged > t[0]) & (logged < t[-1])])
    ref = np.interp(knots, t, force)
    sim = np.interp(knots, logged, signal)

    def square_integral(y):
        a, b = y[:-1], y[1:]
        return np.dot(np.diff(knots), a * a + a * b + b * b) / 3

    return 100 * np.sqrt(square_integral(sim - ref) / square_integral(ref))


def phase_errors(t, force, logged, signal):
    """Ten common sampling phases over each interval, without relative shifts."""
    fraction = np.arange(10) / 10
    times = t[:-1, None] + np.diff(t)[:, None] * fraction
    ref = np.interp(times, t, force)
    sim = np.interp(times, logged, signal)
    return 1000 * (t[1] - t[0]) * fraction, 100 * np.linalg.norm(
        sim - ref, axis=0
    ) / np.linalg.norm(ref, axis=0)


def evaluate(name, py, ss, phases=None):
    hold, tau = CASES[name]
    t = py["t"]
    query = t + hold
    if ss["t"][0] > 0 or ss["t"][-1] < query[-1] or np.any(np.diff(ss["t"]) <= 0):
        raise ValueError("Incomplete or nonmonotonic replay")
    if not abs((ss["boom_roll"][0] + 28.8903 + 180) % 360 - 180) < 1:
        raise ValueError("Incorrect assembly")
    for i, (axis, key) in enumerate(zip(("boom", "arm", "bucket"), ("boom", "stick", "bucket"))):
        if not np.isfinite([ss[key + "_ext_m"], ss[key + "_F_N"]]).all():
            raise ValueError("Non-finite logged motion or force")
        x = py[key + "_ext_mm"]
        y = np.interp(query, ss["t"], ss[key + "_ext_m"]) * 1000
        f = force_kN(py["py_p_" + axis + "_bar"], i)
        gain = 2 if i == 0 else 1
        logged_force = ss[key + "_F_N"] * gain / 1000
        g = np.interp(query, ss["t"], logged_force)
        metrics = timing_metrics(t, x, y, f, g, tau)
        # Interpolating at 100 Hz can hide large intersample force excursions.
        mask = (ss["t"] >= hold) & (ss["t"] <= query[-1])
        raw = logged_force[mask]
        if phases is not None:
            offsets, errors = phase_errors(query, f, ss["t"], logged_force)
            phases.extend(
                dict(run=name, axis=axis, phase_ms=round(float(ms), 6), force_nrmse_pct=err)
                for ms, err in zip(offsets, errors)
            )
        yield dict(
            run=name,
            axis=axis,
            n=len(t),
            hold_s=hold,
            tau_s=tau,
            **metrics,
            force_integrated_error_pct=integrated_error_pct(query, f, ss["t"], logged_force),
            ss_native_abs_peak_kN=np.max(abs(raw)),
            ss_grid_abs_peak_kN=max(abs(g)),
        )


def phase_plot(phases):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(8.2, 3.1), sharey=True, layout="constrained")
    for ax, axis in zip(axes, ("boom", "arm", "bucket")):
        for run, label, marker, color in [
            ("fast", "Default step limit", "o", "#526379"),
            ("refined", "1 ms", "s", "#b2450d"),
            ("halfstep", "0.5 ms", "^", "#00695c"),
        ]:
            points = [p for p in phases if p["run"] == run and p["axis"] == axis]
            ax.plot(
                [p["phase_ms"] for p in points],
                [p["force_nrmse_pct"] for p in points],
                marker=marker,
                ms=4,
                lw=1.25,
                label=label,
                color=color,
                markerfacecolor="none" if run == "refined" else color,
            )
        ax.set_title(axis.title())
        ax.set_xticks([0, 3, 6, 9])
        ax.grid(color="0.9", lw=0.6)
        ax.spines[["right", "top"]].set_visible(False)
    axes[0].set_ylim(bottom=0)
    axes[0].set_ylabel("Force NRMSE (%)")
    axes[0].legend(fontsize=8, frameon=False)
    fig.supxlabel("Common sample time within each 10 ms command interval (ms)", fontsize=10)
    fig.savefig("rl/3d4_sampling.png", dpi=300)
    fig.savefig("rl/3d4_sampling.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def main():
    py = load(f"rl/3d4_cycle_{TAG}.csv")
    rows, phases = [], []
    for name in CASES:
        path = Path(f"rl/3d4_simscape_review_{name}.csv")
        ss = load(path)
        rows.extend(evaluate(name, py, ss, phases))
        if name != "seeded":
            compare(name, path, path.parent, offset_s=CASES[name][0])
    phase_plot(phases)
    for filename, records in [("3d4_timing_metrics", rows), ("3d4_sampling", phases)]:
        with open(f"rl/{filename}.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=records[0], lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
    for row in rows:
        print(
            row["run"],
            row["axis"],
            "PASS" if row["passed"] else "FAIL",
            "extension RMSE (mm)",
            round(row["travel_rmse_mm"], 3),
            "force NRMSE (%)",
            round(row["force_nrmse_pct"], 2),
        )


if __name__ == "__main__":
    main()
