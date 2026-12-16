"""J1 replay comparison, virtual channels and research plots."""

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_pins as P
from tools.j1_checks import setup, write
from tools.motion_review import force_kN, load, score
from tools.motion_timing import cylinder_work, integrated_error_pct


def flow(p, velocity, pressure):
    """Loaded-side signed swept L/min, positive into active chamber."""
    b, r = p["cyl"][:, :2].T
    return velocity * np.sign(pressure) * 60000 * np.pi / 4 * (b * b - (pressure < 0) * r * r)


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(
            f"rl/j1_{name}.{ext}", dpi=260, metadata={"CreationDate": None} if ext == "pdf" else {}
        )
    plt.close(fig)


def clay():
    z = np.load("runs/j1_clay.npz")
    p, ref, _, sim = setup("24_flex8dof_cycle_fast", 275)
    u = np.genfromtxt("rl/j1_clay_inputs.csv", delimiter=",", names=True)
    m = np.loadtxt("rl/j1_clay_matlab.csv", delimiter=",", skiprows=1)
    t = z["t"]
    idx = np.searchsorted(t, m[:, 0] - 1e-8)
    np.testing.assert_allclose(t[idx], m[:, 0])
    X = z["X"]
    pr = z["pressure"]
    rows = []
    for i, key in enumerate(["swing", "boom", "arm", "bucket"]):
        j = (i - 1) % 4
        rows.append(
            dict(
                axis=key,
                max_abs_deg=np.max(abs(np.degrees(X[idx, i] - m[:, 1 + i]))),
                max_abs_rad_s=np.max(abs(X[idx, i + 4] - m[:, 5 + i])),
                max_abs_bar=np.max(abs(pr[idx, j] - m[:, 9 + j])),
            )
        )
    write("clay_parity", rows)
    records = []
    for a, i in zip(u, idx):
        x = X[i]
        q = x[:4]
        pp = C.with_payload(p, a["payload"])
        pp["tau_ext"] = np.array([0, a["boom_ext"], a["arm_ext"], a["bucket_ext"]])
        pp["F_tip_ext"] = np.array([a["Fr"], a["Fz"]])
        pins = P.pin_forces(t[i], x, pp)
        arms = F.cyl_arms(q, p)
        Q = flow(p, arms * x[5:8], pr[i, :3])
        Qs = p["Dm"] * p["ig"] * x[4] * 60000 * np.sign(pr[i, 3])
        power = np.abs(pr[i]) * np.r_[Q, Qs] / 600
        torque = F.spring_torque(q, x[4:8], x[8:12], x[12:], p)
        np.testing.assert_allclose(power.sum(), torque @ x[4:8] / 1000, atol=1e-8)
        row = dict(
            source="simulation",
            t_s=t[i],
            phase=ref.segment_at(a["t"] + 1e-9)["name"],
            payload_kg=a["payload"],
            depth_m=a["depth_m"],
            soil_kN=a["soil_N"] / 1000,
            link_kW=power.sum(),
            positive_link_kW=np.maximum(power, 0).sum(),
        )
        for j, key in enumerate(["boom", "arm", "bucket", "swing"]):
            row[key + "_bar"] = pr[i, j]
            row[key + "_L_min"] = np.r_[Q, Qs][j]
            row[key + "_deg"] = np.degrees(q[(j + 1) % 4])
        for key in ("A", "B3", "C4"):
            row[key + "_kN"] = np.linalg.norm(pins[key]) / 1000
        records.append(row)
    write("virtual", records)
    print("MATLAB work", m[:, -2:].sum(axis=0))
    fig, axes = plt.subplots(3, 1, figsize=(7, 6), layout="constrained", sharex=True)
    for ax, keys, unit in zip(
        axes,
        [
            ["boom_bar", "arm_bar", "bucket_bar", "swing_bar"],
            ["A_kN", "B3_kN", "C4_kN"],
            ["link_kW", "positive_link_kW"],
        ],
        ["Signed load (bar)", "Pin load (kN)", "Link power (kW)"],
    ):
        for key, color in zip(keys, ["#09496d", "#bc5016", "#147259", "#854ca1"]):
            ax.plot(
                t[idx],
                [a[key] for a in records],
                label=key.rsplit("_", 1)[0].replace("_", " "),
                color=color,
                lw=1.3,
            )
        ax.legend(ncol=len(keys), fontsize=8, frameon=False, loc="upper left")
        ax.margins(y=0.24, x=0.01)
        ax.set_ylabel(unit)
        ax.grid(alpha=0.2)
    axes[0].set_title("Clay cycle  /  Simulated end-of-step channels", loc="left")
    axes[-1].set_xlabel("Time (s)")
    save(fig, "clay")


def sand(name="sand"):
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    ss = load(f"rl/j1_{name}_motion.csv")
    phases = []
    _, ref, _, sim = setup("24_flex8dof_cycle_fast", 275)
    t = py["t"]
    q = t + 1
    assert ss["t"][0] == 0 and ss["t"][-1] >= q[-1]
    assert abs(ss["boom_roll"][0] + 28.8903) < 1
    rows = []
    fig, axes = plt.subplots(3, 2, figsize=(8, 6), sharex=True, layout="constrained")
    for i, (axis, key) in enumerate(zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])):
        x = py[key + "_ext_mm"]
        y = np.interp(q, ss["t"], ss[key + "_ext_m"]) * 1000
        f = force_kN(py["py_p_" + axis + "_bar"], i)
        raw = ss[key + "_F_N"] * (2 if i == 0 else 1) / 1000
        g = np.interp(q, ss["t"], raw)
        steps = np.floor(t / sim.dt + 1e-8) * sim.dt
        labels = np.array([ref.segment_at(time + 1e-9)["name"] for time in steps])
        for segment in ref.segments:
            mask = labels == segment["name"]
            error = g - f
            phases.append(
                dict(
                    axis=axis,
                    phase=segment["name"],
                    n=int(sum(mask)),
                    rms_kN=np.sqrt(np.mean(error[mask] ** 2)),
                    share_pct=100 * np.sum(error[mask] ** 2) / np.sum(error**2),
                )
            )
        a, b = cylinder_work(x, f)
        c, d = cylinder_work(y, g)
        rows.append(
            dict(
                axis=axis,
                **score(f, g, x, y),
                velocity_rmse_mm_s=np.sqrt(np.mean(np.gradient(x - y, t) ** 2)),
                integrated_pct=integrated_error_pct(q, f, ss["t"], raw),
                py_pos_kJ=a,
                py_neg_kJ=b,
                ss_pos_kJ=c,
                ss_neg_kJ=d,
            )
        )
        ax, err = axes[i]
        ax.plot(t, f, color="#184968", label="Python")
        ax.plot(t, g, color="#bf501f", lw=1, label="Simscape", ls="--")
        ax.set_ylabel(axis.title() + " (kN)")
        err.plot(t, y - x, color="#10735f", lw=1)
        err.set_ylabel("Residual (mm)")
    axes[0, 0].legend(fontsize=8, frameon=False)
    axes[0, 0].set_title("Sand  /  Cylinder force")
    axes[0, 1].set_title("Travel difference")
    for ax in axes[-1]:
        ax.set_xlabel("Time (s)")
    write(name + "_parity", rows)
    write(name + "_phases", phases)
    save(fig, name)


def review():
    fig, axes = plt.subplots(1, 3, figsize=(9, 3.2), layout="constrained")

    def read(name):
        return np.genfromtxt(
            "rl/j1_" + name + ".csv", names=True, delimiter=",", dtype=None, encoding="utf8"
        )

    r = read("fix2")
    for p, color, marker in [(275, "#154f72", "o"), (269.7, "#be541b", "x")]:
        a = r[r["setting_bar"] == p]
        axes[0].plot(a["speed"], a["swing_error_deg"], marker=marker, color=color, label=f"{p} bar")
    axes[0].legend(frameon=False, fontsize=8)
    axes[0].set(xlabel="DC4 speed factor", ylabel="Peak swing error (°)")
    r = read("chk1")
    for depth in np.unique(r["depth_m"]):
        a = r[(r["soil"] == "clay") & (r["depth_m"] == depth)]
        axes[1].plot(a["rake_deg"], a["delta_N"], "o-", ms=3, label=f"{depth:g} m")
    axes[1].legend(frameon=False, fontsize=8)
    axes[1].set(xlabel="Rake (°)", ylabel="Clay force change (N)")
    r = read("l25")
    for step, color in [(5, "#154f72"), (2.5, "#be541b")]:
        a = r[(r["setting_bar"] == 275) & (r["objective"] == "total") & (r["output_ms"] == step)]
        axes[2].plot(a["soil"], a["error_pct"], "o", color=color, label=f"{step:g} ms")
    axes[2].set(ylabel="Absolute balance error (%)", ylim=(0, None))
    axes[2].legend(frameon=False, fontsize=8, loc="lower left")
    for ax, title in zip(axes, ["FIX-2", "CHK-1", "L25"]):
        ax.set_title(title, loc="left")
        ax.grid(alpha=0.2)
    save(fig, "review")


if __name__ == "__main__":
    review()
    clay()
    sand()
    sand("inertia")
