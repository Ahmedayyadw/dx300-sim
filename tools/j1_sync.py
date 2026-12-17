"""Paired interpolation diagnostics and frozen L27 pilot comparison."""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from omegaconf import OmegaConf
from scipy.interpolate import CubicSpline

from dx300sim import flex8dof as F
from tools.j1_attached import window
from tools.j1_checks import CFG
from tools.j1_closure import matched
from tools.motion_review import force_kN, load, score
from tools.motion_timing import CASES, filter_response, integrated_error_pct


def comparison():
    c = OmegaConf.load("configs/27_j1_pilot_archive.yaml")
    a = pd.read_csv("rl/j1_pilot.csv").query("mode=='evaluation'").copy()
    if sorted(a.seed) != c.seeds:
        raise ValueError("Incomplete pilot set")
    a["case"] = "SAC " + a.seed.astype(str)
    ref = pd.read_csv("rl/j1_l26.csv")
    r = ref[
        (ref.controller == "pd") & (ref.soil == c.soil) & (ref.output_ms == min(ref.output_ms))
    ].squeeze()
    assert r.over_limit_s == 0 and r.setting_bar == CFG.swing_bar[0]
    peak = max(r.max_cylinder_bar / (F.params()["relief"] / 1e5), r.max_swing_bar / r.setting_bar)
    pdrow = dict(
        case="PD",
        steps=c.holds,
        drive_kJ=r.drive_kJ,
        payload_kg=r.payload_kg,
        peak_ratio=peak,
        violation_holds=0,
        rms_rad=c.angle_rad,
        terminal_rad=c.terminal_rad,
    )
    d = pd.concat([pd.DataFrame([pdrow]), a[list(pdrow)]], ignore_index=True)
    d["delta_kJ"] = d.drive_kJ - r.drive_kJ
    d["delta_rms_rad"] = d.rms_rad - c.angle_rad
    d["complete"] = (d.steps == c.holds) & np.isclose(
        d.payload_kg, c.payload_kg, rtol=c.mass_rtol, atol=0
    )
    d["eligible"] = d.complete & d.violation_holds.eq(0) & (d.terminal_rad <= c.terminal_rad)
    return d


def command(t, x, dense):
    if not np.all(np.diff(t) > 0) or not np.allclose(np.diff(t), np.diff(t)[0]):
        raise ValueError("Need increasing regular commands")
    if not dense:
        return t, x
    u = np.linspace(t[0], t[-1], 10 * (len(t) - 1) + 1)
    return u, CubicSpline(t, x)(u)


def check_commands(py):
    from tools.export_cycle_to_simscape import V3

    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    p = F.params(bucket_L=CFG.bucket_m)
    p["pins_ab"] = dict(p["pins_ab"], **V3)
    closed = [
        np.linalg.norm(np.subtract([1.8461, 2.7558], [0.571, 0.005])),
        np.linalg.norm(np.subtract(V3["C1"], V3["B2"])),
        F.bucket_cyl(p["pins_ab"]["q4_ref"], p)[0],
    ]
    np.testing.assert_allclose(py["t"], z["t"], rtol=0, atol=1e-9)
    np.testing.assert_allclose(py["swing_deg"], np.rad2deg(z["q"][:, 0]), rtol=0, atol=0.00005)
    for i, (key, fn) in enumerate(
        zip(("boom", "stick", "bucket"), (F.boom_cyl, F.arm_cyl, F.bucket_cyl))
    ):
        expected = np.array([fn(a, p)[0] for a in z["q"][:, i + 1]]) - closed[i]
        np.testing.assert_allclose(py[key + "_ext_mm"], 1000 * expected, rtol=0, atol=0.0005)
    for i, key in enumerate(("boom", "arm", "bucket", "swing")):
        np.testing.assert_allclose(
            py["py_p_" + key + "_bar"], z["pressure_bar"][:, i], rtol=0, atol=0.005
        )


def timing(refined=False):
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    check_commands(py)
    t = py["t"]
    hold, tau = CASES["halfstep"]
    lift = window(t)
    dump = matched(t) & ~lift
    rows = []
    cases = [
        ("attached", tau, False),
        ("dump_fast", tau / 2, False),
        ("dump_dense50", tau, True),
        ("dump_dense25", tau / 2, True),
    ]
    for tag, tc, dense in ([("dump_refined", tau / 2, True)] if refined else cases):
        ss = load(f"rl/j1_{tag}_motion.csv")
        clock = ss["t"] - hold
        assert clock[0] <= t[0] and clock[-1] >= t[-1] and np.all(np.diff(clock) >= 0)
        for i, (label, key) in enumerate(
            zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])
        ):
            a = py[key + "_ext_mm"]
            b = np.interp(t, clock, ss[key + "_ext_m"]) * 1000
            f = force_kN(py["py_p_" + label + "_bar"], i)
            signal = ss[key + "_F_N"] * (2 if i == 0 else 1) / 1000
            g = np.interp(t, clock, signal)
            u, v = command(t, a, dense)
            pred = np.interp(t, u, filter_response(u, v, tc))
            for phase, mask in [("lift_swing", lift), ("dump", dump)]:
                metric = score(f[mask], g[mask], a[mask], b[mask])
                rows.append(
                    dict(
                        axis=label,
                        phase=phase,
                        stage_ms=tc * 1000,
                        spacing_ms=(u[1] - u[0]) * 1000,
                        n=mask.sum(),
                        filter_rmse_mm=np.sqrt(np.mean((pred[mask] - b[mask]) ** 2)),
                        integrated_force_pct=integrated_error_pct(t[mask], f[mask], clock, signal),
                        ref_sd_kN=np.std(f[mask]),
                        sim_sd_kN=np.std(g[mask]),
                        **metric,
                    )
                )
    return pd.DataFrame(rows)


def plot(d, p):
    fig, axes = plt.subplots(2, 2, figsize=(9, 6), layout="constrained")
    for ax, key, title, y, limit in [
        (axes[0, 0], "arm", "Arm force correlation", "correlation", 0.95),
        (axes[0, 1], "bucket", "Bucket travel RMSE (mm)", "travel_rmse_mm", 2),
    ]:
        block = d[(d.axis == key) & (d.phase == "dump")]
        for spacing, color in [(10, "#a14b19"), (1, "#075872")]:
            g = block[np.isclose(block.spacing_ms, spacing)]
            ax.plot(g.stage_ms, g[y], "o-", color=color, label=f"{spacing} ms knots")
        ax.axhline(limit, ls=":", color="#262626")
        ax.set(title=title, xticks=g.stage_ms, xlabel="Filter stage (ms)")
        ax.legend(frameon=False, fontsize=8)
    for ax, key, title in [
        (axes[1, 0], "rms_rad", "Boom RMS error (rad)"),
        (axes[1, 1], "drive_kJ", "Positive drive work (kJ)"),
    ]:
        ax.scatter(p.case, p[key], color=["#a14b19"] + ["#075872"] * 3)
        ax.axhline(p[key].iloc[0], ls=":", color="#262626")
        ax.set(title=title, xlabel="Clay pilot after one training cycle")
    for a in axes.flat:
        a.grid(alpha=0.2)
    fig.suptitle("Fixed-mass sand dump and separate L27 pilot evaluations")
    fig.savefig("rl/j1_sync.pdf", metadata={"CreationDate": None})


if __name__ == "__main__":
    p = comparison()
    d = timing()
    p.to_csv("rl/j1_pilot_pd.csv", index=False)
    d.to_csv("rl/j1_interpolation.csv", index=False)
    plot(d, p)
