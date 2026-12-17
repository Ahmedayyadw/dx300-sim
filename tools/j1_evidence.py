"""Read-only postprocessing of archived J1 cases and optional external transducers."""

import argparse
import hashlib
import itertools
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from omegaconf import OmegaConf
from scipy.integrate import trapezoid
from scipy.optimize import brentq

from dx300sim import flex8dof as F
from tools.j1_checks import CFG
from tools.j1_movie import aligned
from tools.j1_range import limits, minimum, ranges
from tools.j1_sync import timing

C = OmegaConf.load("configs/j1_evidence.yaml")
R = OmegaConf.load("configs/j1_range.yaml")
P = OmegaConf.load("configs/j1_pump.yaml")
CYLS = (F.boom_cyl, F.arm_cyl, F.bucket_cyl)
MOUNTS = (("A2", "B1"), ("B2", "C1"), ("C2", "E1"))


def branch(p):
    """Connected extension range about Design A, stopping at bucket toggle."""
    v = p.copy()
    g = p["pins_ab"]
    for j, fun in enumerate(CYLS[1:], 3):
        key = f"q{j}_lim_deg"
        a, b = np.deg2rad(p[key])
        ref = g[f"q{j}_ref"]
        full = g[f"L{j}_closed"] + p["cyl"][j - 2, 2]
        lo = brentq(lambda q: fun(q, p)[0] - full, a, ref)
        hi = b if j == 3 else brentq(lambda q: fun(q, p)[1], ref, b)
        v[key] = tuple(np.rad2deg([lo, hi]))
    return v


def envelope():
    manual = pd.read_csv("rl/23_working_range.csv").official_m.to_numpy()
    rows = []
    for k in (F.params()["L"][2], CFG.bucket_m):
        p = F.params(bucket_L=k)
        for variant, v in [("angles", p), ("connected", branch(p))]:
            for closed, n in itertools.product(R.closed_m, R.counts[-2:]):
                y = ranges(v, n, closed)
                _, y["L"] = minimum(v, limits(v, closed), n)
                for (dim, val), m, b in zip(y.items(), manual, C.brochure_m, strict=True):
                    rows.append(
                        dict(
                            bucket_m=k,
                            branch=variant,
                            closed_m=closed,
                            n=n,
                            dim=dim,
                            model_m=val,
                            manual_m=m,
                            brochure_m=b,
                            manual_pct=100 * (val / m - 1),
                            brochure_pct=100 * (val / b - 1),
                        )
                    )
    return pd.DataFrame(rows)


def trajectories(out, soils):
    p = branch(F.params(bucket_L=CFG.bucket_m))
    g = p["pins_ab"]
    bounds = np.array([np.rad2deg(limits(p, p["Lclosed"])), p["q3_lim_deg"], p["q4_lim_deg"]])
    rows = []
    for soil in soils:
        data = np.load(f"rl/25_cycle_{soil}_stiffdig.npz")
        q = data["q"]
        pts = [aligned(row, p) for row in q]
        lens = np.array([[f(x, p)[0] for x, f in zip(row[1:], CYLS)] for row in q])
        # Input for independent MATLAB pin and Simscape reference-frame check.
        np.savetxt(
            out / f"{soil}.txt",
            np.c_[data["t"], q, lens, *[np.stack([v[key] for v in pts]) for key in pts[0]]],
        )
        for i, ((a, b), axis, l0) in enumerate(
            zip(MOUNTS, ["boom", "arm", "bucket"], [p["Lclosed"], g["L3_closed"], g["L4_closed"]])
        ):
            error = np.array([np.linalg.norm(v[b] - v[a]) for v in pts]) - lens[:, i]
            travel = lens[:, i] - l0
            ang = np.rad2deg(q[:, i + 1])
            lo, hi = bounds[i]
            rows.append(
                dict(
                    soil=soil,
                    axis=axis,
                    n=len(q),
                    closed_m=l0,
                    lower_deg=lo,
                    upper_deg=hi,
                    min_deg=min(ang),
                    max_deg=max(ang),
                    outside=int(((ang < lo) | (ang > hi)).sum()),
                    min_extension_mm=min(travel) * 1000,
                    reserve_mm=(p["cyl"][i, 2] - max(travel)) * 1000,
                    viewer_rms_mm=1000 * np.sqrt(np.mean(error**2)),
                )
            )
    return pd.DataFrame(rows)


def cad():
    """Recompute v3 at assembly-relative zero, independent of the old exporter."""
    path = Path("matlab/excavator3d/dx300_excavator/Models/BOF_TOF/Pin_Locations")
    sheet = pd.read_excel(
        path / "Excavator_Pin_Locations_global.xlsx",
        sheet_name="DX300 v3",
        usecols="B:F",
        header=1,
        index_col=0,
    )
    pts = {label: row.to_numpy(dtype=float) for label, row in sheet.iloc[:, -2:].iterrows()}
    b, a, k = [
        np.arctan2(*(pts[y] - pts[x])[::-1]) for x, y in [("A1", "B3"), ("B3", "C4"), ("C4", "D2")]
    ]
    p = F.params(bucket_L=CFG.bucket_m)
    p.update(
        thref=b,
        Bpin=pts["A2"] - pts["A1"],
        Cref=pts["B1"] - pts["A1"],
        pins_ab=dict(pts, q3_ref=a - b, q4_ref=k - a),
    )
    initial = np.array([np.linalg.norm(pts[y] - pts[x]) for x, y in MOUNTS])
    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    old = pd.read_csv("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    np.testing.assert_allclose(z["t"], old.t, atol=1e-9, rtol=0)
    lengths = np.array([[f(x, p)[0] for x, f in zip(row[1:], CYLS)] for row in z["q"]])
    delta = (
        1000 * (lengths - initial)
        - old[["boom_ext_mm", "stick_ext_mm", "bucket_ext_mm"]].to_numpy()
    )
    return np.sqrt(np.mean(delta**2, axis=0))


def allocate(q, dp, flow, kw):
    """Proportional curtailment of two nonnegative delivery requests."""
    if np.any(q < 0) or kw <= 0 or flow <= 0:
        raise ValueError("Forward pumping only")
    clipped = np.minimum(q, flow)
    power = (clipped * np.maximum(dp, 0)).sum(axis=1) / 600
    return clipped * (kw / np.maximum(kw, power))[:, None]


def pumps():
    d = pd.read_csv("runs/j1_rated.csv")
    t = d.t_s.to_numpy()
    if not np.all(np.diff(t) >= 0):
        raise ValueError("Bad clock")
    q = d[["left_L_min", "right_L_min"]].to_numpy()
    dp = d[["left_bar", "right_bar"]].to_numpy()
    rows = []
    for mode, eta in itertools.product(C.mode, C.efficiency):
        cap = P.rated_PS * 0.73549875 * mode * eta
        y = allocate(q, dp, C.flow_L_min, cap)
        power = (y * np.maximum(dp, 0)).sum(axis=1) / 600
        rows.append(
            dict(
                mode=mode,
                eta=eta,
                budget_kW=cap,
                peak_hyd_kW=max(power),
                requested_L=trapezoid(q.sum(axis=1), t) / 60,
                unserved_L=trapezoid((q - y).sum(axis=1), t) / 60,
                conditional_kJ=trapezoid(power, t),
            )
        )
    return pd.DataFrame(rows)


def pressure_errors(t, y, stride):
    if (len(t) - 1) % stride or not np.allclose(np.diff(t), 0.001) or not np.isfinite(y).all():
        raise ValueError("Need complete uniform 1 ms data")
    pred = np.interp(t, t[::stride], y[::stride])
    return dict(
        n=len(t),
        peak_bar=max(y),
        missed_peak_bar=max(y) - max(pred),
        rmse_bar=np.sqrt(np.mean((pred - y) ** 2)),
        max_abs_bar=max(abs(pred - y)),
    )


def external(path):
    if hashlib.md5(path.read_bytes()).hexdigest() != C.file_md5:
        raise ValueError("Wrong sensor file")
    t, *channels = pd.read_excel(path, sheet_name="P_LRG_LIFT").to_numpy().T
    # Exclude the incomplete final grid cell to avoid extrapolation.
    n = len(t) - (len(t) - 1) % C.stride
    return pd.DataFrame(
        [
            dict(axis=a, **pressure_errors(t[:n], y[:n] / 100, C.stride))
            for a, y in zip(["lift", "tilt"], channels, strict=True)
        ]
    )


def recheck():
    cases = []
    for refined, name in [(False, "interpolation"), (True, "refined")]:
        keys = ["axis", "phase", "stage_ms", "spacing_ms"]
        old = pd.read_csv(f"rl/j1_{name}.csv")
        new = timing(refined)
        for d in (old, new):
            d["spacing_ms"] = d.spacing_ms.round(6)
        pd.testing.assert_frame_equal(
            new.sort_values(keys).reset_index(drop=True),
            old[new.columns].sort_values(keys).reset_index(drop=True),
            rtol=1e-8,
            atol=1e-9,
        )
        cases.append(new)
    return pd.concat(cases)


def plot(out, env, pump):
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.7), layout="constrained")
    v = env[
        (env.n == R.counts[-1])
        & (env.closed_m == F.params()["Lclosed"])
        & (env.bucket_m == CFG.bucket_m)
    ]
    for name, d in v.groupby("branch"):
        ax[0].plot(d.dim, d.model_m - d.manual_m, "o-", label=name)
    ax[0].axhline(0, c="gray", lw=0.7)
    ax[0].set(
        title="J1 geometry vs SP002026",
        ylabel="Model minus manual (m)",
        xlabel="Working range dimension",
    )
    for mode, d in pump.groupby("mode"):
        ax[1].plot(d.eta, d.unserved_L, "o-", label=f"{mode:.0%} output proxy")
    ax[1].set(
        title="Fixed pressure history at rated speed",
        ylabel="Unserved volume (L)",
        xlabel="Assumed overall efficiency",
    )
    for a in ax:
        a.legend(frameon=False)
        a.grid(alpha=0.2)
    fig.savefig(out / "j1_evidence.pdf", metadata={"CreationDate": None})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--loader", type=Path)
    parser.add_argument(
        "--portable",
        action="store_true",
        help="Use only git-tracked geometry inputs and optional loader",
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)

    def save(name, d):
        d.to_csv(args.out / f"j1_{name}.csv", index=False, float_format="%.12g")

    env = envelope()
    save("envelope", env)
    save("travel", trajectories(args.out, ["sand"] if args.portable else CFG.soils))
    print("v3 command RMS (mm)", cad())
    if args.loader:
        save("loader", external(args.loader))
    if args.portable:
        raise SystemExit(0)
    pump = pumps()
    save("allocation", pump)
    plot(args.out, env, pump)
    save("rescore", recheck())
