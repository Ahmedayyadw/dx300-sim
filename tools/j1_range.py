"""Compare reach under historical and current bucket lengths without fitting."""

import csv

import matplotlib.pyplot as plt
import numpy as np
from omegaconf import OmegaConf
from scipy.optimize import brentq, minimize

from dx300sim import flex8dof as F
from dx300sim import runlog
from tools.j1_checks import CFG, write


def vectors(p, n):
    b, a, k = p["L"]
    arm, bucket = np.meshgrid(
        *[np.deg2rad(np.linspace(*p[key], n)) for key in ("q3_lim_deg", "q4_lim_deg")]
    )
    pin = b + a * np.exp(1j * arm)
    return arm, bucket, pin, pin + k * np.exp(1j * (arm + bucket))


def ground(p, limits, n):
    arm, bucket, _, tip = vectors(p, n)
    mag = np.abs(tip)
    alpha = np.arcsin(np.clip(-p["z0"] / mag, -1, 1))
    poses = []
    radii = []
    for angle in (alpha, np.pi - alpha):
        boom = (angle - np.angle(tip) + np.pi) % (2 * np.pi) - np.pi
        mask = (mag >= p["z0"]) & (boom >= limits[0]) & (boom <= limits[1])
        poses.append(np.column_stack((boom[mask], arm[mask], bucket[mask])))
        radii.append(p["r0"] + mag[mask] * np.cos(angle[mask]))
    return np.vstack(poses), np.concatenate(radii)


def extreme(v, bounds, angle):
    # Max projection onto a direction, exact over the permitted boom interval.
    phase = np.angle(v) - angle
    ends = max(np.max(np.real(v * np.exp(1j * (x - angle)))) for x in bounds)
    aligned = (-phase + np.pi) % (2 * np.pi) - np.pi
    interior = np.abs(v)[(aligned >= bounds[0]) & (aligned <= bounds[1])]
    return max(ends, interior.max(initial=0))


def minimum(p, bounds, n):
    poses, r = ground(p, bounds, n)

    def tip(q):
        return F.tip(np.r_[0, q], p)

    result = minimize(
        lambda q: tip(q)[0],
        poses[r.argmin()],
        method="SLSQP",
        bounds=[bounds, np.deg2rad(p["q3_lim_deg"]), np.deg2rad(p["q4_lim_deg"])],
        constraints={"type": "eq", "fun": lambda q: tip(q)[1]},
        options={"ftol": 1e-11},
    )
    if not result.success or abs(tip(result.x)[1]) > 1e-8 or result.fun > r.min() + 1e-8:
        raise RuntimeError(result.message)
    return result.x, result.fun


def limits(p, closed):
    return [
        brentq(lambda q: F.boom_cyl(q, p)[0] - length, -np.pi / 2, np.pi / 2)
        for length in (closed, closed + p["cyl"][0, 2])
    ]


def ranges(p, n, closed):
    bounds = limits(p, closed)
    _, _, pin, tip = vectors(p, n)
    _, r = ground(p, bounds, n)
    return dict(
        A=p["r0"] + extreme(tip, bounds, 0),
        B=r.max(),
        C=extreme(tip, bounds, -np.pi / 2) - p["z0"],
        F=p["z0"] + extreme(tip, bounds, np.pi / 2),
        G=p["z0"] + extreme(pin, bounds, np.pi / 2),
        L=r.min(),
    )


def main():
    cfg = OmegaConf.load("configs/j1_range.yaml")
    cfg.bucket_m = [float(F.params()["L"][2]), CFG.bucket_m]
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_range", cfg, cfg.seed)
    with open("rl/23_working_range.csv") as f:
        official = {r["dimension"][0]: float(r["official_m"]) for r in csv.DictReader(f)}
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4), layout="constrained")
    for closed in cfg.closed_m:
        for bucket in cfg.bucket_m:
            for n in cfg.counts:
                values = ranges(F.params(bucket_L=bucket), n, closed)
                err = {k: 100 * (v / official[k] - 1) for k, v in values.items()}
                for k, v in values.items():
                    rows.append(
                        dict(
                            closed_m=closed,
                            bucket_m=bucket,
                            n=n,
                            dimension=k,
                            official_m=official[k],
                            model_m=v,
                            error_pct=err[k],
                        )
                    )
            ax.plot(
                list(err),
                list(err.values()),
                "o--",
                label=f"{bucket:g} m tooth radius, {closed:g} m closed",
            )
    ax.axhline(0, color="black", lw=0.7)
    ax.set(
        ylabel="Difference from manual (%)",
        xlabel="SP002026 dimension",
        title="L23   /   Geometry sensitivity without refitting",
    )
    ax.legend(frameon=False, fontsize=8)
    fig.savefig("rl/j1_range.pdf", metadata={"CreationDate": None})
    write("range", rows)
    run.finish({"rows": len(rows)})


if __name__ == "__main__":
    main()
