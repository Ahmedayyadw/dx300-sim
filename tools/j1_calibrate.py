"""Diagnostic bounded fit. The optimum never changes the plant."""

import sys
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

from dx300sim import flex8dof as F
from tools.j1_checks import CFG
from tools.j1_inverse import KEYS, C, academic, envelope, inverse, j1, monotone, stroke_box


def main(out):
    out.mkdir(exist_ok=False, parents=True)
    m = j1()
    box = monotone(m)
    original = np.array([*m.closed, m.links[2], m.foot.real, m.foot.imag])
    qs = np.vstack([np.load(f"rl/25_cycle_{s}_stiffdig.npz")["q"][:, 1:] for s in CFG.soils])
    lengths = np.array([m.length(q) for q in qs])
    low = np.r_[lengths.max(0) - m.stroke, F.params()["L"][2], C["foot_fit"]]
    high = np.r_[lengths.min(0), original[3:]]
    span = high - low
    target = pd.read_csv("rl/23_working_range.csv").official_m.values
    selected = np.isin(list(KEYS), C["fit"])

    def make(x):
        return replace(m, closed=x[:3], links=np.r_[m.links[:2], x[3]], foot=complex(*x[4:]))

    def predict(x):
        v = make(x)
        return envelope(v, stroke_box(v, box))[0]

    def residual(x):
        return np.r_[(predict(x) - target)[selected], C["penalty"] * (x - original) / span]

    rng = np.random.default_rng(C["seed"])
    fits = []
    for x in [original, *rng.uniform(low, high, (C["starts"] - 1, 6))]:
        f = least_squares(residual, x, bounds=(low, high), max_nfev=300)
        fits.append(np.r_[f.success, f.cost, f.x, predict(f.x) - target])
    names = ["boom_closed", "arm_closed", "bucket_closed", "lip", "radius", "height"]
    df = pd.DataFrame(fits, columns=["success", "cost", *names, *KEYS])
    df.to_csv(out / "j1_starts.csv", index=False)
    best = df[df.success == 1].sort_values("cost").iloc[0][names].to_numpy()
    spectra = []
    sensitivities = []
    for scale in [1e-4, 1e-5, 1e-6]:
        J = np.column_stack(
            [(predict(best + h) - predict(best - h)) / (2 * scale) for h in np.eye(6) * scale]
        )
        for key, row in zip(KEYS, J):
            sensitivities.append([scale, key, *row])
        for key, M in [
            ("data", J[selected]),
            ("penalized", np.vstack((J[selected], np.diag(C["penalty"] / span)))),
        ]:
            sv = np.linalg.svd(M, compute_uv=False)
            spectra.append([scale, key, np.linalg.matrix_rank(M), *sv, *([0.0] * (6 - len(sv)))])
    pd.DataFrame(
        spectra, columns=["step_m", "matrix", "rank", *[f"s{i}" for i in range(6)]]
    ).to_csv(out / "j1_rank.csv", index=False)
    pd.DataFrame(sensitivities, columns=["step_m", "point", *names]).to_csv(
        out / "j1_sensitivity.csv", index=False
    )
    pd.DataFrame(
        dict(parameter=names, start_m=original, min_m=low, max_m=high, candidate_m=best)
    ).to_csv(out / "j1_fit.csv", index=False)
    cases = {
        "J1": m,
        "sheet screen": replace(m, closed=np.array(C["screen_closed"])),
        "fit": make(best),
        "LC5": academic(),
    }
    rows = []
    for name, v in cases.items():
        bounds = stroke_box(v)
        val, q = envelope(v, bounds)
        for i, (key, pose) in enumerate(zip(KEYS, q)):
            r, z = v.tip(pose)
            assert any(np.allclose(y, pose) for y in inverse(v, r, z, pose[2], bounds))
            rows.append(
                [
                    name,
                    key,
                    ("fit" if selected[i] else "held") if name != "LC5" else "external",
                    val[i],
                    target[i] if name != "LC5" else np.nan,
                    *np.rad2deg(pose),
                    *v.length(pose),
                ]
            )
    results = pd.DataFrame(
        rows,
        columns=[
            "case",
            "dimension",
            "role",
            "model_m",
            "LCA_m",
            "boom_deg",
            "arm_deg",
            "bucket_deg",
            "boom_m",
            "arm_m",
            "bucket_m",
        ],
    )
    results.to_csv(out / "j1_inverse.csv", index=False)
    # Isolate arm and bucket interval changes. Kinematic interventions only.
    ab = stroke_box(m)
    variants = []
    for a in (False, True):
        for k in (False, True):
            b = ab.copy()
            if a:
                b[1] = m.limits[1]
            if k:
                b[2] = m.limits[2]
            y, q = envelope(m, b)
            variants.append(
                [a, k, y[-1], *np.rad2deg(q[-1]), *(m.length(q[-1]) - m.closed - m.stroke)]
            )
    pd.DataFrame(
        variants,
        columns=[
            "free_arm",
            "free_bucket",
            "L_m",
            "boom_deg",
            "arm_deg",
            "bucket_deg",
            "boom_over_m",
            "arm_over_m",
            "bucket_over_m",
        ],
    ).to_csv(out / "j1_fold.csv", index=False)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for key, label in [
        ("J1", "Stroke screen"),
        ("sheet screen", "Sheet + old mounts"),
        ("fit", "Calibration only"),
    ]:
        a = results[results.case == key]
        axes[0].plot(list(KEYS)[:5], (a.model_m - a.LCA_m).values[:5], "o-", label=label)
        p = cases[key]
        q = np.deg2rad(a.iloc[-1, 4:7].astype(float).to_numpy())
        nodes = p.foot + np.r_[0, np.cumsum(p.links * np.exp(1j * np.cumsum(q)))]
        axes[1].plot(nodes.real, nodes.imag, "o-", label=label)
    axes[0].axhline(0, color="k", lw=0.8)
    axes[0].set(
        title="LCA envelope errors",
        ylabel="Model minus SP002026 (m)",
        xlabel="B and F excluded from fit",
    )
    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].scatter(target[-1], 0, marker="x", s=90, c="black", label="Manual L")
    axes[1].set(
        title="Minimum ground reach", xlabel="Radius (m)", ylabel="Height (m)", aspect="equal"
    )
    axes[1].legend(frameon=False, fontsize=8)
    fig.savefig(out / "j1_inverse.pdf", metadata={"CreationDate": None})


if __name__ == "__main__":
    main(Path(sys.argv[1]))
