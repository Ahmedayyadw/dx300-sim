# ruff: noqa: E501
"""J1 repair study: soils varied separately, teeth, blade angle, cohesion and gains added, oil reuse by direction"""

import itertools
import math
import os
import sys
import tempfile
from dataclasses import replace
from pathlib import Path

import numpy as np
import sens as S

SOILS = ("clay", "gravel", "sand")
S.SEED = 20261227
KEEP = {k: v for k, v in S.FACTORS.items() if k[:5] not in ("soil.", "suppl") and k != "dummy"}
OWN = {}
for s in SOILS:
    OWN.update(
        {
            f"{s}.density_s": (0.9, 1, 1.1, "x", s),
            f"{s}.phi_d": (-4.0, 0, 4.0, "deg", s),
            f"{s}.delta_d": (-4.0, 0, 4.0, "deg", s),
            f"{s}.penetration_s": (0.5, 1, 1.5, "x", s),
        }
    )
    OWN[f"{s}.strength_s" if s == "clay" else f"{s}.cohesion_kpa"] = (
        (0.5, 1, 1.5, "x", s) if s == "clay" else (0.0, 0, 4.0, "kPa", s)
    )
NEW = {
    "teeth.area_s": (0.5, 1, 2.0, "x", "teeth"),
    "blade.offset_deg": (-30.0, 0, 0.0, "deg", "blade"),
    "gain.kp_s": (0.8, 1, 1.2, "x", "gains"),
}
S.FACTORS = {**OWN, **NEW, **KEEP, "dummy": (0, 0.5, 1, "-", "dummy")}
S.NOMINAL = {k: float(v[1]) for k, v in S.FACTORS.items()}
S.N_SAMPLE = S.N_FIRST = 128
S.N_TIMING = 0


def cases(part="laptop"):
    P, H = (S.sample(), [])
    names = list(S.FACTORS)

    def add(design, stage, soil, values, tag, path="frozen", **kw):
        H.append(
            dict(
                id=f"{design}/{path}/{soil}/f1.12/{tag}",
                design=design,
                stage=stage,
                path=path,
                soil=soil,
                factor=1.12,
                values=values,
                **{**S.PATHS[path], **kw},
            )
        )

    for s in SOILS:
        add("nominal", 1, s, S.NOMINAL, "0")
    for k in (*NEW, "gravel.cohesion_kpa", "sand.cohesion_kpa"):
        for i, s in itertools.product((0, 2), SOILS):
            if S.FACTORS[k][i] != S.NOMINAL[k] and (k in NEW or k[: len(s)] == s):
                add(
                    "oat",
                    1,
                    s,
                    {**S.NOMINAL, k: float(S.FACTORS[k][i])},
                    f"{k}/{('low' if i == 0 else 'high')}",
                )
    for b, s in itertools.product((45, 40, 35), SOILS):
        add("lift", 1, s, S.NOMINAL, f"dump{b}", dump_boom_deg=b)
    for stage, path in ((2, "frozen"), (3, "deep")):
        for n, s in itertools.product(range(128), SOILS):
            add("sample", stage, s, dict(zip(names, map(float, P[n]))), f"{n:04d}", path)
    return H


S.cases = cases
params0, simulate0 = (S.patched_params, S.simulate)


def patched(v):
    inner = params0(v)

    def params(*a, **k):
        p = inner(*a, **k)
        fd = S.G["F"].fd
        p["Kp"] = 0.5 * p["K"] / v["oil.bulk_modulus_s"] * v["gain.kp_s"]
        p["Kd"] = np.diag(
            1.8 * np.sqrt(np.diag(p["Kp"]) * (np.diag(p["J"]) + np.diag(fd.M(p["q0"], p["P"]))))
        )
        return p

    return params


S.patched_params = patched
B0 = {}


def simulate(case):
    G, v, s = (S.G, case["values"], case["soil"])
    if not B0:
        B0.update(
            soils=dict(G["soils"]),
            kin=G["B"].kin,
            teeth=G["B"].TEETH_AREA_M2,
            demand=G["demand"],
            config=G["R"].retime_config,
        )
    B, R = (G["B"], G["R"])
    c = 1000 * v.get(f"{s}.cohesion_kpa", 0.0)
    G["soils"] = {
        k: replace(x, c=x.c + (c if k == s else 0), ca=x.ca + (c / 2 if k == s else 0))
        for k, x in B0["soils"].items()
    }
    B.TEETH_AREA_M2 = B0["teeth"] * v["teeth.area_s"]
    a = math.radians(v["blade.offset_deg"])
    turn = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])

    def kin(q, p):
        tip, piv, J = B0["kin"](q, p)
        return (tip, piv if a == 0 else tip + turn @ (piv - tip), J)

    B.kin = kin
    log = []

    def demand(q, speed, torque, p, *x, **k):
        d = B0["demand"](q, speed, torque, p, *x, **k)
        if np.any(torque):
            log.append([*d["branch_lpm"], speed[1] < 0, G["F"].cyl_arms(q, p)[2] * speed[3] >= 0])
        return d

    G["demand"] = demand

    def config(*x, **k):
        cfg = B0["config"](*x, **k)
        if "dump_boom_deg" in case:
            from omegaconf import OmegaConf as O

            r = O.load(cfg.reference_file)
            r.waypoints[2].q_deg[1] = r.waypoints[3].q_deg[1] = case["dump_boom_deg"]
            f = Path(tempfile.gettempdir()) / f"j1s2_{case['dump_boom_deg']}_{os.getpid()}.yaml"
            O.save(r, f)
            cfg.reference_file = str(f)
        return cfg

    R.retime_config = config
    w = {
        **{k: v[k] for k in KEEP},
        "supply.efficiency": 0.85,
        "supply.aux_kw": 10.0,
        "oil.bulk_modulus_s": v["oil.bulk_modulus_s"],
        "gain.kp_s": v["gain.kp_s"],
        "soil.strength_s": v["clay.strength_s"],
        **{"soil." + n: v[f"{s}.{n}"] for n in ("density_s", "phi_d", "delta_d", "penetration_s")},
    }
    out = simulate0({**case, "values": w})
    L = np.array(log, float)
    Q, down, ext = (L[:, :4], L[:, 4] > 0, L[:, 5] > 0)

    def need(r):
        b = Q[:, 3] * np.where(ext, 1 - r * (1 - (90 / 140) ** 2), 1)
        return (
            float(b.max()),
            float(
                np.maximum(
                    (Q[:, :3].sum(1) + b) / 2, np.maximum(Q[:, 0], b + np.where(down, Q[:, 1], 0))
                ).max()
            ),
        )

    lo, hi = (0.0, 1.0)
    if need(1)[1] > 247:
        lo = None
    elif need(0)[1] <= 247:
        lo = 0.0
    else:
        for _ in range(20):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if need(m)[1] > 247 else (lo, m)
        lo = hi
    out.update(
        bucket_out_lpm=float(np.where(ext, Q[:, 3], 0).max()),
        bucket_in_lpm=float(np.where(ext, 0, Q[:, 3]).max()),
        bucket_full_reuse_lpm=need(1)[0],
        pump_full_reuse_lpm=need(1)[1],
        pump_half_reuse_lpm=need(0.5)[1],
        reuse_needed=lo,
    )
    return out


S.simulate = simulate
if __name__ == "__main__":
    sys.exit(S.main())
