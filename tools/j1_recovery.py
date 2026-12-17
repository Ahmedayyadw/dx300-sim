"""Validate every displayed pin against local mounting geometry and MATLAB viewer output."""

import numpy as np
import pandas as pd

from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P
from tools.j1_checks import CFG, write
from tools.j1_movie import aligned

NODES = "A B3 C4 tip A2 B1 B2 C1 C2 E1 C3 D1".split()
P0 = F.params(bucket_L=CFG.bucket_m)


def angles(r):
    return np.deg2rad(r[["swing_deg", "boom_deg", "arm_deg", "bucket_deg"]].values)


def positions(r):
    if not r.source.eq("simulation").all() or not np.allclose(
        np.diff(r.t_s), np.diff(r.t_s)[0], rtol=0, atol=1e-9
    ):
        raise ValueError("Invalid source or clock")
    return np.array([[pts[k] for k in NODES] for pts in (aligned(q, P0) for q in angles(r))])


def validate(r, xyz):
    q = angles(r)
    yaw = q[:, 0, None]
    x, y, z = xyz.transpose(2, 0, 1)
    radial = x * np.cos(yaw) + y * np.sin(yaw)
    np.testing.assert_allclose(-x * np.sin(yaw) + y * np.cos(yaw), 0, atol=1e-10)
    c = dict(zip(NODES, (radial + 1j * z).T, strict=True))
    p = P0
    g = p["pins_ab"]
    b, a, k = np.cumsum(q[:, 1:], axis=1).T

    def check(v, w):
        np.testing.assert_allclose(v, w, rtol=0, atol=1e-9)

    def local(key, origin, angle):
        return (c[key] - c[origin]) * np.exp(-1j * angle)

    check(c["A"], p["r0"] + 1j * p["z0"])
    for i, (src, dst, angle) in enumerate(zip(NODES[:3], NODES[1:4], [b, a, k])):
        check(local(dst, src, angle), p["L"][i])
    check(c["A2"] - c["A"], complex(*p["Bpin"]))
    check(local("B1", "A", b - p["thref"]), complex(*p["Cref"]))
    arm = P.REF["boom"] + g["q3_ref"]
    for key, origin, angle in [
        ("B2", "B3", b - P.REF["boom"]),
        ("C1", "B3", a - arm),
        ("C2", "C4", a - arm),
        ("C3", "C4", a - arm),
        ("D1", "C4", k - arm - g["q4_ref"]),
    ]:
        check(local(key, origin, angle), complex(*g[key]) - complex(*g[origin]))
    check(abs(c["E1"] - c["C3"]), P.L_ROCKER)
    check(abs(c["E1"] - c["D1"]), P.L_LINK)
    for i, (start, end, fn) in enumerate(
        [("A2", "B1", F.boom_cyl), ("B2", "C1", F.arm_cyl), ("C2", "E1", F.bucket_cyl)]
    ):
        check(abs(c[end] - c[start]), [fn(t, p)[0] for t in q[:, i + 1]])


if __name__ == "__main__":
    r = pd.read_csv("rl/j1_virtual.csv")
    x = positions(r)
    m = np.loadtxt("runs/j1_viewer_nodes.csv", delimiter=",")
    np.testing.assert_allclose(r.t_s, m[:, 0], rtol=0, atol=1e-9)
    y = m[:, 1:].reshape(x.shape)
    validate(r, x)
    validate(r, y)
    d = np.linalg.norm(x - y, axis=2) * 1000
    write(
        "nodes",
        [
            dict(node=name, n=len(r), rms_mm=np.sqrt(np.mean(v * v)), peak_mm=v.max())
            for name, v in zip(NODES, d.T)
        ],
    )
