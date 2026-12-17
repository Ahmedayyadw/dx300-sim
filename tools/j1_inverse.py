"""Independent planar envelope by enumeration of active joint stops."""

import json
from cmath import phase, rect
from dataclasses import dataclass
from itertools import product
from math import acos, asin, pi, sqrt
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

from dx300sim import flex8dof as F
from dx300sim.flex8dof_pins import REF
from tools.j1_checks import CFG

C = json.loads(Path("configs/j1_inverse.json").read_text())
KEYS = "ABCFGL"


@dataclass
class Front:
    links: np.ndarray
    foot: complex
    closed: np.ndarray
    stroke: np.ndarray
    limits: np.ndarray
    anchors: tuple
    seed: np.ndarray

    def tip(self, q):
        z = self.foot + self.links @ np.exp(1j * np.cumsum(q))
        return np.array([z.real, z.imag])

    def rocker(self, k):
        base, g, lug, r, c = self.anchors[2]
        v = lug * rect(1, k) - g
        d = abs(v)
        if not abs(r - c) < d < r + c:
            raise ValueError("Toggle or open four-bar")
        a = (r * r - c * c + d * d) / (2 * d)
        return v, (a + 1j * sqrt(r * r - a * a)) * v / d

    def cross(self, k):
        v, h = self.rocker(k)
        return (v.conjugate() * h).imag

    def distance(self, i, q):
        if i < 2:
            base, rod = self.anchors[i]
            return abs(rod * rect(1, q) - base)
        base, g, *_ = self.anchors[2]
        return abs(g + self.rocker(q)[1] - base)

    def length(self, q):
        return np.array([self.distance(i, x) for i, x in enumerate(q)])


def academic():
    a = C["academic"]

    def z(k):
        return complex(*a[k])

    links = np.array([F.params()["L"][0], a["arm"], a["lip"]])
    return Front(
        links,
        z("foot"),
        np.array(a["closed"]),
        np.array(a["stroke"]),
        np.deg2rad(a["limits"]),
        (
            (z("boom_base") + 1j * a["swing_z"] - z("foot"), z("boom_rod")),
            (z("arm_base") - links[0], z("arm_rod")),
            (z("bucket_base") - links[1], z("rocker"), z("lug"), *a["bars"]),
        ),
        np.deg2rad(a["seed"]),
    )


def j1():
    p = F.params(bucket_L=CFG.bucket_m)
    g = p["pins_ab"]
    b = REF["boom"]
    a = b + g["q3_ref"]
    k = a + g["q4_ref"]

    def local(x, y, t):
        return (complex(*g[x]) - complex(*g[y])) * rect(1, -t)

    anchors = (
        (complex(*p["Bpin"]), complex(*p["Cref"]) * rect(1, -p["thref"])),
        (local("B2", "B3", b), local("C1", "B3", a)),
        (
            local("C2", "C4", a),
            local("C3", "C4", a),
            local("D1", "C4", k),
            abs(local("E1", "C3", a)),
            abs(local("E1", "D1", a)),
        ),
    )
    return Front(
        p["L"],
        complex(p["r0"], p["z0"]),
        np.array([p["Lclosed"], g["L3_closed"], g["L4_closed"]]),
        p["cyl"][:, 2],
        np.deg2rad([[-90, 90], p["q3_lim_deg"], p["q4_lim_deg"]]),
        anchors,
        np.array([b, a - b, k - a]),
    )


def monotone(m):
    """Bound the seed-connected, non-reversing actuator branch."""
    box = m.limits.copy()
    for i, (low, high) in enumerate(box):

        def slope(x):
            return m.distance(i, x + 1e-6) - m.distance(i, x - 1e-6)

        for j, end in enumerate([low, high]):
            grid = np.linspace(m.seed[i], end, 401)
            signs = np.sign([slope(x) for x in grid])
            flips = np.flatnonzero(signs != signs[0])
            if len(flips):
                h = flips[0]
                box[i, j] = brentq(slope, grid[h - 1], grid[h])
    return box


def stroke_box(m, box=None):
    result = monotone(m) if box is None else box.copy()
    for i, (a, b) in enumerate(result):
        la, lb = m.distance(i, a), m.distance(i, b)
        if max(la, lb) < m.closed[i] or min(la, lb) > m.closed[i] + m.stroke[i]:
            raise ValueError("No feasible travel")
        for j, y in enumerate([la, lb]):
            target = min(max(y, m.closed[i]), m.closed[i] + m.stroke[i])
            if target != y:
                result[i, j] = brentq(lambda x: m.distance(i, x) - target, a, b)
    return result


def inverse(m, r, z, k, box):
    """2R inverse for a specified relative curl, testing both elbows."""
    B, A, T = m.links
    d = complex(r, z) - m.foot
    v = A + rect(T, k)
    c = (abs(d) ** 2 - B * B - abs(v) ** 2) / (2 * B * abs(v))
    if abs(c) > 1 + 1e-12:
        return []
    out = []
    for s in (-1, 1):
        t = s * acos(np.clip(c, -1, 1))
        q = np.array([phase(d / (B + rect(abs(v), t))), phase(rect(1, t) / v), k])
        if np.all((q >= box[:, 0] - 1e-8) & (q <= box[:, 1] + 1e-8)):
            out.append(q)
    return out


def candidates(m, box):
    """At a free stationary point all independently rotating group vectors
    are parallel or antiparallel. On ground their total vertical sum is fixed."""
    for choice in product((-1, 0, 1), repeat=len(box)):
        fixed = m.foot
        q = [0.0] * len(box)
        groups = []
        for i, c in enumerate(choice):
            if c == -1:
                groups.append([i, 0j])
                t = 0.0
            else:
                q[i] = box[i, c]
                t = (t if i else 0.0) + q[i]
            if groups:
                groups[-1][1] += rect(m.links[i], t)
            else:
                fixed += rect(m.links[i], t)
        if not groups:
            yield fixed, q
            continue
        for signs in product((-1, 1), repeat=len(groups) - 1):
            signs = (1,) + signs
            net = sum(s * abs(v) for s, (_, v) in zip(signs, groups))
            angles = [0, pi, pi / 2, -pi / 2]
            if abs(net) > abs(fixed.imag) - 1e-12 and abs(net) > 1e-12:
                alpha = asin(min(1, max(-1, -fixed.imag / net)))
                angles.extend([alpha, pi - alpha])
            for a in angles:
                for s, (i, v) in zip(signs, groups):
                    q[i] = (a - phase(v) + (pi if s < 0 else 0) - sum(q[:i]) + pi) % (2 * pi) - pi
                    if q[i] < box[i, 0] - 1e-9 or q[i] > box[i, 1] + 1e-9:
                        break
                else:
                    yield fixed + rect(net, a), q.copy()


def envelope(m, box):
    pts = list(candidates(m, box))
    ground = [v for v in pts if abs(v[0].imag) < 1e-8]
    pin, q = max(candidates(m, box[:2]), key=lambda v: v[0].imag)

    def right(v):
        return v[0].real

    def up(v):
        return v[0].imag

    items = [
        max(pts, key=right),
        max(ground, key=right),
        min(pts, key=up),
        max(pts, key=up),
        (pin, q + [box[2].mean()]),
        min(ground, key=right),
    ]
    a, b, c, f, g, nearest = [v for v, _ in items]
    return np.array([a.real, b.real, -c.imag, f.imag, g.imag, nearest.real]), np.array(
        [q for _, q in items]
    )
