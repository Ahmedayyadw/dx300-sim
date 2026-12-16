"""Offline orthographic schematic of simulated clay motion, no invented phases."""

from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from dx300sim import flex8dof as F
from dx300sim import flex8dof_pins as P
from tools.j1_checks import setup

INK = "#153349"
TEAL = "#00766d"
ORANGE = "#c65719"
GREY = "#496477"


def positions(q, p):
    points = P.pin_positions(q)
    points = {k: v + [p["r0"], p["z0"]] for k, v in points.items()}
    points["tip"] = F.tip(q, p)
    return {k: np.array([r * np.cos(q[0]), r * np.sin(q[0]), z]) for k, (r, z) in points.items()}


def aligned(q, p):
    """Keep secondary lever vectors local to the joint used by the plant."""
    b, a, k = np.cumsum(q[1:])
    B, A, _ = p["L"]
    g = p["pins_ab"]
    ref = P.REF["boom"]
    arm = ref + g["q3_ref"]
    r = P._rot
    c = dict(A=np.zeros(2), A2=p["Bpin"], B1=r(b - p["thref"], p["Cref"]), B3=r(b, [B, 0]))
    c["C4"] = c["B3"] + r(a, [A, 0])
    c["B2"] = c["B3"] + r(b - ref, np.subtract(g["B2"], g["B3"]))
    c["C1"] = c["B3"] + r(a - arm, np.subtract(g["C1"], g["B3"]))
    for key in ("C2", "C3", "E1"):
        c[key] = c["C4"] + r(a - arm, np.subtract(g[key], g["C4"]))
    c["D1"] = c["C4"] + r(k - arm - g["q4_ref"], np.subtract(g["D1"], g["C4"]))
    v = c["D1"] - c["C3"]
    d = np.linalg.norm(v)
    if not abs(P.L_ROCKER - P.L_LINK) < d < P.L_ROCKER + P.L_LINK:
        raise ValueError("Four-bar closure lost")
    angle = np.arccos((P.L_ROCKER**2 + d * d - P.L_LINK**2) / (2 * d * P.L_ROCKER))
    candidates = [c["C3"] + P.L_ROCKER * r(s * angle, v / d) for s in (-1, 1)]
    c["E1"] = min(candidates, key=lambda point: np.linalg.norm(point - c["E1"]))
    c = {key: value + [p["r0"], p["z0"]] for key, value in c.items()}
    c["tip"] = F.tip(q, p)
    return {key: np.array([x * np.cos(q[0]), x * np.sin(q[0]), z]) for key, (x, z) in c.items()}


@lru_cache
def font(size, bold):
    return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size)


def render(save_preview=True, geometry=positions):
    p, ref, _, _ = setup("24_flex8dof_cycle_fast", 275)
    r = np.genfromtxt("rl/j1_virtual.csv", delimiter=",", names=True, dtype=None, encoding="utf8")
    q = np.radians(np.column_stack([r[k + "_deg"] for k in ("swing", "boom", "arm", "bucket")]))
    coords = [geometry(a, p) for a in q]
    initial = geometry(ref(0)[0], p)
    level = initial["tip"][2]
    links = [("A2", "B1"), ("B2", "C1"), ("C2", "E1")]
    # Equal-scale orthographic view. Camera faces the midpoint of the swing.
    camera = np.array([[0.70710678, -0.70710678, 0], [-0.241845, -0.241845, -0.939693]])

    def screen(v):
        return tuple((camera @ v * 44 + [400, 475]).round().astype(int))

    path = [screen(c["tip"]) for c in coords]
    energy = np.cumsum(r["positive_link_kW"] * np.diff(np.r_[0, r["t_s"]]))
    labels = dict(
        dig="Dig and fill",
        lift_swing="Loaded lift and swing",
        dump="Dump",
        swing_back="Return swing",
    )
    for i in range(1, len(r), 2):
        a = r[i]
        img = Image.new("RGB", (1180, 690), "#f5f8fa")
        d = ImageDraw.Draw(img)

        def label(x, y, s, size=17, color=INK, bold=False):
            d.text((x, y), s, font=font(size, bold), fill=color)

        d.rectangle((0, 0, 1180, 84), fill=INK)
        label(30, 14, "DX300   /   Clay excavation", 26, "white", True)
        label(
            32,
            51,
            "L25   •   Simulated motion and loads   /   275 bar swing setting",
            16,
            "#c5dae6",
        )
        label(735, 26, labels[a["phase"]], 21, "white", True)
        label(1050, 26, f"{a['t_s']:5.1f} s", 22, "white", True)
        for k in range(0, 11, 2):
            for pts in [([k, 0, level], [k, 10, level]), ([0, k, level], [10, k, level])]:
                d.line([screen(pt) for pt in pts], fill="#cfdee5", width=2)
        label(463, 106, "Cutting edge path", 17, TEAL, True)
        label(463, 134, "2 m grid at initial tooth elevation", 15, GREY)
        d.line(path, fill="#afc8c9", width=2)
        d.line(path[: i + 1], fill=TEAL, width=4)
        c = coords[i]
        pts = {k: screen(v) for k, v in c.items()}

        def bar(b, e, color, width):
            d.line([pts[b], pts[e]], fill=color, width=width)

        d.line([screen([0, 0, level]), pts["A"]], fill=GREY, width=6)
        for b, e in [("A", "B3"), ("B3", "C4"), ("C4", "tip")]:
            bar(b, e, INK, 16)
            bar(b, e, "#ee9e35", 10)
        for b, e in [("C3", "E1"), ("E1", "D1"), ("B1", "B2"), ("C1", "C2"), ("D1", "C4")]:
            bar(b, e, GREY, 4)
        for b, e in links:
            bar(b, e, "#698997", 7)
            d.line([pts[b], screen((c[b] + c[e]) / 2)], fill=INK, width=10)
        for k in ["A", "B3", "C4", "tip"]:
            x, y = pts[k]
            d.ellipse((x - 6, y - 6, x + 6, y + 6), fill="white", outline=INK, width=3)
        d.rectangle((765, 105, 1156, 608), fill="white")
        label(785, 120, "Attachment channels", 20, INK, True)
        label(785, 160, "Axis              Joint       Load       Travel", 16, GREY)
        label(785, 184, "                      deg         bar            mm", 15, GREY)
        for j, key in enumerate(["boom", "arm", "bucket", "swing"]):
            y = 216 + j * 32
            label(785, y, key.title())
            label(878, y, f"{a[key+'_deg']:6.1f}")
            label(965, y, f"{a[key+'_bar']:6.1f}")
            if j < 3:
                b, e = links[j]
                change = np.linalg.norm(c[b] - c[e]) - np.linalg.norm(initial[b] - initial[e])
                label(1052, y, f"{change*1000:+.0f}")
        for j, (s, v) in enumerate(
            [
                ("Payload", f"{a['payload_kg']:.0f} kg"),
                ("Soil force", f"{a['soil_kN']:.1f} kN"),
                ("B3 pin", f"{a['B3_kN']:.1f} kN"),
                ("Net link power", f"{a['link_kW']:+.1f} kW"),
                ("Positive link work*", f"{energy[i]:.1f} kJ"),
            ]
        ):
            label(785, 362 + 40 * j, s)
            label(997, 362 + 40 * j, v, 18, TEAL, True)
        label(785, 570, "*50 ms estimate    /    travel from start", 15, GREY)
        d.rectangle((32, 633, 1148, 641), fill="#ccdae1")
        d.rectangle((32, 633, 32 + 1116 * a["t_s"] / r["t_s"][-1], 641), fill=ORANGE)
        label(
            32,
            651,
            "Orthographic schematic   •   Estimated linkage geometry   •   "
            "Signed equivalent pressures   •   No field measurements",
            15,
            GREY,
        )
        if save_preview and i == 191:
            img.save("rl/j1_cycle.png")
        yield img.quantize(colors=128)


if __name__ == "__main__":
    frames = render()
    next(frames).save(
        "runs/j1_cycle.gif",
        save_all=True,
        append_images=frames,
        duration=100,
        loop=0,
        optimize=False,
    )
